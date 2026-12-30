#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <format>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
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
using namespace stucanvas::graphics;
using namespace stucanvas::modeling;
using namespace stucanvas::shadow;
using namespace stucanvas::shadow::literals;
using namespace stucanvas::svgx;

namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kDegToRad = kPi / 180.0;

struct Vec3 {
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

Vec3 operator+(const Vec3& a, const Vec3& b) noexcept { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Vec3 operator-(const Vec3& a, const Vec3& b) noexcept { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Vec3 operator*(const Vec3& a, double s) noexcept { return {a.x * s, a.y * s, a.z * s}; }

double dot3(const Vec3& a, const Vec3& b) noexcept { return a.x * b.x + a.y * b.y + a.z * b.z; }

Vec3 cross3(const Vec3& a, const Vec3& b) noexcept {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

double len3(const Vec3& a) noexcept { return std::sqrt(dot3(a, a)); }

Vec3 norm3(const Vec3& a) noexcept {
    const double l = len3(a);
    return (l > 1e-12) ? Vec3{a.x / l, a.y / l, a.z / l} : Vec3{0.0, 1.0, 0.0};
}

Vec3 slerpUnit(const Vec3& a, const Vec3& b, double t) noexcept {
    const double d = std::clamp(dot3(a, b), -1.0, 1.0);
    const double omega = std::acos(d);
    if (omega < 1e-6) {
        return norm3(a * (1.0 - t) + b * t);
    }
    const double s = std::sin(omega);
    const double w0 = std::sin((1.0 - t) * omega) / s;
    const double w1 = std::sin(t * omega) / s;
    return norm3(a * w0 + b * w1);
}

// Match makeUvSphere's exact spherical coordinate convention:
//   nx = sin(polar) * sin(lon), ny = cos(polar), nz = sin(polar) * cos(lon)
Vec3 geoLatLonToUnit(double latDeg, double lonDeg) noexcept {
    const double polar = (90.0 - latDeg) * kDegToRad;
    const double lon = lonDeg * kDegToRad;
    const double sp = std::sin(polar);
    return {sp * std::sin(lon), std::cos(polar), sp * std::cos(lon)};
}

Mat4dColMajor makeRotationYThenZColMajor(double yawDeg, double tiltDeg) noexcept {
    const double cy = std::cos(yawDeg * kDegToRad);
    const double sy = std::sin(yawDeg * kDegToRad);
    const double cz = std::cos(tiltDeg * kDegToRad);
    const double sz = std::sin(tiltDeg * kDegToRad);

    Mat4dColMajor m = Mat4dColMajor::identity();
    m.cols[0] = cz * cy;  m.cols[1] = sz * cy;  m.cols[2] = -sy;
    m.cols[4] = -sz;      m.cols[5] = cz;       m.cols[6] = 0.0;
    m.cols[8] = cz * sy;  m.cols[9] = sz * sy;  m.cols[10] = cy;
    return m;
}

Vec3 transformMat4Point(const Mat4dColMajor& m, const Vec3& p) noexcept {
    return {
        m.cols[0] * p.x + m.cols[4] * p.y + m.cols[8] * p.z + m.cols[12],
        m.cols[1] * p.x + m.cols[5] * p.y + m.cols[9] * p.z + m.cols[13],
        m.cols[2] * p.x + m.cols[6] * p.y + m.cols[10] * p.z + m.cols[14],
    };
}

// Cubic Bezier easing solver
double cubicBezier(double u, double x1, double y1, double x2, double y2) noexcept {
    if (u <= 0) return 0;
    if (u >= 1) return 1;
    auto evalX = [&](double t) noexcept {
        const double it = 1.0 - t;
        return 3.0 * it * it * t * x1 + 3.0 * it * t * t * x2 + t * t * t;
    };
    auto evalY = [&](double t) noexcept {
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

double window01(double t0, double t1, double t) noexcept {
    if (t1 <= t0) return t >= t1 ? 1.0 : 0.0;
    return std::clamp((t - t0) / (t1 - t0), 0.0, 1.0);
}

double bezierSmooth(double t0, double t1, double t) noexcept {
    return cubicBezier(window01(t0, t1, t), 0.42, 0.0, 0.18, 1.0);
}

double bezierOut(double t0, double t1, double t) noexcept {
    return cubicBezier(window01(t0, t1, t), 0.16, 1.0, 0.30, 1.0);
}

double envelope(double in0, double in1, double out0, double out1, double t) noexcept {
    return bezierSmooth(in0, in1, t) * (1.0 - bezierSmooth(out0, out1, t));
}

double smoothstep(double edge0, double edge1, double x) noexcept {
    const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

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

inline float srgbToLinear(float c) noexcept {
    const float v = std::clamp(c, 0.0f, 1.0f);
    return (v <= 0.04045f) ? (v / 12.92f) : std::pow((v + 0.055f) / 1.055f, 2.4f);
}

inline std::uint8_t linearToSrgbByte(float v) noexcept {
    const float c = std::clamp(v, 0.0f, 1.0f);
    const float s = (c <= 0.0031308f) ? (c * 12.92f) : (1.055f * std::pow(c, 1.0f / 2.4f) - 0.055f);
    return static_cast<std::uint8_t>(std::clamp(s, 0.0f, 1.0f) * 255.0f + 0.5f);
}

inline std::uint8_t linearToByte(float v) noexcept {
    return static_cast<std::uint8_t>(std::clamp(v, 0.0f, 1.0f) * 255.0f + 0.5f);
}

std::uint32_t uploadTextureRgba8(ArtStore& art, const ImageData& img, bool srgb, bool luminanceToAlpha = false) {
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

Mesh3d makeUvSphere(double radius, int lonSegs, int latSegs,
                    std::vector<float>& outUvs, std::vector<float>& outNormals,
                    const ImageData* cloud = nullptr) {
    std::vector<double> positions;
    std::vector<std::uint32_t> indices;
    const std::size_t vCount = static_cast<std::size_t>(lonSegs + 1) * static_cast<std::size_t>(latSegs + 1);
    positions.reserve(vCount * 3U);
    outUvs.clear();
    outUvs.reserve(vCount * 2U);
    outNormals.clear();
    outNormals.reserve(vCount * 3U);
    indices.reserve(static_cast<std::size_t>(lonSegs) * static_cast<std::size_t>(latSegs) * 6U);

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
            Vec3 n{nx, ny, nz};
            double r = radius;
            if (cloud) {
                // Optical thickness is a proxy for cloud-top altitude, not a measured height field.
                // Smooth over a mesh footprint and taper relief at the longitude singularity.
                const auto height = [&](int dx, int dy) {
                    const int x = static_cast<int>(u * cloud->w) + dx;
                    const int y = static_cast<int>(v * cloud->h) + dy;
                    double sum = 0;
                    for (int j : {-2, 0, 2}) for (int i : {-2, 0, 2}) {
                        const int row = std::clamp(y + j, 0, cloud->h - 1);
                        const int col = (x + i + cloud->w) % cloud->w;
                        sum += cloud->rgba[static_cast<std::size_t>(row * cloud->w + col) * 4];
                    }
                    return 0.00185 * smoothstep(0.0, 0.2, sinLat) * sum / (9 * 255);
                };
                r += height(0,0);
                const Vec3 east{std::cos(lon), 0, -std::sin(lon)};
                const Vec3 south = cross3(east,n);
                const double du = 2*kPi/cloud->w, dv = kPi/cloud->h;
                n = norm3(n - east * ((height(4,0)-height(-4,0))/(8*du*std::max(sinLat,0.35)))
                            - south * ((height(0,4)-height(0,-4))/(8*dv)));
            }
            positions.insert(positions.end(), {r*nx, r*ny, r*nz});
            outUvs.insert(outUvs.end(), {static_cast<float>(u), static_cast<float>(v)});
            outNormals.insert(outNormals.end(), {static_cast<float>(n.x), static_cast<float>(n.y), static_cast<float>(n.z)});
        }
    }

    const int stride = lonSegs + 1;
    for (int iy = 0; iy < latSegs; ++iy) {
        for (int ix = 0; ix < lonSegs; ++ix) {
            const auto i00 = static_cast<std::uint32_t>(iy * stride + ix);
            const auto i10 = static_cast<std::uint32_t>((iy + 1) * stride + ix);
            const auto i11 = static_cast<std::uint32_t>((iy + 1) * stride + ix + 1);
            const auto i01 = static_cast<std::uint32_t>(iy * stride + ix + 1);
            if (iy + 1 < latSegs) {
                indices.push_back(i00);
                indices.push_back(i10);
                indices.push_back(i11);
            }
            if (iy > 0) {
                indices.push_back(i00);
                indices.push_back(i11);
                indices.push_back(i01);
            }
        }
    }
    return Mesh3d::fromRaw(std::move(positions), std::move(indices));
}

Volume3d makeAtmosphereVolume(std::uint32_t dim, double innerR, double outerR) {
    const double extent = outerR + 0.02;
    std::vector<float> density(static_cast<std::size_t>(dim) * dim * dim, 0.0f);
    for (std::uint32_t z = 0; z < dim; ++z) {
        const double pz = -extent + (2.0 * extent) * (static_cast<double>(z) + 0.5) / static_cast<double>(dim);
        for (std::uint32_t y = 0; y < dim; ++y) {
            const double py = -extent + (2.0 * extent) * (static_cast<double>(y) + 0.5) / static_cast<double>(dim);
            for (std::uint32_t x = 0; x < dim; ++x) {
                const double px = -extent + (2.0 * extent) * (static_cast<double>(x) + 0.5) / static_cast<double>(dim);
                const double r = std::sqrt(px * px + py * py + pz * pz);
                if (r > innerR - 0.014 && r < outerR) {
                    // Extend under the opaque surface for stable interpolation at sea level.
                    const double h = std::max(0.0, r - innerR);
                    const double profile = 0.85 * std::exp(-h / 0.0027) + 0.15 * std::exp(-h / 0.0068);
                    density[(static_cast<std::size_t>(z) * dim + y) * dim + x] =
                        static_cast<float>(profile * (1.0 - smoothstep(outerR - 0.010, outerR, r)));
                }
            }
        }
    }
    return Volume3d::grid(dim, dim, dim, {-extent, -extent, -extent}, {extent, extent, extent},
                          VolumeFieldKind::Fog, std::move(density));
}

// Exact perspective projection matching Camera3D (for 2D Shadow label tracking of 3D Earth cities)
struct ProjectedPoint {
    double sx{0.0};
    double sy{0.0};
    bool visible{false};
};

ProjectedPoint projectWorldPoint(const Vec3& p, const Camera3DConfig& cam, double widthPx, double heightPx) noexcept {
    const Vec3 eye{cam.eyePositionMeters.x, cam.eyePositionMeters.y, cam.eyePositionMeters.z};
    const Vec3 tgt{cam.targetPositionMeters.x, cam.targetPositionMeters.y, cam.targetPositionMeters.z};
    const Vec3 upHint{cam.upDirection.x, cam.upDirection.y, cam.upDirection.z};

    const Vec3 fwd = norm3(tgt - eye);
    const Vec3 right = norm3(cross3(fwd, upHint));
    const Vec3 up = cross3(right, fwd);

    const Vec3 d = p - eye;
    const double vx = dot3(d, right);
    const double vy = dot3(d, up);
    const double vz = dot3(d, fwd);
    if (vz <= 0.05) return {};

    // Horizon visibility test against unit Earth sphere: dot(unit(p), camPos) > R
    const Vec3 unitP = norm3(p);
    const double horizonDot = dot3(unitP, eye);
    if (horizonDot < 1.02) return {};

    const double aspect = widthPx / std::max(1.0, heightPx);
    const double tanHalf = std::tan(0.5 * cam.verticalFovDegrees * kDegToRad);
    const double ndcX = vx / (vz * tanHalf * aspect);
    const double ndcY = vy / (vz * tanHalf);

    return {
        .sx = (0.5 * ndcX + 0.5) * widthPx,
        .sy = (0.5 - 0.5 * ndcY) * heightPx,
        .visible = (ndcX > -1.05 && ndcX < 1.05 && ndcY > -1.05 && ndcY < 1.05),
    };
}

// ---- Surface-Hugging Vector 3D Mesh Builders (directly ON the Earth's surface!) ----

struct MeshAccum {
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;

    void addTri(const Vec3& a, const Vec3& b, const Vec3& c) {
        const auto base = static_cast<std::uint32_t>(pos.size() / 3U);
        pos.push_back(a.x); pos.push_back(a.y); pos.push_back(a.z);
        pos.push_back(b.x); pos.push_back(b.y); pos.push_back(b.z);
        pos.push_back(c.x); pos.push_back(c.y); pos.push_back(c.z);
        idx.push_back(base);
        idx.push_back(base + 1U);
        idx.push_back(base + 2U);
    }

    void addQuad(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) {
        const auto base = static_cast<std::uint32_t>(pos.size() / 3U);
        pos.push_back(a.x); pos.push_back(a.y); pos.push_back(a.z);
        pos.push_back(b.x); pos.push_back(b.y); pos.push_back(b.z);
        pos.push_back(c.x); pos.push_back(c.y); pos.push_back(c.z);
        pos.push_back(d.x); pos.push_back(d.y); pos.push_back(d.z);
        idx.push_back(base); idx.push_back(base + 1U); idx.push_back(base + 2U);
        idx.push_back(base); idx.push_back(base + 2U); idx.push_back(base + 3U);
    }

    [[nodiscard]] bool empty() const noexcept { return idx.empty(); }

    [[nodiscard]] Mesh3d toMesh() const {
        return Mesh3d::fromRaw(pos, idx);
    }
};

// Sample great circles on the globe, then tessellate in camera coordinates.
// All ribbon widths and head sizes are logical pixels, including at the limb.
struct RouteLine {
    std::vector<Vec3> path;
    std::vector<double> distances;

    void append(Vec3 p) {
        const double ds = path.empty() ? 0 : len3(p - path.back());
        if (!path.empty() && ds < 0.001)
            return;
        distances.push_back(distances.empty() ? 0 : distances.back() + ds);
        path.push_back(p);
    }
    double length() const { return distances.empty() ? 0 : distances.back(); }
    Vec3 at(double d) const {
        if (d <= 0)
            return path.front();
        if (d >= length())
            return path.back();
        const auto j =
            static_cast<std::size_t>(std::lower_bound(distances.begin(), distances.end(), d) - distances.begin());
        return path[j - 1] + (path[j] - path[j - 1]) * ((d - distances[j - 1]) / (distances[j] - distances[j - 1]));
    }
    Vec3 normal(double d) const {
        const auto t = norm3(at(d + 1) - at(d - 1));
        return {-t.y, t.x, 0};
    }
    void stroke(MeshAccum &mesh, double start, double end, double radius) const {
        if (end <= start || radius <= 0)
            return;
        const int steps = std::max(1, int(std::ceil((end - start) / 4)));
        Vec3 left{}, right{};
        for (int i = 0; i <= steps; ++i) {
            const double d = std::lerp(start, end, double(i) / steps);
            const auto p = at(d), side = normal(d) * radius;
            if (i)
                mesh.addQuad(left, right, p - side, p + side);
            left = p + side;
            right = p - side;
        }
    }
    void arrow(MeshAccum &mesh, double start, double tip, double scale, double edge) const {
        const double size = std::min((tip - start) / 30, 1.0) * scale;
        if (size < 0.04)
            return;
        const auto front = at(tip), dir = norm3(front - at(tip - 16 * size));
        const Vec3 side{-dir.y, dir.x, 0};
        const auto base = front - dir * ((23 + edge) * size);
        const auto wing = side * ((10 + edge) * size);
        const auto notch = base + dir * (5 * size);
        const auto apex = front + dir * (edge * 1.7 * size);
        stroke(mesh, start, tip - 16 * size, (3.4 + edge) * size);
        mesh.addTri(apex, base + wing, notch);
        mesh.addTri(apex, notch, base - wing);
    }
};

// ---- Shadow Minimal Daytime HUD Helpers ----

SvgXWriteAnimationConfig makeDayWriteCfg(SvgXColor strokeCol) {
    return SvgXWriteAnimationConfig{
        .strokeRatio = 0.72,
        .fillStartRatio = 0.66,
        .order = SvgXWriteOrder::Staggered,
        .lagRatio = 0.18,
        .strokeEasing = SvgXWriteEasing::EaseInOutCubic,
        .fillEasing = SvgXWriteEasing::SmoothStep,
        .synthesizeStrokeIfMissing = true,
        .inheritFillColorForSynthesizedStroke = false,
        .synthesizedStrokeColor = strokeCol,
        .synthesizedStrokeWidth = 1.7,
        .fadeOutSynthesizedStrokeAfterFill = true,
        .enableStrokeGlow = false,
    };
}

Element makeDayLabel(std::string_view text, double cx, double cy, double fontSize,
                     Color ink, double alpha, FontWeight weight = FontWeight::Bold,
                     bool onGlobe = false) {
    const double boxW = 360.0;
    const double boxH = fontSize * 1.6;
    Element e = Text(text)
                    .position(PositionMode::Absolute)
                    .left(Length::px(cx - boxW * 0.5))
                    .top(Length::px(cy - boxH * 0.5))
                    .width(Length::px(boxW))
                    .height(Length::px(boxH))
                    .fontSize(Length::px(fontSize))
                    .fontWeight(weight)
                    .color(ink)
                    .textAlign(TextAlign::Center)
                    .opacity(std::clamp(alpha, 0.0, 1.0));
    if (onGlobe) {
        e = std::move(e).textShadow(ShadowSpec{
            .offsetX = Length::px(0.0),
            .offsetY = Length::px(1.5),
            .blur = Length::px(3.5),
            .color = Color(10, 20, 38, 220),
        });
    }
    return e;
}

SvgXNode makeLineSeg(double x0, double y0, double x1, double y1, SvgXColor col, double sw, double alpha) {
    SvgXPath p{};
    p.segments.push_back(SvgXPathSegment{.verb = SvgXPathVerb::MoveTo, .x0 = x0, .y0 = y0});
    p.segments.push_back(SvgXPathSegment{.verb = SvgXPathVerb::LineTo, .x0 = x1, .y0 = y1});
    p.fill.present = false;
    p.stroke.present = true;
    p.stroke.paint.kind = SvgXPaintKind::Color;
    p.stroke.paint.color = col;
    p.stroke.width = sw;
    p.stroke.opacity = std::clamp(alpha, 0.0, 1.0);
    p.stroke.lineCap = SvgXLineCap::Round;
    SvgXNode n{};
    n.payload = std::move(p);
    return n;
}

// Rounded panels, point markers and ripples share a single SVGX contour.
SvgXNode panel(double x, double y, double w, double h, double r, SvgXColor color, double alpha, double outline = 0) {
    SvgXPath p{};
    const double a = x - w / 2, b = x + w / 2, top = y - h / 2, bottom = y + h / 2;
    const double k = 0.55228474983 * r;
    using V = SvgXPathVerb;
    p.segments = {
        {.verb = V::MoveTo, .x0 = a + r, .y0 = top},
        {.verb = V::LineTo, .x0 = b - r, .y0 = top},
        {.verb = V::CubicTo, .x0 = b - r + k, .y0 = top, .x1 = b, .y1 = top + r - k, .x2 = b, .y2 = top + r},
        {.verb = V::LineTo, .x0 = b, .y0 = bottom - r},
        {.verb = V::CubicTo, .x0 = b, .y0 = bottom - r + k, .x1 = b - r + k, .y1 = bottom, .x2 = b - r, .y2 = bottom},
        {.verb = V::LineTo, .x0 = a + r, .y0 = bottom},
        {.verb = V::CubicTo, .x0 = a + r - k, .y0 = bottom, .x1 = a, .y1 = bottom - r + k, .x2 = a, .y2 = bottom - r},
        {.verb = V::LineTo, .x0 = a, .y0 = top + r},
        {.verb = V::CubicTo, .x0 = a, .y0 = top + r - k, .x1 = a + r - k, .y1 = top, .x2 = a + r, .y2 = top},
        {.verb = V::Close}};
    if (outline > 0) {
        p.stroke.present = true;
        p.stroke.paint.kind = SvgXPaintKind::Color;
        p.stroke.paint.color = color;
        p.stroke.width = outline;
        p.stroke.opacity = alpha;
    } else {
        p.fill.present = true;
        p.fill.paint.kind = SvgXPaintKind::Color;
        p.fill.paint.color = color;
        p.fill.opacity = alpha;
    }
    SvgXNode node{};
    node.payload = std::move(p);
    return node;
}

} // namespace

int main(int argc, char** argv) {
    bool previewMode = false;
    bool clean = false;
    bool globe = false;
    std::string platePath;
    double previewTimeSec = 6.5;
    std::string outPath;
    std::uint32_t fps = 30U;
    std::uint32_t spp = 64U;

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "--plate" && i + 1 < argc) {
            platePath = argv[++i];
        } else if (arg == "--globe") {
            globe = true;
        } else if (arg == "--clean") {
            clean = true;
        } else if (arg == "--preview" && i + 1 < argc) {
            previewMode = true;
            previewTimeSec = std::stod(argv[++i]);
        } else if (arg == "--fps" && i + 1 < argc) {
            fps = std::max(1U, static_cast<std::uint32_t>(std::stoul(argv[++i])));
        } else if (arg == "--spp" && i + 1 < argc) {
            spp = std::max(1U, static_cast<std::uint32_t>(std::stoul(argv[++i])));
        } else if (arg[0] != '-') {
            outPath = std::string(arg);
        }
    }

    if (outPath.empty()) {
        outPath = std::string(STUCANVAS_SOURCE_DIR) +
                  (previewMode ? "/video1/icmp_earth_preview.png" : "/video1/icmp_earth_cn_us.mp4");
    }
    if (!platePath.empty() && (!previewMode || clean || platePath == outPath)) {
        std::cerr << "--plate needs --preview and a separate output path without --clean.\n";
        return 1;
    }

    constexpr std::uint32_t kWidth = 2560U;
    constexpr std::uint32_t kHeight = 1440U;
    constexpr double kLogicalW = 1920.0;
    constexpr double kLogicalH = 1080.0;
    constexpr double kHudScale = static_cast<double>(kWidth) / kLogicalW;
    constexpr double kDurationSec = 18.0;
    const std::uint32_t totalFrames = static_cast<std::uint32_t>(std::llround(kDurationSec * static_cast<double>(fps)));

    // Solar System Scope maps (CC BY 4.0), see assets/earth-credits.txt.
    const std::string assets = std::string(STUCANVAS_SOURCE_DIR) + "/video1/assets/";
    ArtStore earthArt;
    const auto [colorTexId, roughTexId] = [&] {
        auto day = loadImageRgba(assets + "8k_earth_daymap.jpg");
        auto rough = loadImageRgba(assets + "8k_earth_specular_map.png");
        if (day.w != rough.w || day.h != rough.h)
            throw std::runtime_error("Earth maps must be registered");
        // Keep coastal colour variation. Suppress the daylight map's pre-lit
        // blue ocean so directional reflection and aerial scattering remain visible.
        std::array<std::array<std::uint8_t, 256>, 3> water{};
        std::array<std::uint8_t, 256> terrain{};
        constexpr float gain[] = {0.073f, 0.164f, 0.292f};
        for (std::size_t v = 0; v < 256; ++v) {
            const auto linear = srgbToLinear(static_cast<float>(v) / 255.0f);
            terrain[v] = linearToSrgbByte(linear * 0.83f);
            for (std::size_t c = 0; c < 3; ++c)
                water[c][v] = linearToSrgbByte(linear * gain[c]);
        }
        for (std::size_t i = 0; i < day.rgba.size(); i += 4) {
            const float sea = rough.rgba[i] / 255.0f;
            // Vary the unresolved wave-slope distribution, not the water colour.
            // The field is periodic around the longitude seam and fixed to Earth.
            float seaRoughness = 0.275f;
            if (sea > 0) {
                const auto px = i / 4;
                const double lon = 2 * kPi * double(px % std::size_t(day.w)) / day.w;
                const double lat = kPi * (0.5 - double(px / std::size_t(day.w)) / day.h);
                const double wind = 0.52 * std::sin(17 * lon + 12 * lat + 2 * std::sin(13 * lat)) +
                                    0.28 * std::sin(51 * lon - 34 * lat + 4 * std::sin(16 * lon)) +
                                    0.20 * std::sin(153 * lon + 85 * lat + 6 * std::cos(53 * lat));
                seaRoughness += float(0.046 * wind * std::cos(lat));
            }
            for (std::size_t c = 0; c < 3; ++c) {
                auto &v = day.rgba[i + c];
                v = static_cast<std::uint8_t>(std::lerp(float(terrain[v]), float(water[c][v]), sea) + 0.5f);
                rough.rgba[i + c] = linearToByte(std::lerp(0.89f, seaRoughness, sea));
            }
        }
        return std::pair{uploadTextureRgba8(earthArt, day, true), uploadTextureRgba8(earthArt, rough, false)};
    }();
    const auto normalTexId = uploadTextureRgba8(earthArt, loadImageRgba(assets + "8k_earth_normal_map.png"), false);
    const auto nightTexId = uploadTextureRgba8(
        earthArt,
        loadImageRgba(std::string(STUCANVAS_SOURCE_DIR) + "/exports/earth_fixed/mid/earth_nightlights_4k.png"), true);
    std::vector<float> cloudUvs, cloudNormals;
    const auto [cloudTexId, cloudMesh] = [&] {
        auto img = loadImageRgba(assets + "8k_earth_clouds.jpg");
        for (std::size_t i = 0; i < img.rgba.size(); i += 4) {
            const float a = img.rgba[i] / 255.0f;
            img.rgba[i] = linearToByte(a * (1.28f - 0.28f * a));
        }
        return std::pair{uploadTextureRgba8(earthArt, img, false, true),
                         makeUvSphere(1.00045, 1280, 640, cloudUvs, cloudNormals, &img)};
    }();
    // Keep stellar positions and relative colours in the panorama. Suppress
    // diffuse sky and the faintest stars at the exposure of the sunlit Earth.
    const auto starTexId = [&] {
        auto sky = loadImageRgba(assets + "8k_stars_milky_way.jpg");
        std::array<float,256> response{};
        for (std::size_t i = 0; i < response.size(); ++i)
            response[i] = float(0.32 + 0.68 * smoothstep(142, 248, double(i)));
        for (std::size_t i = 0; i < sky.rgba.size(); i += 4) {
            const auto peak = std::max({sky.rgba[i], sky.rgba[i+1], sky.rgba[i+2]});
            const float gain = response[peak];
            for (std::size_t c = 0; c < 3; ++c)
                sky.rgba[i+c] = static_cast<std::uint8_t>(sky.rgba[i+c] * gain + 0.5f);
        }
        return uploadTextureRgba8(earthArt, sky, true);
    }();

    std::vector<float> earthUvs, earthNormals;
    const Mesh3d earthMesh = makeUvSphere(1.0, 1024, 512, earthUvs, earthNormals);
    const Volume3d atmoVol = makeAtmosphereVolume(384, 1.000, 1.026);

    // Quantize only the night-light gain. All bands share the same 8K surface
    // textures, so a rotating terminator never requires a new texture upload.
    constexpr std::size_t twilightLevels = 13;
    std::array<std::uint32_t, twilightLevels> ground{};
    for (std::size_t i = 0; i < ground.size(); ++i) {
        const float gain = float(i) / float(ground.size() - 1);
        ground[i] = earthArt.addOpenPbrMaterial(makeOpenPbrMaterial({
            .baseColor = {1.0f, 1.0f, 1.0f, 1.0f},
            .metallic = 0.0f,
            .roughness = 1.0f,
            .ior = 1.333f,
            .emissive = {1.0f, 0.58f, 0.24f},
            .emissiveIntensity = 0.42f * gain,
            .baseColorMapId = colorTexId,
            .roughnessMapId = roughTexId,
            .normalMapId = normalTexId,
            .emissiveMapId = i ? nightTexId : 0U,
            .normalScale = 0.52f,
        }));
    }
    const auto cloudMat = earthArt.addOpenPbrMaterial(makeOpenPbrMaterial({
        .baseColor = {0.98f, 0.99f, 1.0f, 1.0f},
        .metallic = 0.0f,
        .roughness = 0.92f,
        .alphaBlend = true,
        .baseColorMapId = cloudTexId,
    }));
    const auto atmoMat = earthArt.addVolumeMaterial(VolumeMaterialNode{
        .kind = VolumeKind::Heterogeneous,
        .scatteringColorLinearRgb = {0.175f, 0.465f, 1.0f, 1.0f},
        .absorptionColorLinearRgb = {0.0f, 0.0f, 0.0f},
        .densityPerMeter = 15.8f,
        .henyeyGreensteinG = 0.12f,
        .multiScatterBoostFactor = 0.09f,
        .rayleighPhaseMixWeight = 0.92f,
    });

    const Vec3 sunlight = norm3({0.82, 0.49, 0.21});
    const auto positions = earthMesh.positions();
    auto groundItems = [&](const Mat4dColMajor &model) {
        struct Patch {
            std::vector<double> xyz;
            std::vector<float> uv, normal;
            std::vector<std::uint32_t> indices;
        };
        std::array<Patch, twilightLevels> patches;
        const auto count = positions.size() / 3;
        std::vector<float> incidence(count);
        for (std::size_t i = 0; i < count; ++i) {
            const Vec3 p{positions[3 * i], positions[3 * i + 1], positions[3 * i + 2]};
            incidence[i] = float(dot3(transformMat4Point(model, p), sunlight));
        }
        // Retain the last local index per vertex. Duplicates at a band edge
        // have identical position, UV and normal on either side.
        std::vector<std::uint32_t> local(count);
        std::vector<int> previous(count, -1);
        const auto &indices = earthMesh.indices();
        for (std::size_t i = 0; i < indices.size(); i += 3) {
            const double cosine = (incidence[indices[i]] + incidence[indices[i + 1]] + incidence[indices[i + 2]]) / 3.0;
            const auto band =
                static_cast<std::size_t>(std::lround(double(ground.size() - 1) * smoothstep(0.0, 0.18, -cosine)));
            auto &patch = patches[band];
            for (std::size_t j = i; j < i + 3; ++j) {
                const auto v = indices[j];
                if (previous[v] != static_cast<int>(band)) {
                    previous[v] = static_cast<int>(band);
                    local[v] = static_cast<std::uint32_t>(patch.xyz.size()/3);
                    patch.xyz.insert(patch.xyz.end(), &positions[3*v], &positions[3*v]+3);
                    patch.normal.insert(patch.normal.end(), &earthNormals[3*v], &earthNormals[3*v]+3);
                    patch.uv.insert(patch.uv.end(), &earthUvs[2*v], &earthUvs[2*v]+2);
                }
                patch.indices.push_back(local[v]);
            }
        }
        std::vector<DrawItem> items;
        for (std::size_t i = 0; i < patches.size(); ++i) {
            auto& patch = patches[i];
            if (patch.indices.empty())
                continue;
            items.push_back({.geometry = Mesh3d::fromRaw(std::move(patch.xyz), std::move(patch.indices)),
                             .modelMatrixColMajor = model, .overrideMaterialId = ground[i],
                             .customUvs = std::move(patch.uv), .customNormals = std::move(patch.normal)});
        }
        return items;
    };

    // Faint star field and a single distant sun.
    SceneSettings3D earthScene{};
    earthScene.environment = SceneEnvironment3D{
        .kind = EnvironmentKind::HdriMap,
        .environmentIntensityScale = 0.82f,
        .environmentRotationYawRad = 1.57f,
        .hdriTextureId = starTexId,
        .hdriMisEnabled = false,
    };
    earthScene.lights = {
        SceneLight3D{
            .id = 1U,
            .kind = LightKind::Directional,
            .travelDirection = {-sunlight.x, -sunlight.y, -sunlight.z},
            .colorLinearRgb = {1.0f, 0.986f, 0.965f},
            .intensityInSelectedUnit = 7.7,
        },
    };
    // Native 1440p to retain fine weather fronts and coastlines.
    earthScene.denoiser.enabled = true;
    earthScene.denoiser.backend = DenoiserBackend::OptiX;
    earthScene.denoiser.guides.albedoGuideEnabled = false;
    earthScene.denoiser.guides.normalGuideEnabled = true;
    earthScene.dlss.enabled = false;

    // Precompile Typst outlines once for the animated captions.
    constexpr SvgXColor kInkWhite{244, 248, 255, 255};

    const SvgXDocument mathChecksum = compileTypstMathOutlines(
        R"(C = not (sum_(k=0)^(n-1) w_k mod (2^(16) - 1)))", 32.0, Color(255, 255, 255, 255), true);
    const SvgXDocument mathRtt = compileTypstMathOutlines(
        R"("RTT" = t_"rx" - t_"tx")", 32.0, Color(255, 255, 255, 255), true);
    const SvgXDocument mathTtl = compileTypstMathOutlines(
        R"("TTL"_(k+1) = "TTL"_k - 1, quad "TTL" = 0 arrow.r 11)", 30.0, Color(255, 255, 255, 255), true);

    // Geographic coordinates of China <-> USA trans-Pacific ICMP route
    //    CN: Shanghai (31.23°N, 121.47°E)
    //    R1: Tokyo    (35.68°N, 139.69°E)
    //    R2: Honolulu (21.31°N, 202.14°E / 157.86°W)
    //    US: Los Angeles (34.05°N, 241.76°E / 118.24°W)
    const Vec3 geoCN = geoLatLonToUnit(31.23, 121.47);
    const Vec3 geoR1 = geoLatLonToUnit(35.68, 139.69);
    const Vec3 geoR2 = geoLatLonToUnit(21.31, 202.14);
    const Vec3 geoUS = geoLatLonToUnit(34.05, 241.76);
    const std::array<Vec3, 4> geoHops = {geoCN, geoR1, geoR2, geoUS};

    // Unlit Vector materials keep the route colours independent of the sun.
    auto makeFlatVectorArt = [](std::array<float, 4> rgba) -> VectorArtNode {
        return VectorArtNode{
            .primaryColor = rgba,
            .secondaryColor = rgba,
            .accentColor = rgba,
            .colorMode = VectorColorMode::Solid,
            .shadingMode = VectorShadingMode::Unlit,
            .glowIntensity = 0.0f,
            .enableLighting = false,
            .ambientStrength = 1.0f,
            .diffuseStrength = 0.0f,
            .specularStrength = 0.0f,
        };
    };

    ArtStore vecArt;
    const auto inkArt = vecArt.addVectorArt(makeFlatVectorArt({0.018f, 0.06f, 0.13f, 1}));
    const auto lightArt = vecArt.addVectorArt(makeFlatVectorArt({0.90f,0.99f,1,1}));
    const auto trackArt = vecArt.addVectorArt(makeFlatVectorArt({0.67f,0.81f,0.88f,1}));
    const std::array<SvgXColor,4> accents{{
        {48,194,255,255}, {61,240,187,255}, {255,190,68,255}, {255,93,91,255}
    }};
    std::array<std::uint32_t,4> routeArt{};
    for (std::size_t i=0; i<accents.size(); ++i) {
        const auto c = accents[i];
        routeArt[i] = vecArt.addVectorArt(makeFlatVectorArt({c.r/255.f,c.g/255.f,c.b/255.f,1}));
    }

    GraphicsHub hub;

    auto renderComposedFrame = [&](double tSec) -> GpuImageHandle {
        // ---- Smooth Earth Rotation & Camera Choreography (China -> Pacific -> USA -> Mid-Pacific -> USA) ----
        // Yaw that centers each region at +Z:
        //   Shanghai: -121.5°, Mid-Pacific: -182.0°, Los Angeles: -241.8°
        const double rotToPacific = bezierSmooth(3.4, 7.2, tSec);
        const double rotToUs = bezierSmooth(6.6, 9.6, tSec);
        const double rotBackMid = bezierSmooth(10.0, 12.6, tSec);
        const double rotFinalUs = bezierSmooth(14.0, 16.4, tSec);

        // Smooth continuous longitude sweep keeping active packets centered on the sunlit globe!
        double yawDeg = -132.0;
        yawDeg += (-182.0 - (-132.0)) * rotToPacific;
        yawDeg += (-226.0 - (-182.0)) * rotToUs;
        yawDeg += (-168.0 - (-226.0)) * rotBackMid;
        yawDeg += (-214.0 - (-168.0)) * rotFinalUs;

        const double tiltDeg = -8.0;
        const double cloudYawDeg = yawDeg + 0.18 * (tSec / kDurationSec);

        const double pullOut = std::sin(kPi * bezierSmooth(3.5, 10.2, tSec)) * 0.28 +
                               std::sin(kPi * bezierSmooth(10.5, 17.5, tSec)) * 0.18;

        const Camera3DConfig cam{
            .eyePositionMeters = {0.0, 0.78 + 0.08 * pullOut, 2.38 + 0.32 * pullOut},
            .targetPositionMeters = {0.0, globe ? 0.0 : 0.26, 0.0},
            .upDirection = {0.0, 1.0, 0.0},
            .verticalFovDegrees = globe ? 52.5 : 37.8,
            .exposureOffsetEv = -0.27,
        };

        const Mat4dColMajor earthModel = makeRotationYThenZColMajor(yawDeg, tiltDeg);
        const Mat4dColMajor cloudModel = makeRotationYThenZColMajor(cloudYawDeg, tiltDeg);

        // World-space unit vectors of the 4 geographic cities on the rotated Earth
        std::array<Vec3, 4> worldHops{};
        for (std::size_t i = 0; i < 4U; ++i) {
            worldHops[i] = norm3(transformMat4Point(earthModel, geoHops[i]));
        }

        // Slowly drift the 8K Milky Way starfield behind the rotating Earth
        SceneSettings3D frameEarthScene = earthScene;
        frameEarthScene.environment.environmentRotationYawRad =
            static_cast<float>(1.57 + 0.14 * (tSec / kDurationSec));

        // ---- PASS 1: Vortex 8K Earth + 384^3 volumetric atmosphere ----
        auto items = groundItems(earthModel);
        items.push_back({.geometry = cloudMesh, .modelMatrixColMajor = cloudModel,
                         .overrideMaterialId = cloudMat, .customUvs = cloudUvs, .customNormals = cloudNormals});
        items.push_back({.geometry = atmoVol, .overrideMaterialId = atmoMat});
        const GpuImageHandle earthImg = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .art = &earthArt,
            .items = std::move(items),
            .camera = cam,
            .rayTraceSamplesPerPixelOverride = spp,
            .rayTraceMaxTotalBouncesOverride = 6,
            .sceneSettings = frameEarthScene,
        });

        if (previewMode && !platePath.empty())
            hub.exportPng(earthImg, platePath);
        if (clean)
            return earthImg;

        // ---- PASS 2: geographic routes rendered by StuCanvas Vector ----
        const double masterAlpha = bezierOut(0, 0.6, tSec) * (1 - bezierSmooth(17.4, 18, tSec));
        const double nodeAppear = bezierOut(0.4, 1.5, tSec);
        const double guide = bezierSmooth(1.2, 2.6, tSec);
        const double barWrite = bezierOut(15.5, 16.1, tSec);
        const double reqFade = 1 - bezierSmooth(9.6, 10.4, tSec);
        const double repFade = 1 - bezierSmooth(10.3, 10.9, tSec);
        const double ttlFade = 1 - bezierSmooth(14.5, 15, tSec);
        std::array<ProjectedPoint, 4> pins;
        auto project = [&](Vec3 p) { return projectWorldPoint(p, cam, kLogicalW, kLogicalH); };
        for (std::size_t i = 0; i < pins.size(); ++i)
            pins[i] = project(worldHops[i]);
        MeshAccum keyline, dashes, shine;
        std::array<MeshAccum, 4> ribbons;
        auto route = [&](std::size_t from, std::size_t to, double progress, double fade, int channel) {
            if (fade <= 0.01 || progress <= 0.001)
                return;
            const auto a = channel == 3 ? slerpUnit(worldHops[from], worldHops[to], 0.11) : worldHops[from];
            const auto b = worldHops[to];
            RouteLine line;
            const auto tip = slerpUnit(a, b, progress);
            const bool showHead = project(tip).visible;
            const int n = std::max(4, int(std::ceil(180 * progress)));
            for (int k = 0; k <= n; ++k) {
                const double u = progress * k / n;
                const auto p = project(slerpUnit(a, b, u));
                if (p.visible)
                    line.append({p.sx - kLogicalW / 2, kLogicalH / 2 - p.sy, 0});
            }
            if (line.length() < 4)
                return;
            if (channel < 0) {
                for (double d = 12; d < line.length() - 12; d += 16) {
                    const double end = std::min(d + 7, line.length() - 12);
                    line.stroke(keyline, d, end, 2 * fade);
                    line.stroke(dashes, d, end, 0.95 * fade);
                }
                return;
            }
            // Offset each direction to its own side and converge at real nodes.
            RouteLine lane;
            const double separation = 12 * std::min(1.0, line.length() / 95);
            const auto endPin = pins[to];
            for (std::size_t k = 0; k < line.path.size(); ++k) {
                const auto p = line.path[k];
                double offset = separation;
                if (!pins[from].visible)
                    offset *= smoothstep(0, 48, line.distances[k]);
                if (!endPin.visible && !showHead)
                    offset *= smoothstep(0, 48, line.length() - line.distances[k]);
                if (pins[from].visible)
                    offset *= smoothstep(0, 55, line.distances[k]);
                if (endPin.visible)
                    offset *=
                        smoothstep(0, 55, std::hypot(p.x + kLogicalW / 2 - endPin.sx, p.y - kLogicalH / 2 + endPin.sy));
                lane.append(p + line.normal(line.distances[k]) * offset);
            }
            const double start = channel != 3 && pins[from].visible ? 9 : 0;
            double end = lane.length();
            if (endPin.visible) {
                const auto p = lane.path.back();
                const double gap = std::hypot(p.x + kLogicalW / 2 - endPin.sx, p.y - kLogicalH / 2 + endPin.sy);
                end -= std::max(0.0, 17 - gap);
            }
            if (end < start + 3)
                return;
            auto &core = ribbons[static_cast<std::size_t>(channel)];
            if (showHead) {
                lane.arrow(keyline, start, end, fade, 2.1);
                lane.arrow(core, start, end, fade, 0);
            } else {
                lane.stroke(keyline, start, end, 5.5 * fade);
                lane.stroke(core, start, end, 3.4 * fade);
            }
            const double shaft = end - (showHead ? 21 : 0);
            // Moving highlights indicate the flow direction even with a hidden tip.
            for (double d = std::fmod(tSec * 110, 114.0) - 32; d < shaft; d += 114) {
                lane.stroke(shine, std::max(start, d), std::min(shaft, d + 24), 1.25 * fade);
            }
        };
        if (tSec < 4.35 || (tSec >= 10.2 && tSec < 15.2)) {
            const double f =
                tSec < 4.35 ? guide * (1 - bezierSmooth(4, 4.35, tSec)) : envelope(10.2, 10.8, 14.5, 15.2, tSec);
            for (std::size_t h = 0; h < 3; ++h)
                route(h, h + 1, 1, f, -1);
        }
        auto hop = [&](std::size_t a, std::size_t b, double t0, double t1, int c, double fade, double stop = 1.0) {
            route(a, b, stop * bezierSmooth(t0, t1, tSec), fade, c);
        };
        hop(0, 1, 4, 4.9, 0, reqFade);
        hop(1, 2, 4.9, 6.2, 0, reqFade);
        hop(2, 3, 6.2, 7.2, 0, reqFade);
        hop(3, 2, 7.4, 8.2, 1, repFade);
        hop(2, 1, 8.2, 9.3, 1, repFade);
        hop(1, 0, 9.3, 10.1, 1, repFade);
        hop(0, 1, 11, 11.7, 0, ttlFade);
        hop(1, 2, 11.7, 12.7, 0, ttlFade);
        hop(2, 1, 13, 13.8, 2, ttlFade);
        hop(1, 0, 13.8, 14.4, 2, ttlFade);
        hop(2, 3, 15, 16, 0, 1, 0.89);
        hop(3, 2, 16.25, 17.4, 3, 1);
        std::vector<DrawItem> vecItems;
        auto push = [&](MeshAccum &mesh, std::uint32_t art, double depth) {
            if (mesh.empty())
                return;
            // Constant screen coordinates on consecutive planes to avoid z-fighting.
            for (std::size_t i = 0; i < mesh.pos.size(); i += 3) {
                mesh.pos[i] *= (540 - depth) / 540;
                mesh.pos[i + 1] *= (540 - depth) / 540;
                mesh.pos[i + 2] = depth;
            }
            vecItems.push_back(
                {.geometry = Vector::fromMesh(mesh.toMesh()).withVectorArt(art), .overrideMaterialId = art});
        };
        push(keyline, inkArt, 0);
        push(dashes, trackArt, 1);
        for (std::size_t i = 0; i < ribbons.size(); ++i)
            push(ribbons[i], routeArt[i], 2 + double(i));
        push(shine, lightArt, 6);
        std::vector<BlendLayer> blendLayers;
        if (!vecItems.empty()) {
            const auto vectorImage = hub.cmdDraw(DrawRequest{.width = kWidth,
                                                             .height = kHeight,
                                                             .art = &vecArt,
                                                             .items = std::move(vecItems),
                                                             .camera = {.eyePositionMeters = {0, 0, 540},
                                                                        .targetPositionMeters = {0, 0, 0},
                                                                        .upDirection = {0, 1, 0},
                                                                        .verticalFovDegrees = 90},
                                                             .clearColor = {0, 0, 0, 0},
                                                             .msaaSamples = 8U});
            blendLayers.push_back(
                {.image = vectorImage, .opacity = static_cast<float>(masterAlpha), .blendMode = BlendMode::Normal});
        }

        // ---- PASS 3: SVGX markers, Shadow labels and animated Typst formulas ----

        const double titleWrite = bezierSmooth(0.2, 1.5, tSec);
        const double headerAlpha = envelope(1.0, 1.7, 4.1, 4.7, tSec);
        const double headerWrite = bezierSmooth(1.1, 2.2, tSec);
        const double csumWrite = bezierSmooth(2.0, 3.2, tSec);
        const double csumAlpha = envelope(1.9, 2.4, 4.2, 4.8, tSec);
        const double rttWrite = bezierSmooth(7.6, 8.8, tSec);
        const double rttAlpha = envelope(7.5, 8.0, 10.2, 10.8, tSec);
        const double rttProgress = bezierSmooth(4.0, 10.0, tSec);
        const double ttlWrite = bezierSmooth(11.3, 12.5, tSec);
        const double ttlAlpha = envelope(11.2, 11.7, 14.3, 14.9, tSec);

        constexpr SvgXColor navy{4, 15, 31, 255};
        constexpr SvgXColor frost{185, 221, 241, 255};
        constexpr std::array<double, 4> widths{170, 134, 162, 204};
        constexpr std::array<double, 4> dxs{-70, 66, -22, 50};
        constexpr std::array<double, 4> dys{-74, -84, 86, -83};
        const auto stopPoint = project(slerpUnit(worldHops[2], worldHops[3], 0.89));
        std::array<double, 4> pinAlpha{};
        for (std::size_t i = 0; i < 4; ++i) {
            const Vec3 eye{cam.eyePositionMeters.x, cam.eyePositionMeters.y, cam.eyePositionMeters.z};
            pinAlpha[i] =
                pins[i].visible ? masterAlpha * nodeAppear * smoothstep(1.07, 1.19, dot3(eye, worldHops[i])) : 0;
        }
        Element hudCanvas =
            Canvas([=](const LayoutRect &, SvgXGroup &g) {
                auto line = [&](double x, double y, double x1, double y1, SvgXColor color, double width, double alpha) {
                    g.children.push_back(makeLineSeg(x, y, x1, y1, color, width, alpha));
                };
                auto circle = [&](double x, double y, double r, SvgXColor color, double alpha, double width = 0) {
                    g.children.push_back(panel(x, y, r * 2, r * 2, r, color, alpha, width));
                };
                // Small echo trace for the title.
                const double titleA = masterAlpha * titleWrite;
                const std::array<double, 7> wave{0, 0, -10, 18, -21, 0, 0};
                for (std::size_t i = 1; i < wave.size(); ++i) {
                    const double x = 56 + double(i) * 8;
                    line(x - 8, 68 + wave[i - 1], x, 68 + wave[i], accents[0], 3, titleA);
                }
                line(224, 52, 224, 84, frost, 1, titleA * 0.5);
                line(304, 63, 348, 63, accents[0], 2, titleA);
                line(348, 63, 341, 57, accents[0], 2, titleA);
                line(348, 74, 304, 74, accents[1], 2, titleA);
                line(304, 74, 311, 80, accents[1], 2, titleA);

                // Each label follows the projected geographic point. Keep the return lane clear.
                for (std::size_t i = 0; i < 4; ++i) {
                    const double alpha = pinAlpha[i];
                    if (alpha < 0.001)
                        continue;
                    const auto x = pins[i].sx, y = pins[i].sy;
                    const double lx = x + dxs[i], ly = y + dys[i], w = widths[i];
                    const SvgXColor tint = i == 3 && tSec > 16 ? accents[3]
                                                               : (i == 2 && tSec >= 12.65 && tSec < 14.9
                                                                      ? accents[2]
                                                                      : (i == 0 || i == 3 ? accents[0] : frost));
                    const double bend = y + 0.54 * dys[i];
                    const double ex = x + 0.36 * dxs[i];
                    for (int edge = 1; edge >= 0; --edge) {
                        const auto color = edge ? navy : frost;
                        const double sw = edge ? 3.8 : 1.5;
                        line(x, y, ex, bend, color, sw, alpha * 0.9);
                        line(ex, bend, ex, ly, color, sw, alpha * 0.9);
                    }
                    g.children.push_back(panel(lx, ly, w, 38, 9, navy, alpha * 0.91));
                    g.children.push_back(panel(lx, ly, w, 38, 9, frost, alpha * 0.45, 1));
                    g.children.push_back(panel(lx - w / 2 + 23, ly, 36, 28, 6, tint, alpha));
                    const double start = i == 0 ? 3.8 : i == 2 ? 12.65 : tSec > 15 ? 16 : 7.15;
                    if (i != 1 && tSec > start && tSec < start + 1.2) {
                        const auto pulse = window01(start, start + 1.2, tSec);
                        const double r = 16 + 42 * std::sqrt(pulse);
                        circle(x, y, r, tint, alpha * (1 - pulse), 2.6);
                        circle(x, y, r * 0.77, tint, alpha * (1 - pulse) * 0.6, 1.5);
                    }
                    circle(x, y, 16, navy, alpha);
                    circle(x, y, 13, tint, alpha, 2.6);
                    circle(x, y, 6.8, kInkWhite, alpha);
                }
                // Short striped gate perpendicular to the final approach.
                if (barWrite > 0.001 && stopPoint.visible && pins[3].visible) {
                    const auto along = norm3({pins[3].sx - stopPoint.sx, pins[3].sy - stopPoint.sy, 0});
                    const Vec3 side{-along.y, along.x, 0};
                    const auto c = Vec3{stopPoint.sx, stopPoint.sy, 0} + along * 4;
                    const auto a = c - side * (31 * barWrite), b = c + side * (31 * barWrite);
                    line(a.x, a.y, b.x, b.y, navy, 15, masterAlpha);
                    line(a.x, a.y, b.x, b.y, accents[3], 10, masterAlpha);
                    for (int i = -2; i <= 2; ++i) {
                        const auto q = c + side * (12 * i * barWrite);
                        const auto d = side * 2.0 + along * 3.0;
                        line(q.x - d.x, q.y - d.y, q.x + d.x, q.y + d.y, kInkWhite, 3, masterAlpha * barWrite);
                    }
                }
                auto caption = [&](double y, double w, double h, double a) {
                    if (a < 0.001)
                        return;
                    g.children.push_back(panel(960, y, w, h, 18, navy, 0.84 * masterAlpha * a));
                    g.children.push_back(panel(960, y, w, h, 18, frost, 0.3 * masterAlpha * a, 1.1));
                };
                caption(930, 854, 186, headerAlpha);
                caption(936, 406, 142, rttAlpha);
                caption(920, 758, 100, ttlAlpha);
                if (headerAlpha > 0.01) {
                    const double hx = 560.0, hy = 948.0, hw = 800.0, hh = 56.0;
                    const double p = headerWrite;
                    const double a = masterAlpha * headerAlpha;
                    g.children.push_back(makeLineSeg(hx, hy, hx + hw * p, hy, frost, 1.5, a * 0.72));
                    g.children.push_back(makeLineSeg(hx, hy + hh, hx + hw * p, hy + hh, frost, 1.5, a * 0.72));
                    g.children.push_back(makeLineSeg(hx, hy, hx, hy + hh * p, frost, 1.5, a * 0.72));
                    g.children.push_back(makeLineSeg(hx + hw, hy, hx + hw, hy + hh * p, frost, 1.5, a * 0.72));
                    const std::array<double, 4> divs = {hx + 120.0, hx + 240.0, hx + 440.0, hx + 620.0};
                    for (double dx : divs) {
                        g.children.push_back(makeLineSeg(dx, hy, dx, hy + hh * p, frost, 1.2, a * 0.55));
                    }
                }
            }).size(Length::px(kLogicalW), Length::px(kLogicalH));

        std::vector<Element> hudLayers;
        hudLayers.push_back(hudCanvas);
        const Color paper(244, 249, 255, 255);
        hudLayers.push_back(makeDayLabel("ICMP", 163, 68, 34, paper, masterAlpha * titleWrite));
        hudLayers.push_back(makeDayLabel("CN", 267, 68, 24, paper, masterAlpha * titleWrite));
        hudLayers.push_back(makeDayLabel("US", 382, 68, 24, paper, masterAlpha * titleWrite));
        constexpr std::array<std::string_view, 4> codes{"CN", "R1", "R2", "US"};
        constexpr std::array<std::string_view, 4> cities{"Shanghai", "Tokyo", "Honolulu", "Los Angeles"};
        for (std::size_t i = 0; i < 4; ++i) {
            if (pinAlpha[i] < 0.001)
                continue;
            const double x = pins[i].sx + dxs[i], y = pins[i].sy + dys[i];
            hudLayers.push_back(
                makeDayLabel(codes[i], x - widths[i] / 2 + 23, y, 16, Color(4, 15, 31, 255), pinAlpha[i]));
            hudLayers.push_back(makeDayLabel(cities[i], x + 21, y, 20, paper, pinAlpha[i]));
        }

        // Act I wireframe header cell labels (crisp white with subtle shadow over sunlit ocean)
        const double cellA = masterAlpha * headerAlpha * bezierSmooth(1.7, 2.3, tSec);
        hudLayers.push_back(
            makeDayLabel("TYPE 8", 620.0, 976.0, 19.0, Color(255, 255, 255, 255), cellA, FontWeight::Bold, true));
        hudLayers.push_back(
            makeDayLabel("CODE 0", 740.0, 976.0, 19.0, Color(255, 255, 255, 255), cellA, FontWeight::Bold, true));
        hudLayers.push_back(
            makeDayLabel("CHECKSUM", 900.0, 976.0, 19.0, Color(255, 255, 255, 255), cellA, FontWeight::Bold, true));
        hudLayers.push_back(
            makeDayLabel("ID", 1090.0, 976.0, 19.0, Color(241, 245, 249, 255), cellA, FontWeight::Bold, true));
        hudLayers.push_back(
            makeDayLabel("SEQ", 1270.0, 976.0, 19.0, Color(241, 245, 249, 255), cellA, FontWeight::Bold, true));

        const ShadowSpec formulaShadow{
            .offsetX = Length::px(0.0),
            .offsetY = Length::px(2.0),
            .blur = Length::px(5.0),
            .color = Color(10, 22, 44, 210),
        };

        // Written Formula 1: Checksum (Act I)
        hudLayers.push_back(
            Box(Svg(mathChecksum).write(csumWrite, makeDayWriteCfg(kInkWhite)))
                .position(PositionMode::Absolute)
                .left(0_px)
                .top(862_px)
                .width(Length::px(kLogicalW))
                .align(Align::Center)
                .justify(Justify::Center)
                .shadow(formulaShadow)
                .opacity(masterAlpha * csumAlpha));

        // Written Formula 2: RTT + trans-Pacific ms readout (Act II)
        hudLayers.push_back(
            Box(Svg(mathRtt).write(rttWrite, makeDayWriteCfg(kInkWhite)))
                .position(PositionMode::Absolute)
                .left(0_px)
                .top(888_px)
                .width(Length::px(kLogicalW))
                .align(Align::Center)
                .justify(Justify::Center)
                .shadow(formulaShadow)
                .opacity(masterAlpha * rttAlpha));
        hudLayers.push_back(makeDayLabel(std::format("{:.1f} ms", 148.2 * rttProgress),
                                         960.0, 972.0, 26.0, Color(255, 255, 255, 255),
                                         masterAlpha * rttAlpha, FontWeight::Bold, true));

        // Written Formula 3: TTL Decrement (Act III)
        hudLayers.push_back(
            Box(Svg(mathTtl).write(ttlWrite, makeDayWriteCfg(kInkWhite)))
                .position(PositionMode::Absolute)
                .left(0_px)
                .top(900_px)
                .width(Length::px(kLogicalW))
                .align(Align::Center)
                .justify(Justify::Center)
                .shadow(formulaShadow)
                .opacity(masterAlpha * ttlAlpha));

        // Minimal top-right phase indicator (crisp bright colors over deep space)
        hudLayers.push_back(makeDayLabel("TYPE 8   ECHO REQUEST", 1680.0, 74.0, 22.0, Color(48, 194, 255, 255),
                                         masterAlpha * envelope(3.9, 4.3, 7.1, 7.5, tSec)));
        hudLayers.push_back(makeDayLabel("TYPE 0   ECHO REPLY", 1680.0, 74.0, 22.0, Color(61, 240, 187, 255),
                                         masterAlpha * envelope(7.3, 7.7, 10.3, 10.7, tSec)));
        hudLayers.push_back(makeDayLabel("TYPE 11   TIME EXCEEDED", 1670.0, 74.0, 22.0, Color(255, 190, 68, 255),
                                         masterAlpha * envelope(10.9, 11.3, 14.4, 14.8, tSec)));
        hudLayers.push_back(makeDayLabel("TYPE 3   UNREACHABLE", 1680.0, 74.0, 22.0, Color(255, 93, 91, 255),
                                         masterAlpha * envelope(14.9, 15.3, 17.5, 18.0, tSec)));

        Element hudRoot = Stack(std::move(hudLayers)).size(Length::px(kLogicalW), Length::px(kLogicalH));
        const SvgX2d hudSvg = hudRoot.toSvgX2d({
            .widthPx = kLogicalW,
            .heightPx = kLogicalH,
            .includeBackgroundRect = false,
            .canvasBackground = Color(0, 0, 0, 0),
        });
        const SvgX2d hudScaled = hudSvg.transform({.sx = kHudScale, .sy = kHudScale}, "", true);
        SvgXDocument hudDoc = hudScaled.document();
        hudDoc.width = static_cast<double>(kWidth);
        hudDoc.height = static_cast<double>(kHeight);

        const GpuImageHandle hudImg = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .items = {{.geometry = SvgX2d(std::move(hudDoc))}},
            .clearColor = {0.0f, 0.0f, 0.0f, 0.0f},
            .msaaSamples = 8U,
        });

        // ---- PASS 4: GPU BlendImages (Vortex Earth + Vector Surface Arrows + Shadow Daytime HUD) ----
        blendLayers.push_back(BlendLayer{.image = hudImg, .opacity = 1.0f, .blendMode = BlendMode::Normal});
        return hub.cmdBlendImages(earthImg, blendLayers);
    };

    if (previewMode) {
        const auto t0 = std::chrono::steady_clock::now();
        const GpuImageHandle finalImg = renderComposedFrame(previewTimeSec);
        hub.exportPng(finalImg, outPath);
        hub.submitAndReclaim();
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        std::cout << "Exported Daytime Earth ICMP preview PNG at t=" << previewTimeSec
                  << "s (" << ms << " ms) -> " << outPath << '\n';
        return 0;
    }

    {
        const VideoEncoder encoder = hub.createVideoEncoder(VideoEncodeConfig{
            .outputPath = outPath,
            .width = kWidth,
            .height = kHeight,
            .fps = fps,
            .bitrate = 36000000,
            .gopSize = fps,
            .codec = VideoCodecKind::HEVC,
        });

        const auto startClock = std::chrono::steady_clock::now();
        for (std::uint32_t f = 0; f < totalFrames; ++f) {
            const double tSec = static_cast<double>(f) / static_cast<double>(fps);
            const GpuImageHandle finalImg = renderComposedFrame(tSec);
            hub.cmdEncodeVideoFrame(encoder, finalImg, static_cast<std::int64_t>(f));
            hub.submitAndReclaim();
            if (f % fps == 0U || f + 1U == totalFrames) {
                const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - startClock).count();
                std::cout << "Frame " << (f + 1U) << " / " << totalFrames
                          << " (elapsed " << elapsed << " s)\n" << std::flush;
            }
        }
        const double totalSec = std::chrono::duration<double>(std::chrono::steady_clock::now() - startClock).count();
        std::cout << "Rendered Daytime Earth CN<->US ICMP video (" << totalFrames << " frames @ " << fps
                  << " fps, " << totalSec << " s) -> " << outPath << '\n';
    }
    return 0;
}
