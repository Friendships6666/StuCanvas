#pragma once

namespace stucanvas::modeling::vector_detail {

inline stucanvas::svgx::SvgXColor rgbaFloatToSvgX(const std::array<float, 4>& c) noexcept {
    const auto toByte = [](float v) noexcept -> std::uint8_t {
        const float clamped = std::clamp(v, 0.0f, 1.0f);
        return static_cast<std::uint8_t>(std::lround(clamped * 255.0f));
    };
    return {toByte(c[0]), toByte(c[1]), toByte(c[2]), toByte(c[3])};
}

inline std::array<float, 4> lerpRgba(const std::array<float, 4>& a, const std::array<float, 4>& b, float t) noexcept {
    const float u = std::clamp(t, 0.0f, 1.0f);
    return {
        a[0] + (b[0] - a[0]) * u,
        a[1] + (b[1] - a[1]) * u,
        a[2] + (b[2] - a[2]) * u,
        a[3] + (b[3] - a[3]) * u,
    };
}

inline void appendArrowToMesh(VectorMesh& out,
                       Point3d start,
                       Point3d end,
                       double shaftRadius,
                       double headRadius,
                       double headLength,
                       std::uint32_t radialSegments,
                       const std::array<float, 4>* vertexColor) {
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double dz = end.z - start.z;
    const double totalLen = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (totalLen < 1e-6) {
        return;
    }
    const std::uint32_t segs = std::max(6U, radialSegments);
    const Point3d dir{dx / totalLen, dy / totalLen, dz / totalLen};
    const Point3d ref = (std::abs(dir.y) < 0.95) ? Point3d{0.0, 1.0, 0.0} : Point3d{1.0, 0.0, 0.0};
    // u = normalize(cross(ref, dir))
    double ux = ref.y * dir.z - ref.z * dir.y;
    double uy = ref.z * dir.x - ref.x * dir.z;
    double uz = ref.x * dir.y - ref.y * dir.x;
    const double uLen = std::sqrt(ux * ux + uy * uy + uz * uz);
    ux /= uLen; uy /= uLen; uz /= uLen;
    // v = cross(dir, u)
    const double vx = dir.y * uz - dir.z * uy;
    const double vy = dir.z * ux - dir.x * uz;
    const double vz = dir.x * uy - dir.y * ux;

    const double hLen = std::clamp(headLength, 1e-4, totalLen * 0.85);
    const double sLen = std::max(0.0, totalLen - hLen);
    const double sR = std::max(1e-4, shaftRadius);
    const double hR = std::max(sR, headRadius);

    const Point3d neck{start.x + dir.x * sLen, start.y + dir.y * sLen, start.z + dir.z * sLen};

    auto addVert = [&](Point3d p) -> std::uint32_t {
        const std::uint32_t idx = static_cast<std::uint32_t>(out.positions.size());
        out.positions.push_back(p);
        if (vertexColor != nullptr) {
            out.vertexColors.push_back((*vertexColor)[0]);
            out.vertexColors.push_back((*vertexColor)[1]);
            out.vertexColors.push_back((*vertexColor)[2]);
            out.vertexColors.push_back((*vertexColor)[3]);
        }
        return idx;
    };
    auto addTri = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c) {
        out.indices.push_back(a);
        out.indices.push_back(b);
        out.indices.push_back(c);
    };

    const std::uint32_t baseCenter = addVert(start);
    const std::uint32_t neckCenter = addVert(neck);
    const std::uint32_t tipIdx = addVert(end);

    std::vector<std::uint32_t> shaftBot(segs), shaftTop(segs), headRing(segs);
    constexpr double kTwoPi = 6.28318530717958647692;
    for (std::uint32_t i = 0; i < segs; ++i) {
        const double a = kTwoPi * static_cast<double>(i) / static_cast<double>(segs);
        const double ca = std::cos(a);
        const double sa = std::sin(a);
        const double rx = ux * ca + vx * sa;
        const double ry = uy * ca + vy * sa;
        const double rz = uz * ca + vz * sa;
        shaftBot[i] = addVert({start.x + rx * sR, start.y + ry * sR, start.z + rz * sR});
        shaftTop[i] = addVert({neck.x + rx * sR, neck.y + ry * sR, neck.z + rz * sR});
        headRing[i] = addVert({neck.x + rx * hR, neck.y + ry * hR, neck.z + rz * hR});
    }

    for (std::uint32_t i = 0; i < segs; ++i) {
        const std::uint32_t j = (i + 1U) % segs;
        // Bottom cap
        addTri(baseCenter, shaftBot[j], shaftBot[i]);
        // Shaft side
        addTri(shaftBot[i], shaftBot[j], shaftTop[j]);
        addTri(shaftBot[i], shaftTop[j], shaftTop[i]);
        // Arrowhead base cap
        addTri(neckCenter, headRing[j], headRing[i]);
        // Arrowhead cone
        addTri(headRing[i], headRing[j], tipIdx);
    }
}


inline std::array<float, 4> sampleRamp4(const std::array<std::array<float, 3>, 5>& stops, float t, float alpha) noexcept {
    const float u = std::clamp(t, 0.0f, 1.0f) * 4.0f;
    const std::size_t idx = std::min<std::size_t>(3U, static_cast<std::size_t>(u));
    const float f = u - static_cast<float>(idx);
    const auto& a = stops[idx];
    const auto& b = stops[idx + 1U];
    return {
        a[0] + (b[0] - a[0]) * f,
        a[1] + (b[1] - a[1]) * f,
        a[2] + (b[2] - a[2]) * f,
        alpha,
    };
}

inline std::array<float, 4> sampleVectorColormap(VectorColormap cmap, float t, const stucanvas::art::VectorArtNode& style) noexcept {
    const float u = std::clamp(t, 0.0f, 1.0f);
    const float alpha = style.primaryColor[3];
    switch (cmap) {
        case VectorColormap::Viridis: {
            constexpr std::array<std::array<float, 3>, 5> kStops{{
                {0.267f, 0.005f, 0.329f},
                {0.230f, 0.322f, 0.546f},
                {0.128f, 0.567f, 0.551f},
                {0.369f, 0.789f, 0.383f},
                {0.993f, 0.906f, 0.144f},
            }};
            return sampleRamp4(kStops, u, alpha);
        }
        case VectorColormap::Plasma: {
            constexpr std::array<std::array<float, 3>, 5> kStops{{
                {0.050f, 0.030f, 0.528f},
                {0.494f, 0.012f, 0.658f},
                {0.798f, 0.280f, 0.470f},
                {0.973f, 0.586f, 0.252f},
                {0.940f, 0.975f, 0.131f},
            }};
            return sampleRamp4(kStops, u, alpha);
        }
        case VectorColormap::Turbo: {
            constexpr std::array<std::array<float, 3>, 5> kStops{{
                {0.190f, 0.072f, 0.232f},
                {0.158f, 0.608f, 0.892f},
                {0.322f, 0.918f, 0.428f},
                {0.985f, 0.692f, 0.165f},
                {0.780f, 0.145f, 0.065f},
            }};
            return sampleRamp4(kStops, u, alpha);
        }
        case VectorColormap::Coolwarm: {
            constexpr std::array<std::array<float, 3>, 5> kStops{{
                {0.230f, 0.299f, 0.754f},
                {0.483f, 0.622f, 0.974f},
                {0.865f, 0.865f, 0.865f},
                {0.949f, 0.592f, 0.467f},
                {0.706f, 0.016f, 0.150f},
            }};
            return sampleRamp4(kStops, u, alpha);
        }
        case VectorColormap::Custom:
        default: {
            return (u < 0.5f)
                ? lerpRgba(style.primaryColor, style.secondaryColor, u * 2.0f)
                : lerpRgba(style.secondaryColor, style.accentColor, (u - 0.5f) * 2.0f);
        }
    }
}

inline std::uint32_t pushColoredVertex(VectorMesh& out, Point3d p, const std::array<float, 4>& rgba) {
    const std::uint32_t idx = static_cast<std::uint32_t>(out.positions.size());
    out.positions.push_back(p);
    out.vertexColors.push_back(rgba[0]);
    out.vertexColors.push_back(rgba[1]);
    out.vertexColors.push_back(rgba[2]);
    out.vertexColors.push_back(rgba[3]);
    return idx;
}

inline void pushTri(VectorMesh& out, std::uint32_t a, std::uint32_t b, std::uint32_t c) {
    out.indices.push_back(a);
    out.indices.push_back(b);
    out.indices.push_back(c);
}

inline void appendBoxToMesh(VectorMesh& out, Point3d mn, Point3d mx, const std::array<float, 4>& rgba) {
    const std::array<Point3d, 8> c{{
        {mn.x, mn.y, mn.z}, {mx.x, mn.y, mn.z}, {mx.x, mx.y, mn.z}, {mn.x, mx.y, mn.z},
        {mn.x, mn.y, mx.z}, {mx.x, mn.y, mx.z}, {mx.x, mx.y, mx.z}, {mn.x, mx.y, mx.z},
    }};
    const std::array<std::array<std::size_t, 4>, 6> faces{{
        {0, 3, 2, 1}, // -Z
        {4, 5, 6, 7}, // +Z
        {0, 4, 7, 3}, // -X
        {1, 2, 6, 5}, // +X
        {0, 1, 5, 4}, // -Y
        {3, 7, 6, 2}, // +Y
    }};
    for (const auto& f : faces) {
        const std::uint32_t v0 = pushColoredVertex(out, c[f[0]], rgba);
        const std::uint32_t v1 = pushColoredVertex(out, c[f[1]], rgba);
        const std::uint32_t v2 = pushColoredVertex(out, c[f[2]], rgba);
        const std::uint32_t v3 = pushColoredVertex(out, c[f[3]], rgba);
        pushTri(out, v0, v1, v2);
        pushTri(out, v0, v2, v3);
    }
}

inline void appendSphereToMesh(VectorMesh& out, Point3d center, double radius, std::uint32_t segs, const std::array<float, 4>& rgba) {
    const std::uint32_t slices = std::max(6U, segs);
    const std::uint32_t stacks = std::max(4U, slices / 2U);
    constexpr double kPi = 3.14159265358979323846;
    const std::uint32_t base = static_cast<std::uint32_t>(out.positions.size());

    for (std::uint32_t st = 0; st <= stacks; ++st) {
        const double phi = kPi * static_cast<double>(st) / static_cast<double>(stacks);
        const double sp = std::sin(phi);
        const double cp = std::cos(phi);
        for (std::uint32_t sl = 0; sl <= slices; ++sl) {
            const double theta = 2.0 * kPi * static_cast<double>(sl) / static_cast<double>(slices);
            const Point3d p{
                center.x + radius * sp * std::cos(theta),
                center.y + radius * cp,
                center.z + radius * sp * std::sin(theta),
            };
            pushColoredVertex(out, p, rgba);
        }
    }
    const std::uint32_t ring = slices + 1U;
    for (std::uint32_t st = 0; st < stacks; ++st) {
        for (std::uint32_t sl = 0; sl < slices; ++sl) {
            const std::uint32_t a = base + st * ring + sl;
            const std::uint32_t b = a + 1U;
            const std::uint32_t c = a + ring;
            const std::uint32_t d = c + 1U;
            pushTri(out, a, b, d);
            pushTri(out, a, d, c);
        }
    }
}


} // namespace stucanvas::modeling::vector_detail
