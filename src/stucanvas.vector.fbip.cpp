module;

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include <span>
#include <utility>
#include <vector>

module stucanvas.modeling;

namespace stucanvas::modeling {

Vector Vector::write(this Vector self, double progress, const SvgXWriteAnimationConfig& config) {
    self.applyWriteImpl(progress, config);
    return self;
}

Vector Vector::morphTo(this Vector self, const Vector& target, double progress) {
    self.applyMorphImpl(target, progress);
    return self;
}

Vector Vector::withVectorArt(this Vector self, std::uint32_t id) {
    self.art_.vectorArtId = id;
    return self;
}

Vector Vector::withCustomShader(this Vector self, std::uint32_t id) {
    self.art_.customShaderArtId = id;
    return self;
}

// ============================================================================
// Vector 3D Factories, Bidirectional Art Binding, Spatial & Animation FBIP APIs
// ============================================================================

namespace {

std::atomic<std::uint32_t> gNextVectorGeometryId{1U};

stucanvas::svgx::SvgXColor rgbaFloatToSvgX(const std::array<float, 4>& c) noexcept {
    const auto toByte = [](float v) noexcept -> std::uint8_t {
        const float clamped = std::clamp(v, 0.0f, 1.0f);
        return static_cast<std::uint8_t>(std::lround(clamped * 255.0f));
    };
    return {toByte(c[0]), toByte(c[1]), toByte(c[2]), toByte(c[3])};
}

std::array<float, 4> lerpRgba(const std::array<float, 4>& a, const std::array<float, 4>& b, float t) noexcept {
    const float u = std::clamp(t, 0.0f, 1.0f);
    return {
        a[0] + (b[0] - a[0]) * u,
        a[1] + (b[1] - a[1]) * u,
        a[2] + (b[2] - a[2]) * u,
        a[3] + (b[3] - a[3]) * u,
    };
}

Mat4d makeEulerMatrixDeg(Point3d eulerDeg) noexcept {
    constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
    const double rx = eulerDeg.x * kDeg2Rad;
    const double ry = eulerDeg.y * kDeg2Rad;
    const double rz = eulerDeg.z * kDeg2Rad;
    const double cx = std::cos(rx), sx = std::sin(rx);
    const double cy = std::cos(ry), sy = std::sin(ry);
    const double cz = std::cos(rz), sz = std::sin(rz);
    Mat4d r = Mat4d::identity();
    // Row-major R = Rz * Ry * Rx
    r.m[0] = cy * cz;
    r.m[1] = sx * sy * cz - cx * sz;
    r.m[2] = cx * sy * cz + sx * sz;
    r.m[4] = cy * sz;
    r.m[5] = sx * sy * sz + cx * cz;
    r.m[6] = cx * sy * sz - sx * cz;
    r.m[8] = -sy;
    r.m[9] = sx * cy;
    r.m[10] = cx * cy;
    return r;
}

Mat4d makeAxisAngleMatrixDeg(Point3d pivot, Point3d axis, double angleDeg) noexcept {
    const double len = std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
    if (len < 1e-12) {
        return Mat4d::identity();
    }
    const double ux = axis.x / len;
    const double uy = axis.y / len;
    const double uz = axis.z / len;
    const double rad = angleDeg * (3.14159265358979323846 / 180.0);
    const double c = std::cos(rad);
    const double s = std::sin(rad);
    const double ic = 1.0 - c;
    Mat4d r = Mat4d::identity();
    // Row-major Rodrigues rotation
    r.m[0] = c + ux * ux * ic;
    r.m[1] = ux * uy * ic - uz * s;
    r.m[2] = ux * uz * ic + uy * s;
    r.m[4] = uy * ux * ic + uz * s;
    r.m[5] = c + uy * uy * ic;
    r.m[6] = uy * uz * ic - ux * s;
    r.m[8] = uz * ux * ic - uy * s;
    r.m[9] = uz * uy * ic + ux * s;
    r.m[10] = c + uz * uz * ic;
    const Point3d rp = r.transformPoint(pivot);
    r.m[3] = pivot.x - rp.x;
    r.m[7] = pivot.y - rp.y;
    r.m[11] = pivot.z - rp.z;
    return r;
}

void appendArrowToMesh(VectorMesh& out,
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

} // namespace

Vector Vector::fromMesh(const Mesh3d& mesh, const stucanvas::art::VectorArtNode& style) {
    VectorAsset asset{};
    const auto pos = mesh.positions();
    const auto& idx = mesh.indices();
    const std::size_t vCount = pos.size() / 3U;
    if (vCount > 0U && idx.size() >= 3U) {
        VectorMesh vm{};
        vm.positions.reserve(vCount);
        for (std::size_t i = 0; i < vCount; ++i) {
            vm.positions.push_back({pos[i * 3U + 0U], pos[i * 3U + 1U], pos[i * 3U + 2U]});
        }
        vm.indices = idx;
        vm.vertexColors = mesh.vertexColors();
        vm.style = style;
        asset.meshes.push_back(std::move(vm));
    }
    Vector out(std::move(asset));
    out.art_ = mesh.art();
    return out;
}

Vector Vector::fromBrep(const Brep3d& brep, const stucanvas::art::VectorArtNode& style) {
    Vector out = Vector::fromMesh(brep.tessellate(), style);
    out.art_ = brep.art();
    return out;
}

Vector Vector::fromVolume(const Volume3d& volume, double isovalue, const stucanvas::art::VectorArtNode& style) {
    Vector out = Vector::fromMesh(volume.toMesh(isovalue), style);
    out.art_ = volume.art();
    return out;
}

Vector Vector::fromPointCloud(const PointCloud3d& cloud, const stucanvas::art::VectorArtNode& style) {
    const stucanvas::art::VectorArtNode resolvedStyle =
        (style == stucanvas::art::VectorArtNode{} && cloud.art().inlineVectorArt.has_value())
            ? *cloud.art().inlineVectorArt
            : style;
    VectorAsset asset{};
    if (!cloud.points().empty()) {
        VectorPointCloud vpc{};
        vpc.points = cloud.points();
        vpc.style = resolvedStyle;
        asset.pointClouds.push_back(std::move(vpc));
    }
    Vector out(std::move(asset));
    out.art_ = cloud.art();
    if (style != stucanvas::art::VectorArtNode{}) {
        out.art_.inlineVectorArt = style;
    }
    return out;
}

Vector Vector::fromPointCloud(const PointCloud2d& cloud, double zMeters, const stucanvas::art::VectorArtNode& style) {
    const stucanvas::art::VectorArtNode resolvedStyle =
        (style == stucanvas::art::VectorArtNode{} && cloud.art().inlineVectorArt.has_value())
            ? *cloud.art().inlineVectorArt
            : style;
    VectorAsset asset{};
    if (!cloud.points().empty()) {
        VectorPointCloud vpc{};
        vpc.points.reserve(cloud.points().size());
        for (const auto& p : cloud.points()) {
            vpc.points.push_back({p.x, p.y, zMeters});
        }
        vpc.style = resolvedStyle;
        asset.pointClouds.push_back(std::move(vpc));
    }
    Vector out(std::move(asset));
    out.art_ = cloud.art();
    if (style != stucanvas::art::VectorArtNode{}) {
        out.art_.inlineVectorArt = style;
    }
    return out;
}

Vector Vector::fromPolyline(const Polyline3d& poly, const stucanvas::art::VectorArtNode& style) {
    const auto& pts = poly.points();
    if (pts.size() < 2U) {
        return Vector{};
    }
    VectorPath3dDesc desc{};
    desc.segments.reserve(pts.size());
    desc.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = pts[0]});
    for (std::size_t i = 1; i < pts.size(); ++i) {
        desc.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = pts[i]});
    }
    desc.style = VectorPathStyle{
        .stroke = rgbaFloatToSvgX(style.primaryColor),
        .strokeWidth = static_cast<double>(std::max(0.5f, style.strokeWidthPx)),
    };
    Vector out = Vector::fromVectorPath(desc);
    out.art_ = poly.art();
    out.art_.inlineVectorArt = style;
    return out;
}

Vector Vector::arrow(const VectorArrowDesc& desc) {
    VectorAsset asset{};
    VectorMesh vm{};
    vm.style = desc.style;
    appendArrowToMesh(vm, desc.startMeters, desc.endMeters,
                      desc.shaftRadiusMeters, desc.headRadiusMeters,
                      desc.headLengthMeters, desc.radialSegments, nullptr);
    if (!vm.indices.empty()) {
        asset.meshes.push_back(std::move(vm));
    }
    return Vector(std::move(asset));
}

Vector Vector::vectorField(const VectorField3dDesc& desc) {
    if (!desc.field) {
        return Vector{};
    }
    const std::uint32_t nx = std::max(1U, desc.nx);
    const std::uint32_t ny = std::max(1U, desc.ny);
    const std::uint32_t nz = std::max(1U, desc.nz);

    struct Sample {
        Point3d p;
        Point3d v;
        double mag;
    };
    std::vector<Sample> samples;
    samples.reserve(static_cast<std::size_t>(nx) * ny * nz);
    double maxMag = 1e-9;

    for (std::uint32_t ix = 0; ix < nx; ++ix) {
        const double fx = (nx > 1U) ? static_cast<double>(ix) / static_cast<double>(nx - 1U) : 0.5;
        const double x = desc.minMeters.x + (desc.maxMeters.x - desc.minMeters.x) * fx;
        for (std::uint32_t iy = 0; iy < ny; ++iy) {
            const double fy = (ny > 1U) ? static_cast<double>(iy) / static_cast<double>(ny - 1U) : 0.5;
            const double y = desc.minMeters.y + (desc.maxMeters.y - desc.minMeters.y) * fy;
            for (std::uint32_t iz = 0; iz < nz; ++iz) {
                const double fz = (nz > 1U) ? static_cast<double>(iz) / static_cast<double>(nz - 1U) : 0.5;
                const double z = desc.minMeters.z + (desc.maxMeters.z - desc.minMeters.z) * fz;
                const Point3d p{x, y, z};
                const Point3d v = desc.field(p);
                const double m = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
                if (std::isfinite(m) && m > 1e-6) {
                    maxMag = std::max(maxMag, m);
                    samples.push_back({p, v, m});
                }
            }
        }
    }

    VectorAsset asset{};
    VectorMesh vm{};
    vm.style = desc.style;
    if (desc.colorByMagnitude) {
        vm.style.colorMode = stucanvas::art::VectorColorMode::VertexColor;
        vm.style.primaryColor = {1.0f, 1.0f, 1.0f, 1.0f};
    }

    for (const auto& s : samples) {
        const double rawLen = s.mag * desc.arrowScale;
        const double len = std::min(std::max(1e-4, desc.maxArrowLengthMeters), rawLen);
        const double invM = 1.0 / s.mag;
        const Point3d endPt{
            s.p.x + s.v.x * invM * len,
            s.p.y + s.v.y * invM * len,
            s.p.z + s.v.z * invM * len,
        };
        const float normM = static_cast<float>(std::clamp(s.mag / maxMag, 0.0, 1.0));
        const std::array<float, 4> col = (normM < 0.5f)
            ? lerpRgba(desc.style.primaryColor, desc.style.secondaryColor, normM * 2.0f)
            : lerpRgba(desc.style.secondaryColor, desc.style.accentColor, (normM - 0.5f) * 2.0f);
        appendArrowToMesh(vm, s.p, endPt,
                          desc.shaftRadiusMeters, desc.headRadiusMeters,
                          len * std::clamp(desc.headLengthRatio, 0.1, 0.7),
                          desc.radialSegments,
                          desc.colorByMagnitude ? &col : nullptr);
    }
    if (!vm.indices.empty()) {
        asset.meshes.push_back(std::move(vm));
    }
    return Vector(std::move(asset));
}

Vector Vector::streamlines(const VectorStreamlineDesc& desc) {
    if (!desc.field || desc.seedsMeters.empty() || desc.steps == 0U) {
        return Vector{};
    }
    const double h = std::max(1e-4, desc.stepSizeMeters);
    auto rk4Step = [&](Point3d p, double dt) -> Point3d {
        const auto normDir = [&](Point3d q) -> Point3d {
            const Point3d v = desc.field(q);
            const double m = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
            if (!std::isfinite(m) || m < 1e-8) return {0.0, 0.0, 0.0};
            return {v.x / m, v.y / m, v.z / m};
        };
        const Point3d k1 = normDir(p);
        const Point3d k2 = normDir({p.x + 0.5 * dt * k1.x, p.y + 0.5 * dt * k1.y, p.z + 0.5 * dt * k1.z});
        const Point3d k3 = normDir({p.x + 0.5 * dt * k2.x, p.y + 0.5 * dt * k2.y, p.z + 0.5 * dt * k2.z});
        const Point3d k4 = normDir({p.x + dt * k3.x, p.y + dt * k3.y, p.z + dt * k3.z});
        return {
            p.x + (dt / 6.0) * (k1.x + 2.0 * k2.x + 2.0 * k3.x + k4.x),
            p.y + (dt / 6.0) * (k1.y + 2.0 * k2.y + 2.0 * k3.y + k4.y),
            p.z + (dt / 6.0) * (k1.z + 2.0 * k2.z + 2.0 * k3.z + k4.z),
        };
    };

    VectorPath3dDesc pathDesc{};
    pathDesc.style = VectorPathStyle{
        .stroke = rgbaFloatToSvgX(desc.style.primaryColor),
        .strokeWidth = static_cast<double>(std::max(0.5f, desc.style.strokeWidthPx)),
    };

    for (const Point3d& seed : desc.seedsMeters) {
        std::vector<Point3d> pts;
        if (desc.bidirectional) {
            std::vector<Point3d> backPts;
            Point3d p = seed;
            for (std::uint32_t s = 0; s < desc.steps; ++s) {
                const Point3d nxt = rk4Step(p, -h);
                if (distance(p, nxt) < 1e-6) break;
                backPts.push_back(nxt);
                p = nxt;
            }
            for (auto it = backPts.rbegin(); it != backPts.rend(); ++it) {
                pts.push_back(*it);
            }
        }
        pts.push_back(seed);
        Point3d p = seed;
        for (std::uint32_t s = 0; s < desc.steps; ++s) {
            const Point3d nxt = rk4Step(p, h);
            if (distance(p, nxt) < 1e-6) break;
            pts.push_back(nxt);
            p = nxt;
        }
        if (pts.size() >= 2U) {
            pathDesc.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = pts[0]});
            for (std::size_t i = 1; i < pts.size(); ++i) {
                pathDesc.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = pts[i]});
            }
        }
    }
    if (pathDesc.segments.empty()) {
        return Vector{};
    }
    Vector out = Vector::fromVectorPath(pathDesc);
    out.art_.inlineVectorArt = desc.style;
    return out;
}

Vector Vector::axes(const VectorAxesDesc& desc) {
    const double len = std::max(0.05, desc.lengthMeters);
    const Vector xAxis = Vector::arrow(VectorArrowDesc{
        .startMeters = desc.originMeters,
        .endMeters = {desc.originMeters.x + len, desc.originMeters.y, desc.originMeters.z},
        .shaftRadiusMeters = desc.shaftRadiusMeters,
        .headRadiusMeters = desc.headRadiusMeters,
        .headLengthMeters = desc.headLengthMeters,
        .radialSegments = desc.radialSegments,
        .style = {.primaryColor = {0.95f, 0.28f, 0.28f, 1.0f}, .shadingMode = stucanvas::art::VectorShadingMode::MatCap},
    });
    const Vector yAxis = Vector::arrow(VectorArrowDesc{
        .startMeters = desc.originMeters,
        .endMeters = {desc.originMeters.x, desc.originMeters.y + len, desc.originMeters.z},
        .shaftRadiusMeters = desc.shaftRadiusMeters,
        .headRadiusMeters = desc.headRadiusMeters,
        .headLengthMeters = desc.headLengthMeters,
        .radialSegments = desc.radialSegments,
        .style = {.primaryColor = {0.22f, 0.88f, 0.45f, 1.0f}, .shadingMode = stucanvas::art::VectorShadingMode::MatCap},
    });
    const Vector zAxis = Vector::arrow(VectorArrowDesc{
        .startMeters = desc.originMeters,
        .endMeters = {desc.originMeters.x, desc.originMeters.y, desc.originMeters.z + len},
        .shaftRadiusMeters = desc.shaftRadiusMeters,
        .headRadiusMeters = desc.headRadiusMeters,
        .headLengthMeters = desc.headLengthMeters,
        .radialSegments = desc.radialSegments,
        .style = {.primaryColor = {0.28f, 0.62f, 0.98f, 1.0f}, .shadingMode = stucanvas::art::VectorShadingMode::MatCap},
    });
    const std::array<Vector, 3> items{xAxis, yAxis, zAxis};
    return Vector::merge(items);
}

Vector Vector::grid3d(const VectorGrid3dDesc& desc) {
    const std::uint32_t dx = std::max(1U, desc.divisionsX);
    const std::uint32_t dz = std::max(1U, desc.divisionsZ);
    const double hx = std::max(0.01, desc.sizeXMeters) * 0.5;
    const double hz = std::max(0.01, desc.sizeZMeters) * 0.5;
    const double y = desc.centerMeters.y;

    VectorPath3dDesc minorDesc{};
    minorDesc.style = VectorPathStyle{.stroke = desc.color, .strokeWidth = desc.strokeWidthPx};
    VectorPath3dDesc majorDesc{};
    majorDesc.style = VectorPathStyle{.stroke = desc.majorColor, .strokeWidth = desc.strokeWidthPx * 1.45};

    auto pushLine = [&](VectorPath3dDesc& dst, Point3d a, Point3d b) {
        dst.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = a});
        dst.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = b});
    };

    for (std::uint32_t i = 0; i <= dx; ++i) {
        const double x = desc.centerMeters.x - hx + (2.0 * hx * static_cast<double>(i) / static_cast<double>(dx));
        const bool isMajor = (desc.majorEvery > 0U && (i % desc.majorEvery == 0U));
        pushLine(isMajor ? majorDesc : minorDesc,
                 {x, y, desc.centerMeters.z - hz},
                 {x, y, desc.centerMeters.z + hz});
    }
    for (std::uint32_t j = 0; j <= dz; ++j) {
        const double z = desc.centerMeters.z - hz + (2.0 * hz * static_cast<double>(j) / static_cast<double>(dz));
        const bool isMajor = (desc.majorEvery > 0U && (j % desc.majorEvery == 0U));
        pushLine(isMajor ? majorDesc : minorDesc,
                 {desc.centerMeters.x - hx, y, z},
                 {desc.centerMeters.x + hx, y, z});
    }

    std::vector<Vector> parts;
    if (!minorDesc.segments.empty()) parts.push_back(Vector::fromVectorPath(minorDesc));
    if (!majorDesc.segments.empty()) parts.push_back(Vector::fromVectorPath(majorDesc));
    return Vector::merge(parts);
}

Vector Vector::parametricCurve(const ScalarParametric3DCurveFunc& fn,
                               double tMin,
                               double tMax,
                               std::uint32_t samples,
                               const stucanvas::art::VectorArtNode& style) {
    if (!fn || samples < 2U) {
        return Vector{};
    }
    std::vector<Point3d> pts;
    pts.reserve(samples);
    for (std::uint32_t i = 0; i < samples; ++i) {
        const double u = static_cast<double>(i) / static_cast<double>(samples - 1U);
        const double t = tMin + (tMax - tMin) * u;
        const auto q = fn(t);
        pts.push_back({q[0], q[1], q[2]});
    }
    return Vector::fromPolyline(Polyline3d::fromPoints(std::move(pts)), style);
}

Vector Vector::merge(std::span<const Vector> items) {
    VectorAsset out{};
    for (const auto& item : items) {
        const auto& a = item.asset();
        out.draws.insert(out.draws.end(), a.draws.begin(), a.draws.end());
        out.pointClouds.insert(out.pointClouds.end(), a.pointClouds.begin(), a.pointClouds.end());
        out.meshes.insert(out.meshes.end(), a.meshes.begin(), a.meshes.end());
    }
    return Vector(std::move(out));
}

void Vector::applyTransformImpl(const Mat4d& m) {
    auto& a = mutableAsset();
    auto xformDir = [&](Point3d d) -> Point3d {
        const Point3d p1 = m.transformPoint(d);
        const Point3d p0 = m.transformPoint({0.0, 0.0, 0.0});
        return {p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
    };
    for (auto& mesh : a.meshes) {
        for (auto& p : mesh.positions) {
            p = m.transformPoint(p);
        }
    }
    for (auto& cloud : a.pointClouds) {
        for (auto& p : cloud.points) {
            p = m.transformPoint(p);
        }
    }
    for (auto& draw : a.draws) {
        draw.planeOrigin = m.transformPoint(draw.planeOrigin);
        draw.planeU = xformDir(draw.planeU);
        draw.planeV = xformDir(draw.planeV);
        for (auto& seg : draw.segments) {
            if (seg.verb == VectorPathVerb::Close) continue;
            seg.p0 = m.transformPoint(seg.p0);
            if (seg.verb == VectorPathVerb::QuadTo || seg.verb == VectorPathVerb::ConicTo || seg.verb == VectorPathVerb::CubicTo) {
                seg.p1 = m.transformPoint(seg.p1);
            }
            if (seg.verb == VectorPathVerb::CubicTo) {
                seg.p2 = m.transformPoint(seg.p2);
            }
        }
    }
}

Vector Vector::translate(this Vector self, Point3d delta) {
    Mat4d t = Mat4d::identity();
    t.m[3] = delta.x;
    t.m[7] = delta.y;
    t.m[11] = delta.z;
    self.applyTransformImpl(t);
    return self;
}

Vector Vector::scale(this Vector self, double uniform) {
    return std::move(self).scale(Point3d{uniform, uniform, uniform});
}

Vector Vector::scale(this Vector self, Point3d factors) {
    Mat4d s = Mat4d::identity();
    s.m[0] = factors.x;
    s.m[5] = factors.y;
    s.m[10] = factors.z;
    self.applyTransformImpl(s);
    return self;
}

Vector Vector::rotate(this Vector self, Point3d eulerDeg) {
    self.applyTransformImpl(makeEulerMatrixDeg(eulerDeg));
    return self;
}

Vector Vector::rotateAround(this Vector self, Point3d pivot, Point3d axis, double angleDeg) {
    self.applyTransformImpl(makeAxisAngleMatrixDeg(pivot, axis, angleDeg));
    return self;
}

Vector Vector::transform(this Vector self, const Mat4d& m) {
    self.applyTransformImpl(m);
    return self;
}

Vector Vector::placeAt(this Vector self, Point3d target) {
    const Point3d c = self.center();
    return std::move(self).translate({target.x - c.x, target.y - c.y, target.z - c.z});
}

Vector Vector::mergeWith(this Vector self, const Vector& other) {
    auto& a = self.mutableAsset();
    const auto& b = other.asset();
    a.draws.insert(a.draws.end(), b.draws.begin(), b.draws.end());
    a.pointClouds.insert(a.pointClouds.end(), b.pointClouds.begin(), b.pointClouds.end());
    a.meshes.insert(a.meshes.end(), b.meshes.begin(), b.meshes.end());
    return self;
}

Bounds3d Vector::bounds() const noexcept {
    const auto& a = readAsset();
    bool any = false;
    Point3d mn{1e30, 1e30, 1e30};
    Point3d mx{-1e30, -1e30, -1e30};
    auto accum = [&](Point3d p) {
        any = true;
        mn.x = std::min(mn.x, p.x); mn.y = std::min(mn.y, p.y); mn.z = std::min(mn.z, p.z);
        mx.x = std::max(mx.x, p.x); mx.y = std::max(mx.y, p.y); mx.z = std::max(mx.z, p.z);
    };
    for (const auto& mesh : a.meshes) for (const auto& p : mesh.positions) accum(p);
    for (const auto& cloud : a.pointClouds) for (const auto& p : cloud.points) accum(p);
    for (const auto& draw : a.draws) {
        for (const auto& seg : draw.segments) {
            if (seg.verb == VectorPathVerb::Close) continue;
            accum(seg.p0);
            if (seg.verb == VectorPathVerb::QuadTo || seg.verb == VectorPathVerb::ConicTo || seg.verb == VectorPathVerb::CubicTo) accum(seg.p1);
            if (seg.verb == VectorPathVerb::CubicTo) accum(seg.p2);
        }
    }
    if (!any) {
        return Bounds3d{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    }
    return Bounds3d{mn, mx};
}

stucanvas::art::VectorArtNode& Vector::ensureInlineArt() {
    if (!art_.inlineVectorArt.has_value()) {
        const auto& a = readAsset();
        if (!a.meshes.empty()) {
            art_.inlineVectorArt = a.meshes.front().style;
        } else if (!a.pointClouds.empty()) {
            art_.inlineVectorArt = a.pointClouds.front().style;
        } else {
            art_.inlineVectorArt = stucanvas::art::VectorArtNode{};
        }
    }
    return *art_.inlineVectorArt;
}

Vector Vector::withGeometryId(this Vector self, std::uint32_t id) {
    self.art_.geometryId = id;
    return self;
}

Vector Vector::bindVectorArt(this Vector self, stucanvas::art::ArtStore& store, std::uint32_t artId) {
    if (self.art_.geometryId == 0U) {
        self.art_.geometryId = gNextVectorGeometryId.fetch_add(1U, std::memory_order_relaxed);
    }
    self.art_.vectorArtId = artId;
    self.art_.inlineVectorArt.reset();
    store.bindMaterialToGeometry(self.art_.geometryId, artId);
    return self;
}

Vector Vector::withVectorArt(this Vector self, const stucanvas::art::VectorArtNode& style) {
    self.art_.inlineVectorArt = style;
    return self;
}

Vector Vector::withPrimaryColor(this Vector self, std::array<float, 4> rgba) {
    self.ensureInlineArt().primaryColor = rgba;
    return self;
}

Vector Vector::withSecondaryColor(this Vector self, std::array<float, 4> rgba) {
    self.ensureInlineArt().secondaryColor = rgba;
    return self;
}

Vector Vector::withAccentColor(this Vector self, std::array<float, 4> rgba) {
    self.ensureInlineArt().accentColor = rgba;
    return self;
}

Vector Vector::withShading(this Vector self, stucanvas::art::VectorShadingMode mode) {
    self.ensureInlineArt().shadingMode = mode;
    return self;
}

Vector Vector::withColorMode(this Vector self, stucanvas::art::VectorColorMode mode) {
    self.ensureInlineArt().colorMode = mode;
    return self;
}

Vector Vector::withStrokeWidth(this Vector self, float px) {
    self.ensureInlineArt().strokeWidthPx = std::max(0.0f, px);
    return self;
}

Vector Vector::withGlow(this Vector self, float intensity) {
    self.ensureInlineArt().glowIntensity = std::max(0.0f, intensity);
    return self;
}

Vector Vector::withOpacity(this Vector self, float alpha) {
    const float a = std::clamp(alpha, 0.0f, 1.0f);
    auto& st = self.ensureInlineArt();
    st.primaryColor[3] = a;
    st.secondaryColor[3] = a;
    return self;
}

Vector Vector::withWireframe(this Vector self, bool enabled, float gridScale) {
    auto& st = self.ensureInlineArt();
    st.wireframeOverlay = enabled;
    st.gridScale = std::max(0.1f, gridScale);
    return self;
}

Vector Vector::withContours(this Vector self, bool enabled, float spacingMeters, float widthPx) {
    auto& st = self.ensureInlineArt();
    st.contourLines = enabled;
    st.contourSpacingMeters = std::max(1e-4f, spacingMeters);
    st.contourLineWidthPx = std::max(0.25f, widthPx);
    return self;
}

Vector Vector::withDash(this Vector self, float periodPx, float duty, float phase) {
    auto& st = self.ensureInlineArt();
    st.linePattern = stucanvas::art::VectorLinePattern::Dashed;
    st.dashPeriodPx = std::max(1.0f, periodPx);
    st.dashDuty = std::clamp(duty, 0.05f, 0.95f);
    st.dashPhase = phase;
    return self;
}

Vector Vector::withPulse(this Vector self, float phase, float width, float intensity) {
    auto& st = self.ensureInlineArt();
    st.pulsePhase = phase;
    st.pulseWidth = std::max(0.01f, width);
    st.pulseIntensity = std::max(0.0f, intensity);
    return self;
}

Vector Vector::animateTransform(this Vector self, double progress, Point3d deltaPos, Point3d deltaEulerDeg, Point3d scaleFactor) {
    const double t = std::clamp(progress, 0.0, 1.0);
    const double smooth = t * t * (3.0 - 2.0 * t);
    const Point3d s{
        1.0 + (scaleFactor.x - 1.0) * smooth,
        1.0 + (scaleFactor.y - 1.0) * smooth,
        1.0 + (scaleFactor.z - 1.0) * smooth,
    };
    const Point3d e{deltaEulerDeg.x * smooth, deltaEulerDeg.y * smooth, deltaEulerDeg.z * smooth};
    const Point3d d{deltaPos.x * smooth, deltaPos.y * smooth, deltaPos.z * smooth};
    const Point3d c = self.center();
    return std::move(self)
        .translate({-c.x, -c.y, -c.z})
        .scale(s)
        .rotate(e)
        .translate({c.x + d.x, c.y + d.y, c.z + d.z});
}

Vector Vector::fadeIn(this Vector self, double progress) {
    const float a = static_cast<float>(std::clamp(progress, 0.0, 1.0));
    auto& st = self.ensureInlineArt();
    st.primaryColor[3] *= a;
    st.secondaryColor[3] *= a;
    return self;
}

Vector Vector::fadeOut(this Vector self, double progress) {
    return std::move(self).fadeIn(1.0 - std::clamp(progress, 0.0, 1.0));
}

Vector Vector::growFromCenter(this Vector self, double progress) {
    const double t = std::clamp(progress, 0.0, 1.0);
    const double eased = 1.0 - std::pow(1.0 - t, 3.0);
    const double s = std::max(1e-4, eased);
    const Point3d c = self.center();
    return std::move(self)
        .translate({-c.x, -c.y, -c.z})
        .scale(s)
        .translate(c)
        .fadeIn(std::min(1.0, t * 2.0));
}

Vector Vector::pulseGlow(this Vector self, double progress, float minGlow, float maxGlow) {
    const double t = std::clamp(progress, 0.0, 1.0);
    const float wave = static_cast<float>(0.5 - 0.5 * std::cos(t * 6.28318530717958647692));
    auto& st = self.ensureInlineArt();
    st.glowIntensity = minGlow + (maxGlow - minGlow) * wave;
    st.emissiveIntensity = std::max(st.emissiveIntensity, wave * 0.45f);
    return self;
}

Vector Vector::flowDash(this Vector self, double progress, float cycles) {
    auto& st = self.ensureInlineArt();
    st.linePattern = stucanvas::art::VectorLinePattern::Dashed;
    st.dashPhase = static_cast<float>(progress) * cycles;
    return self;
}

Vector Vector::travelPulse(this Vector self, double progress, float width, float intensity) {
    auto& st = self.ensureInlineArt();
    st.pulsePhase = static_cast<float>(std::clamp(progress, 0.0, 1.0));
    st.pulseWidth = std::max(0.01f, width);
    st.pulseIntensity = std::max(0.0f, intensity);
    return self;
}

Vector Vector::animateArtTo(this Vector self, const stucanvas::art::VectorArtNode& target, double progress) {
    const auto cur = self.ensureInlineArt();
    self.art_.inlineVectorArt = stucanvas::art::lerpVectorArt(cur, target, static_cast<float>(progress));
    return self;
}

void Vector::applyWarpWaveImpl(double progress, double amplitude, double frequency) {
    auto& a = mutableAsset();
    const double phase = progress * 6.28318530717958647692;
    auto warpPt = [&](Point3d& p) {
        p.y += amplitude * std::sin(p.x * frequency + phase) * std::cos(p.z * frequency * 0.7 + phase * 0.5);
    };
    for (auto& mesh : a.meshes) for (auto& p : mesh.positions) warpPt(p);
    for (auto& cloud : a.pointClouds) for (auto& p : cloud.points) warpPt(p);
    for (auto& draw : a.draws) {
        for (auto& seg : draw.segments) {
            if (seg.verb == VectorPathVerb::Close) continue;
            warpPt(seg.p0);
            if (seg.verb == VectorPathVerb::QuadTo || seg.verb == VectorPathVerb::ConicTo || seg.verb == VectorPathVerb::CubicTo) warpPt(seg.p1);
            if (seg.verb == VectorPathVerb::CubicTo) warpPt(seg.p2);
        }
    }
}

Vector Vector::warpWave(this Vector self, double progress, double amplitude, double frequency) {
    self.applyWarpWaveImpl(progress, amplitude, frequency);
    return self;
}

// Cross-type .toVector() convenience converters
Vector PointCloud3d::toVector(const stucanvas::art::VectorArtNode& style) const {
    return Vector::fromPointCloud(*this, style);
}

Vector Polyline3d::toVector(const stucanvas::art::VectorArtNode& style) const {
    return Vector::fromPolyline(*this, style);
}

Vector Mesh3d::toVector(const stucanvas::art::VectorArtNode& style) const {
    return Vector::fromMesh(*this, style);
}

Vector Brep3d::toVector(const stucanvas::art::VectorArtNode& style) const {
    return Vector::fromBrep(*this, style);
}

Vector Volume3d::toVector(double isovalue, const stucanvas::art::VectorArtNode& style) const {
    return Vector::fromVolume(*this, isovalue, style);
}

// ============================================================================
// Vector Render Backend: Bidirectional VectorArt & CustomShader Bindings
// ============================================================================

namespace {

std::uint32_t ensureVectorBoundGeometryId(ArtBinding& binding) noexcept {
    if (binding.geometryId == 0U) {
        binding.geometryId = gNextVectorGeometryId.fetch_add(1U, std::memory_order_relaxed);
    }
    return binding.geometryId;
}

} // namespace

PointCloud2d PointCloud2d::bindVectorArt(this PointCloud2d self, stucanvas::art::ArtStore& store, std::uint32_t vectorArtId) {
    const std::uint32_t gid = ensureVectorBoundGeometryId(self.art_);
    self.art_.vectorArtId = vectorArtId;
    self.art_.inlineVectorArt.reset();
    store.bindMaterialToGeometry(gid, vectorArtId);
    return self;
}

PointCloud2d PointCloud2d::withVectorArt(this PointCloud2d self, std::uint32_t vectorArtId) {
    self.art_.vectorArtId = vectorArtId;
    return self;
}

PointCloud2d PointCloud2d::withVectorArt(this PointCloud2d self, const stucanvas::art::VectorArtNode& style) {
    self.art_.inlineVectorArt = style;
    return self;
}

PointCloud2d PointCloud2d::withPointColor(this PointCloud2d self, std::array<float, 4> rgba) {
    if (!self.art_.inlineVectorArt.has_value()) self.art_.inlineVectorArt = stucanvas::art::VectorArtNode{};
    self.art_.inlineVectorArt->primaryColor = rgba;
    return self;
}

PointCloud2d PointCloud2d::withPointSize(this PointCloud2d self, float px) {
    if (!self.art_.inlineVectorArt.has_value()) self.art_.inlineVectorArt = stucanvas::art::VectorArtNode{};
    self.art_.inlineVectorArt->strokeWidthPx = std::max(0.5f, px);
    return self;
}

PointCloud2d PointCloud2d::withPointShape(this PointCloud2d self, stucanvas::art::VectorPointShape shape) {
    if (!self.art_.inlineVectorArt.has_value()) self.art_.inlineVectorArt = stucanvas::art::VectorArtNode{};
    self.art_.inlineVectorArt->pointShape = shape;
    return self;
}

PointCloud2d PointCloud2d::withGlow(this PointCloud2d self, float intensity) {
    if (!self.art_.inlineVectorArt.has_value()) self.art_.inlineVectorArt = stucanvas::art::VectorArtNode{};
    self.art_.inlineVectorArt->glowIntensity = std::max(0.0f, intensity);
    return self;
}

Vector PointCloud2d::toVector(double zMeters, const stucanvas::art::VectorArtNode& style) const {
    return Vector::fromPointCloud(*this, zMeters, style);
}

LineSegments2d LineSegments2d::withVectorArt(this LineSegments2d self, std::uint32_t vectorArtId) {
    self.art_.vectorArtId = vectorArtId;
    return self;
}

Mesh2d Mesh2d::withVectorArt(this Mesh2d self, std::uint32_t vectorArtId) {
    self.art_.vectorArtId = vectorArtId;
    return self;
}

PointCloud3d PointCloud3d::bindVectorArt(this PointCloud3d self, stucanvas::art::ArtStore& store, std::uint32_t vectorArtId) {
    const std::uint32_t gid = ensureVectorBoundGeometryId(self.art_);
    self.art_.vectorArtId = vectorArtId;
    self.art_.inlineVectorArt.reset();
    store.bindMaterialToGeometry(gid, vectorArtId);
    return self;
}

PointCloud3d PointCloud3d::withVectorArt(this PointCloud3d self, std::uint32_t vectorArtId) {
    self.art_.vectorArtId = vectorArtId;
    return self;
}

PointCloud3d PointCloud3d::withVectorArt(this PointCloud3d self, const stucanvas::art::VectorArtNode& style) {
    self.art_.inlineVectorArt = style;
    return self;
}

PointCloud3d PointCloud3d::withPointColor(this PointCloud3d self, std::array<float, 4> rgba) {
    if (!self.art_.inlineVectorArt.has_value()) self.art_.inlineVectorArt = stucanvas::art::VectorArtNode{};
    self.art_.inlineVectorArt->primaryColor = rgba;
    return self;
}

PointCloud3d PointCloud3d::withPointSize(this PointCloud3d self, float px) {
    if (!self.art_.inlineVectorArt.has_value()) self.art_.inlineVectorArt = stucanvas::art::VectorArtNode{};
    self.art_.inlineVectorArt->strokeWidthPx = std::max(0.5f, px);
    return self;
}

PointCloud3d PointCloud3d::withPointShape(this PointCloud3d self, stucanvas::art::VectorPointShape shape) {
    if (!self.art_.inlineVectorArt.has_value()) self.art_.inlineVectorArt = stucanvas::art::VectorArtNode{};
    self.art_.inlineVectorArt->pointShape = shape;
    return self;
}

PointCloud3d PointCloud3d::withGlow(this PointCloud3d self, float intensity) {
    if (!self.art_.inlineVectorArt.has_value()) self.art_.inlineVectorArt = stucanvas::art::VectorArtNode{};
    self.art_.inlineVectorArt->glowIntensity = std::max(0.0f, intensity);
    return self;
}

Polyline3d Polyline3d::bindVectorArt(this Polyline3d self, stucanvas::art::ArtStore& store, std::uint32_t vectorArtId) {
    const std::uint32_t gid = ensureVectorBoundGeometryId(self.art_);
    self.art_.vectorArtId = vectorArtId;
    self.art_.inlineVectorArt.reset();
    store.bindMaterialToGeometry(gid, vectorArtId);
    return self;
}

Polyline3d Polyline3d::withVectorArt(this Polyline3d self, std::uint32_t vectorArtId) {
    self.art_.vectorArtId = vectorArtId;
    return self;
}

Polyline3d Polyline3d::withVectorArt(this Polyline3d self, const stucanvas::art::VectorArtNode& style) {
    self.art_.inlineVectorArt = style;
    return self;
}

Mesh3d Mesh3d::bindVectorArt(this Mesh3d self, stucanvas::art::ArtStore& store, std::uint32_t vectorArtId) {
    const std::uint32_t gid = ensureVectorBoundGeometryId(self.art_);
    self.art_.vectorArtId = vectorArtId;
    self.art_.inlineVectorArt.reset();
    store.bindMaterialToGeometry(gid, vectorArtId);
    return self;
}

Mesh3d Mesh3d::withVectorArt(this Mesh3d self, std::uint32_t vectorArtId) {
    self.art_.vectorArtId = vectorArtId;
    return self;
}

Mesh3d Mesh3d::withVectorArt(this Mesh3d self, const stucanvas::art::VectorArtNode& style) {
    self.art_.inlineVectorArt = style;
    return self;
}

Mesh3d Mesh3d::withCustomShader(this Mesh3d self, std::uint32_t customShaderId) {
    self.art_.customShaderArtId = customShaderId;
    return self;
}

Brep3d Brep3d::bindVectorArt(this Brep3d self, stucanvas::art::ArtStore& store, std::uint32_t vectorArtId) {
    const std::uint32_t gid = ensureVectorBoundGeometryId(self.art_);
    self.art_.vectorArtId = vectorArtId;
    self.art_.inlineVectorArt.reset();
    store.bindMaterialToGeometry(gid, vectorArtId);
    return self;
}

Brep3d Brep3d::withVectorArt(this Brep3d self, std::uint32_t vectorArtId) {
    self.art_.vectorArtId = vectorArtId;
    return self;
}

Brep3d Brep3d::withVectorArt(this Brep3d self, const stucanvas::art::VectorArtNode& style) {
    self.art_.inlineVectorArt = style;
    return self;
}

Brep3d Brep3d::withCustomShader(this Brep3d self, std::uint32_t customShaderId) {
    self.art_.customShaderArtId = customShaderId;
    return self;
}

Volume3d Volume3d::bindVectorArt(this Volume3d self, stucanvas::art::ArtStore& store, std::uint32_t vectorArtId) {
    const std::uint32_t gid = ensureVectorBoundGeometryId(self.art_);
    self.art_.vectorArtId = vectorArtId;
    self.art_.inlineVectorArt.reset();
    store.bindMaterialToGeometry(gid, vectorArtId);
    return self;
}

Volume3d Volume3d::withVectorArt(this Volume3d self, std::uint32_t vectorArtId) {
    self.art_.vectorArtId = vectorArtId;
    return self;
}

Volume3d Volume3d::withVectorArt(this Volume3d self, const stucanvas::art::VectorArtNode& style) {
    self.art_.inlineVectorArt = style;
    return self;
}

Volume3d Volume3d::withCustomShader(this Volume3d self, std::uint32_t customShaderId) {
    self.art_.customShaderArtId = customShaderId;
    return self;
}

// ============================================================================
// Vector 3D Charts & Scientific Visualization Factories
// ============================================================================

namespace {

std::array<float, 4> sampleRamp4(const std::array<std::array<float, 3>, 5>& stops, float t, float alpha) noexcept {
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

std::array<float, 4> sampleVectorColormap(VectorColormap cmap, float t, const stucanvas::art::VectorArtNode& style) noexcept {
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

std::uint32_t pushColoredVertex(VectorMesh& out, Point3d p, const std::array<float, 4>& rgba) {
    const std::uint32_t idx = static_cast<std::uint32_t>(out.positions.size());
    out.positions.push_back(p);
    out.vertexColors.push_back(rgba[0]);
    out.vertexColors.push_back(rgba[1]);
    out.vertexColors.push_back(rgba[2]);
    out.vertexColors.push_back(rgba[3]);
    return idx;
}

void pushTri(VectorMesh& out, std::uint32_t a, std::uint32_t b, std::uint32_t c) {
    out.indices.push_back(a);
    out.indices.push_back(b);
    out.indices.push_back(c);
}

void appendBoxToMesh(VectorMesh& out, Point3d mn, Point3d mx, const std::array<float, 4>& rgba) {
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

void appendSphereToMesh(VectorMesh& out, Point3d center, double radius, std::uint32_t segs, const std::array<float, 4>& rgba) {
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

void appendPieSliceToMesh(VectorMesh& out,
                          Point3d center,
                          double rIn,
                          double rOut,
                          double yBot,
                          double yTop,
                          double a0,
                          double a1,
                          std::uint32_t arcSegs,
                          const std::array<float, 4>& rgba) {
    const std::uint32_t segs = std::max(2U, arcSegs);
    const double ri = std::max(0.0, std::min(rIn, rOut * 0.95));
    const double ro = std::max(1e-4, rOut);

    std::vector<Point3d> inBot(segs + 1U), inTop(segs + 1U), outBot(segs + 1U), outTop(segs + 1U);
    for (std::uint32_t i = 0; i <= segs; ++i) {
        const double u = static_cast<double>(i) / static_cast<double>(segs);
        const double a = a0 + (a1 - a0) * u;
        const double ca = std::cos(a);
        const double sa = std::sin(a);
        inBot[i] = {center.x + ri * ca, yBot, center.z + ri * sa};
        inTop[i] = {center.x + ri * ca, yTop, center.z + ri * sa};
        outBot[i] = {center.x + ro * ca, yBot, center.z + ro * sa};
        outTop[i] = {center.x + ro * ca, yTop, center.z + ro * sa};
    }

    auto quad = [&](Point3d p0, Point3d p1, Point3d p2, Point3d p3) {
        const std::uint32_t v0 = pushColoredVertex(out, p0, rgba);
        const std::uint32_t v1 = pushColoredVertex(out, p1, rgba);
        const std::uint32_t v2 = pushColoredVertex(out, p2, rgba);
        const std::uint32_t v3 = pushColoredVertex(out, p3, rgba);
        pushTri(out, v0, v1, v2);
        pushTri(out, v0, v2, v3);
    };

    for (std::uint32_t i = 0; i < segs; ++i) {
        // Top & bottom
        quad(inTop[i], outTop[i], outTop[i + 1U], inTop[i + 1U]);
        quad(inBot[i + 1U], outBot[i + 1U], outBot[i], inBot[i]);
        // Outer wall
        quad(outBot[i], outBot[i + 1U], outTop[i + 1U], outTop[i]);
        // Inner wall (if donut)
        if (ri > 1e-5) {
            quad(inBot[i + 1U], inBot[i], inTop[i], inTop[i + 1U]);
        }
    }
    // Start & end radial caps
    quad(inBot[0], outBot[0], outTop[0], inTop[0]);
    quad(outBot[segs], inBot[segs], inTop[segs], outTop[segs]);
}

} // namespace

Vector Vector::barChart3d(const VectorBarChart3dDesc& desc) {
    if (desc.values.empty()) {
        return Vector{};
    }
    std::size_t maxCols = 0U;
    double minVal = 1e30;
    double maxVal = -1e30;
    for (const auto& row : desc.values) {
        maxCols = std::max(maxCols, row.size());
        for (const double v : row) {
            minVal = std::min(minVal, v);
            maxVal = std::max(maxVal, v);
        }
    }
    if (maxCols == 0U) {
        return Vector{};
    }
    const double spanVal = std::max(1e-6, maxVal - std::min(0.0, minVal));
    const double bw = std::max(1e-3, desc.barWidthMeters);
    const double bd = std::max(1e-3, desc.barDepthMeters);
    const double gap = std::max(0.0, desc.gapMeters);
    const double stepX = bw + gap;
    const double stepZ = bd + gap;
    const double totalW = static_cast<double>(maxCols) * stepX - gap;
    const double totalD = static_cast<double>(desc.values.size()) * stepZ - gap;
    const double startX = desc.originMeters.x - totalW * 0.5;
    const double startZ = desc.originMeters.z - totalD * 0.5;

    VectorAsset asset{};
    VectorMesh vm{};
    vm.style = desc.style;
    vm.style.colorMode = stucanvas::art::VectorColorMode::VertexColor;
    vm.style.primaryColor = {1.0f, 1.0f, 1.0f, desc.style.primaryColor[3]};
    if (vm.style.shadingMode == stucanvas::art::VectorShadingMode::TwoSided) {
        vm.style.shadingMode = stucanvas::art::VectorShadingMode::MatCap;
    }

    for (std::size_t r = 0; r < desc.values.size(); ++r) {
        for (std::size_t c = 0; c < desc.values[r].size(); ++c) {
            const double val = desc.values[r][c];
            const double h = val * desc.heightScaleMeters;
            const double x0 = startX + static_cast<double>(c) * stepX;
            const double z0 = startZ + static_cast<double>(r) * stepZ;
            const double y0 = std::min(desc.originMeters.y, desc.originMeters.y + h);
            const double y1 = std::max(desc.originMeters.y, desc.originMeters.y + h);
            if (y1 - y0 < 1e-5) continue;
            const float normT = static_cast<float>((val - std::min(0.0, minVal)) / spanVal);
            const auto col = sampleVectorColormap(desc.colormap, normT, desc.style);
            appendBoxToMesh(vm, {x0, y0, z0}, {x0 + bw, y1, z0 + bd}, col);
        }
    }
    if (!vm.indices.empty()) {
        asset.meshes.push_back(std::move(vm));
    }
    Vector out(std::move(asset));
    if (desc.showBaseGrid) {
        const Vector baseGrid = Vector::grid3d(VectorGrid3dDesc{
            .centerMeters = desc.originMeters,
            .sizeXMeters = totalW + stepX * 0.6,
            .sizeZMeters = totalD + stepZ * 0.6,
            .divisionsX = static_cast<std::uint32_t>(std::max<std::size_t>(2U, maxCols)),
            .divisionsZ = static_cast<std::uint32_t>(std::max<std::size_t>(2U, desc.values.size())),
            .strokeWidthPx = 1.25,
        });
        out = std::move(out).mergeWith(baseGrid);
    }
    return out;
}

Vector Vector::surfacePlot3d(const VectorSurfacePlot3dDesc& desc) {
    if (!desc.heightFn) {
        return Vector{};
    }
    const std::uint32_t nx = std::max(2U, desc.nx);
    const std::uint32_t nz = std::max(2U, desc.nz);
    std::vector<double> heights(static_cast<std::size_t>(nx) * nz, 0.0);
    double minH = 1e30;
    double maxH = -1e30;

    for (std::uint32_t iz = 0; iz < nz; ++iz) {
        const double fz = static_cast<double>(iz) / static_cast<double>(nz - 1U);
        const double z = desc.minZMeters + (desc.maxZMeters - desc.minZMeters) * fz;
        for (std::uint32_t ix = 0; ix < nx; ++ix) {
            const double fx = static_cast<double>(ix) / static_cast<double>(nx - 1U);
            const double x = desc.minXMeters + (desc.maxXMeters - desc.minXMeters) * fx;
            const double h = desc.heightFn(x, z) * desc.heightScaleMeters;
            heights[static_cast<std::size_t>(iz) * nx + ix] = h;
            minH = std::min(minH, h);
            maxH = std::max(maxH, h);
        }
    }
    const double spanH = std::max(1e-6, maxH - minH);

    VectorAsset asset{};
    VectorMesh vm{};
    vm.style = desc.style;
    vm.style.colorMode = stucanvas::art::VectorColorMode::VertexColor;
    vm.style.primaryColor = {1.0f, 1.0f, 1.0f, desc.style.primaryColor[3]};
    vm.style.wireframeOverlay = desc.showWireframe || desc.style.wireframeOverlay;
    vm.style.contourLines = desc.showContours || desc.style.contourLines;
    vm.style.contourSpacingMeters = desc.contourSpacingMeters;
    vm.positions.reserve(static_cast<std::size_t>(nx) * nz);
    vm.vertexColors.reserve(static_cast<std::size_t>(nx) * nz * 4U);

    for (std::uint32_t iz = 0; iz < nz; ++iz) {
        const double fz = static_cast<double>(iz) / static_cast<double>(nz - 1U);
        const double z = desc.minZMeters + (desc.maxZMeters - desc.minZMeters) * fz;
        for (std::uint32_t ix = 0; ix < nx; ++ix) {
            const double fx = static_cast<double>(ix) / static_cast<double>(nx - 1U);
            const double x = desc.minXMeters + (desc.maxXMeters - desc.minXMeters) * fx;
            const double y = heights[static_cast<std::size_t>(iz) * nx + ix];
            const float normT = static_cast<float>((y - minH) / spanH);
            pushColoredVertex(vm, {x, y, z}, sampleVectorColormap(desc.colormap, normT, desc.style));
        }
    }
    vm.indices.reserve(static_cast<std::size_t>(nx - 1U) * (nz - 1U) * 6U);
    for (std::uint32_t iz = 0; iz + 1U < nz; ++iz) {
        for (std::uint32_t ix = 0; ix + 1U < nx; ++ix) {
            const std::uint32_t a = iz * nx + ix;
            const std::uint32_t b = a + 1U;
            const std::uint32_t c = a + nx;
            const std::uint32_t d = c + 1U;
            pushTri(vm, a, c, b);
            pushTri(vm, b, c, d);
        }
    }
    asset.meshes.push_back(std::move(vm));
    return Vector(std::move(asset));
}

Vector Vector::parametricSurface(const VectorParametricSurfaceDesc& desc) {
    if (!desc.surfaceFn) {
        return Vector{};
    }
    const std::uint32_t nu = std::max(2U, desc.uSamples);
    const std::uint32_t nv = std::max(2U, desc.vSamples);
    std::vector<Point3d> pts(static_cast<std::size_t>(nu) * nv);
    double minY = 1e30;
    double maxY = -1e30;
    for (std::uint32_t iv = 0; iv < nv; ++iv) {
        const double fv = static_cast<double>(iv) / static_cast<double>(nv - 1U);
        const double v = desc.vMin + (desc.vMax - desc.vMin) * fv;
        for (std::uint32_t iu = 0; iu < nu; ++iu) {
            const double fu = static_cast<double>(iu) / static_cast<double>(nu - 1U);
            const double u = desc.uMin + (desc.uMax - desc.uMin) * fu;
            const Point3d p = desc.surfaceFn(u, v);
            pts[static_cast<std::size_t>(iv) * nu + iu] = p;
            minY = std::min(minY, p.y);
            maxY = std::max(maxY, p.y);
        }
    }
    const double spanY = std::max(1e-6, maxY - minY);
    VectorAsset asset{};
    VectorMesh vm{};
    vm.style = desc.style;
    vm.style.colorMode = stucanvas::art::VectorColorMode::VertexColor;
    vm.style.primaryColor = {1.0f, 1.0f, 1.0f, desc.style.primaryColor[3]};
    for (const auto& p : pts) {
        const float normT = static_cast<float>((p.y - minY) / spanY);
        pushColoredVertex(vm, p, sampleVectorColormap(desc.colormap, normT, desc.style));
    }
    for (std::uint32_t iv = 0; iv + 1U < nv; ++iv) {
        for (std::uint32_t iu = 0; iu + 1U < nu; ++iu) {
            const std::uint32_t a = iv * nu + iu;
            const std::uint32_t b = a + 1U;
            const std::uint32_t c = a + nu;
            const std::uint32_t d = c + 1U;
            pushTri(vm, a, c, b);
            pushTri(vm, b, c, d);
        }
    }
    asset.meshes.push_back(std::move(vm));
    return Vector(std::move(asset));
}

Vector Vector::scatterPlot3d(const VectorScatterPlot3dDesc& desc) {
    if (desc.pointsMeters.empty()) {
        return Vector{};
    }
    double minVal = 1e30;
    double maxVal = -1e30;
    const bool hasVals = (desc.values.size() == desc.pointsMeters.size());
    for (std::size_t i = 0; i < desc.pointsMeters.size(); ++i) {
        const double v = hasVals ? desc.values[i] : desc.pointsMeters[i].y;
        minVal = std::min(minVal, v);
        maxVal = std::max(maxVal, v);
    }
    const double spanVal = std::max(1e-6, maxVal - minVal);

    VectorAsset asset{};
    if (desc.useSpheres) {
        VectorMesh vm{};
        vm.style = desc.style;
        vm.style.colorMode = stucanvas::art::VectorColorMode::VertexColor;
        vm.style.primaryColor = {1.0f, 1.0f, 1.0f, desc.style.primaryColor[3]};
        if (vm.style.shadingMode == stucanvas::art::VectorShadingMode::TwoSided) {
            vm.style.shadingMode = stucanvas::art::VectorShadingMode::MatCap;
        }
        for (std::size_t i = 0; i < desc.pointsMeters.size(); ++i) {
            const double v = hasVals ? desc.values[i] : desc.pointsMeters[i].y;
            const float normT = static_cast<float>((v - minVal) / spanVal);
            appendSphereToMesh(vm, desc.pointsMeters[i], std::max(1e-4, desc.sphereRadiusMeters),
                               desc.sphereSegments, sampleVectorColormap(desc.colormap, normT, desc.style));
        }
        asset.meshes.push_back(std::move(vm));
    } else {
        VectorPointCloud vpc{};
        vpc.points = desc.pointsMeters;
        vpc.style = desc.style;
        asset.pointClouds.push_back(std::move(vpc));
    }

    Vector out(std::move(asset));
    if (desc.showDropLines) {
        VectorPath3dDesc dropDesc{};
        dropDesc.style = VectorPathStyle{
            .stroke = stucanvas::svgx::SvgXColor{140, 185, 235, 130},
            .strokeWidth = 1.25,
        };
        for (const auto& p : desc.pointsMeters) {
            dropDesc.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = p});
            dropDesc.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = {p.x, desc.basePlaneYMeters, p.z}});
        }
        out = std::move(out).mergeWith(Vector::fromVectorPath(dropDesc));
    }
    return out;
}

Vector Vector::linePlot3d(const VectorLinePlot3dDesc& desc) {
    if (desc.series.empty()) {
        return Vector{};
    }
    std::vector<Vector> parts;
    parts.reserve(desc.series.size() * 2U + 1U);
    VectorMesh markers{};
    markers.style = desc.style;
    markers.style.colorMode = stucanvas::art::VectorColorMode::VertexColor;
    markers.style.primaryColor = {1.0f, 1.0f, 1.0f, 1.0f};
    markers.style.shadingMode = stucanvas::art::VectorShadingMode::MatCap;

    for (const auto& s : desc.series) {
        if (s.pointsMeters.size() < 2U) continue;
        VectorPath3dDesc pd{};
        pd.style = VectorPathStyle{
            .stroke = rgbaFloatToSvgX(s.color),
            .strokeWidth = static_cast<double>(std::max(0.5f, s.strokeWidthPx)),
        };
        pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = s.pointsMeters[0]});
        for (std::size_t i = 1; i < s.pointsMeters.size(); ++i) {
            pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = s.pointsMeters[i]});
        }
        parts.push_back(Vector::fromVectorPath(pd));
        if (s.showMarkers) {
            for (const auto& p : s.pointsMeters) {
                appendSphereToMesh(markers, p, std::max(1e-4, s.markerRadiusMeters), 8U, s.color);
            }
        }
    }
    if (!markers.indices.empty()) {
        VectorAsset ma{};
        ma.meshes.push_back(std::move(markers));
        parts.push_back(Vector(std::move(ma)));
    }
    Vector out = Vector::merge(parts);
    if (desc.showCoordinateBox && !out.empty()) {
        out = std::move(out).mergeWith(Vector::coordinateBox3d(VectorCoordinateBox3dDesc{.bounds = out.bounds()}));
    }
    return out;
}

Vector Vector::pieChart3d(const VectorPieChart3dDesc& desc) {
    if (desc.slices.empty()) {
        return Vector{};
    }
    double total = 0.0;
    for (const auto& s : desc.slices) {
        if (s.value > 0.0) total += s.value;
    }
    if (total <= 1e-9) {
        return Vector{};
    }

    VectorAsset asset{};
    VectorMesh vm{};
    vm.style = desc.style;
    vm.style.colorMode = stucanvas::art::VectorColorMode::VertexColor;
    vm.style.primaryColor = {1.0f, 1.0f, 1.0f, desc.style.primaryColor[3]};
    if (vm.style.shadingMode == stucanvas::art::VectorShadingMode::TwoSided) {
        vm.style.shadingMode = stucanvas::art::VectorShadingMode::MatCap;
    }

    constexpr double kTwoPi = 6.28318530717958647692;
    const double yBot = desc.centerMeters.y;
    const double yTop = desc.centerMeters.y + std::max(1e-3, desc.thicknessMeters);
    double curAngle = 0.0;

    for (const auto& slice : desc.slices) {
        if (slice.value <= 0.0) continue;
        const double frac = slice.value / total;
        const double sweep = frac * kTwoPi;
        const double mid = curAngle + sweep * 0.5;
        const Point3d c{
            desc.centerMeters.x + std::cos(mid) * slice.explodeOffsetMeters,
            desc.centerMeters.y,
            desc.centerMeters.z + std::sin(mid) * slice.explodeOffsetMeters,
        };
        const std::uint32_t segs = std::max(3U, static_cast<std::uint32_t>(std::lround(frac * static_cast<double>(std::max(12U, desc.totalArcSegments)))));
        appendPieSliceToMesh(vm, c, desc.innerRadiusMeters, desc.outerRadiusMeters, yBot, yTop,
                             curAngle, curAngle + sweep, segs, slice.color);
        curAngle += sweep;
    }
    if (!vm.indices.empty()) {
        asset.meshes.push_back(std::move(vm));
    }
    return Vector(std::move(asset));
}

Vector Vector::ribbonPlot3d(const VectorRibbonPlot3dDesc& desc) {
    if (desc.series.empty()) {
        return Vector{};
    }
    double minVal = 1e30;
    double maxVal = -1e30;
    for (const auto& s : desc.series) {
        for (const double v : s) {
            minVal = std::min(minVal, v);
            maxVal = std::max(maxVal, v);
        }
    }
    const double spanVal = std::max(1e-6, maxVal - std::min(0.0, minVal));
    const double halfW = std::max(0.05, desc.widthXMeters) * 0.5;
    const double halfT = std::max(1e-3, desc.ribbonThicknessZMeters) * 0.5;
    const double totalZ = static_cast<double>(desc.series.size() - 1U) * desc.seriesSpacingZMeters;

    VectorAsset asset{};
    VectorMesh vm{};
    vm.style = desc.style;
    vm.style.colorMode = stucanvas::art::VectorColorMode::VertexColor;
    vm.style.primaryColor = {1.0f, 1.0f, 1.0f, desc.style.primaryColor[3]};
    if (vm.style.shadingMode == stucanvas::art::VectorShadingMode::TwoSided) {
        vm.style.shadingMode = stucanvas::art::VectorShadingMode::MatCap;
    }

    auto quad = [&](Point3d p0, const std::array<float, 4>& c0,
                    Point3d p1, const std::array<float, 4>& c1,
                    Point3d p2, const std::array<float, 4>& c2,
                    Point3d p3, const std::array<float, 4>& c3) {
        const std::uint32_t v0 = pushColoredVertex(vm, p0, c0);
        const std::uint32_t v1 = pushColoredVertex(vm, p1, c1);
        const std::uint32_t v2 = pushColoredVertex(vm, p2, c2);
        const std::uint32_t v3 = pushColoredVertex(vm, p3, c3);
        pushTri(vm, v0, v1, v2);
        pushTri(vm, v0, v2, v3);
    };

    for (std::size_t si = 0; si < desc.series.size(); ++si) {
        const auto& s = desc.series[si];
        if (s.size() < 2U) continue;
        const double zc = desc.originMeters.z - totalZ * 0.5 + static_cast<double>(si) * desc.seriesSpacingZMeters;
        const double z0 = zc - halfT;
        const double z1 = zc + halfT;
        const double yBase = desc.originMeters.y;

        for (std::size_t i = 0; i + 1U < s.size(); ++i) {
            const double x0 = desc.originMeters.x - halfW + desc.widthXMeters * static_cast<double>(i) / static_cast<double>(s.size() - 1U);
            const double x1 = desc.originMeters.x - halfW + desc.widthXMeters * static_cast<double>(i + 1U) / static_cast<double>(s.size() - 1U);
            const double y0 = yBase + s[i] * desc.heightScaleMeters;
            const double y1 = yBase + s[i + 1U] * desc.heightScaleMeters;
            const float t0 = static_cast<float>((s[i] - std::min(0.0, minVal)) / spanVal);
            const float t1 = static_cast<float>((s[i + 1U] - std::min(0.0, minVal)) / spanVal);
            const auto c0 = sampleVectorColormap(desc.colormap, t0, desc.style);
            const auto c1 = sampleVectorColormap(desc.colormap, t1, desc.style);
            const auto cb = sampleVectorColormap(desc.colormap, 0.0f, desc.style);

            // Top slope
            quad({x0, y0, z0}, c0, {x0, y0, z1}, c0, {x1, y1, z1}, c1, {x1, y1, z0}, c1);
            // Front & back walls
            quad({x0, yBase, z1}, cb, {x1, yBase, z1}, cb, {x1, y1, z1}, c1, {x0, y0, z1}, c0);
            quad({x1, yBase, z0}, cb, {x0, yBase, z0}, cb, {x0, y0, z0}, c0, {x1, y1, z0}, c1);
        }
    }
    if (!vm.indices.empty()) {
        asset.meshes.push_back(std::move(vm));
    }
    Vector out(std::move(asset));
    if (desc.showBaseGrid) {
        out = std::move(out).mergeWith(Vector::grid3d(VectorGrid3dDesc{
            .centerMeters = desc.originMeters,
            .sizeXMeters = desc.widthXMeters * 1.12,
            .sizeZMeters = totalZ + desc.seriesSpacingZMeters * 1.4,
            .divisionsX = 8U,
            .divisionsZ = static_cast<std::uint32_t>(std::max<std::size_t>(2U, desc.series.size())),
            .strokeWidthPx = 1.25,
        }));
    }
    return out;
}

Vector Vector::graph3d(const VectorGraph3dDesc& desc) {
    const std::size_t n = desc.nodes.size();
    if (n == 0U) {
        return Vector{};
    }
    std::vector<Point3d> pos(n);
    std::vector<bool> pinned(n, false);
    constexpr double kGoldenAngle = 2.39996322972865332;
    const double R = std::max(0.1, desc.layoutRadiusMeters);

    for (std::size_t i = 0; i < n; ++i) {
        if (desc.nodes[i].positionMeters.has_value()) {
            pos[i] = *desc.nodes[i].positionMeters;
            pinned[i] = true;
        } else {
            const double y = 1.0 - (2.0 * (static_cast<double>(i) + 0.5)) / static_cast<double>(n);
            const double rad = std::sqrt(std::max(0.0, 1.0 - y * y));
            const double theta = kGoldenAngle * static_cast<double>(i);
            pos[i] = {
                desc.centerMeters.x + R * rad * std::cos(theta),
                desc.centerMeters.y + R * y,
                desc.centerMeters.z + R * rad * std::sin(theta),
            };
        }
    }

    // 3D Fruchterman-Reingold force-directed relaxation for unpinned nodes
    const double kIdeal = R * std::pow(4.0 / static_cast<double>(std::max<std::size_t>(2U, n)), 1.0 / 3.0);
    std::vector<Point3d> disp(n);
    for (std::uint32_t iter = 0; iter < desc.layoutIterations; ++iter) {
        for (auto& d : disp) d = {0.0, 0.0, 0.0};
        const double temp = R * 0.12 * (1.0 - static_cast<double>(iter) / static_cast<double>(std::max(1U, desc.layoutIterations)));
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = i + 1U; j < n; ++j) {
                const double dx = pos[i].x - pos[j].x;
                const double dy = pos[i].y - pos[j].y;
                const double dz = pos[i].z - pos[j].z;
                const double d = std::max(1e-3, std::sqrt(dx * dx + dy * dy + dz * dz));
                const double f = (kIdeal * kIdeal) / d;
                const double fx = (dx / d) * f;
                const double fy = (dy / d) * f;
                const double fz = (dz / d) * f;
                disp[i].x += fx; disp[i].y += fy; disp[i].z += fz;
                disp[j].x -= fx; disp[j].y -= fy; disp[j].z -= fz;
            }
        }
        for (const auto& e : desc.edges) {
            if (e.from >= n || e.to >= n || e.from == e.to) continue;
            const double dx = pos[e.from].x - pos[e.to].x;
            const double dy = pos[e.from].y - pos[e.to].y;
            const double dz = pos[e.from].z - pos[e.to].z;
            const double d = std::max(1e-3, std::sqrt(dx * dx + dy * dy + dz * dz));
            const double f = (d * d) / kIdeal;
            const double fx = (dx / d) * f;
            const double fy = (dy / d) * f;
            const double fz = (dz / d) * f;
            disp[e.from].x -= fx; disp[e.from].y -= fy; disp[e.from].z -= fz;
            disp[e.to].x += fx; disp[e.to].y += fy; disp[e.to].z += fz;
        }
        for (std::size_t i = 0; i < n; ++i) {
            if (pinned[i]) continue;
            // Gentle gravity toward center
            disp[i].x += (desc.centerMeters.x - pos[i].x) * 0.15;
            disp[i].y += (desc.centerMeters.y - pos[i].y) * 0.15;
            disp[i].z += (desc.centerMeters.z - pos[i].z) * 0.15;
            const double d = std::sqrt(disp[i].x * disp[i].x + disp[i].y * disp[i].y + disp[i].z * disp[i].z);
            if (d > 1e-6) {
                const double step = std::min(d, temp);
                pos[i].x += (disp[i].x / d) * step;
                pos[i].y += (disp[i].y / d) * step;
                pos[i].z += (disp[i].z / d) * step;
            }
        }
    }

    VectorAsset asset{};
    VectorMesh nodeMesh{};
    nodeMesh.style = desc.style;
    nodeMesh.style.colorMode = stucanvas::art::VectorColorMode::VertexColor;
    nodeMesh.style.primaryColor = {1.0f, 1.0f, 1.0f, desc.style.primaryColor[3]};
    if (nodeMesh.style.shadingMode == stucanvas::art::VectorShadingMode::TwoSided) {
        nodeMesh.style.shadingMode = stucanvas::art::VectorShadingMode::MatCap;
    }

    for (std::size_t i = 0; i < n; ++i) {
        const auto col = sampleVectorColormap(desc.colormap, static_cast<float>(desc.nodes[i].value), desc.style);
        appendSphereToMesh(nodeMesh, pos[i], std::max(1e-3, desc.nodes[i].radiusMeters), 12U, col);
    }

    VectorPath3dDesc edgePath{};
    edgePath.style = VectorPathStyle{.stroke = desc.edgeColor, .strokeWidth = desc.edgeStrokeWidthPx};
    for (const auto& e : desc.edges) {
        if (e.from >= n || e.to >= n || e.from == e.to) continue;
        edgePath.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = pos[e.from]});
        edgePath.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = pos[e.to]});
        if (e.directed) {
            const Point3d a = pos[e.from];
            const Point3d b = pos[e.to];
            const double dx = b.x - a.x, dy = b.y - a.y, dz = b.z - a.z;
            const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
            const double stopBack = desc.nodes[e.to].radiusMeters * 1.15;
            if (len > stopBack + 0.08) {
                const Point3d tip{b.x - (dx / len) * stopBack, b.y - (dy / len) * stopBack, b.z - (dz / len) * stopBack};
                const Point3d neck{tip.x - (dx / len) * 0.12, tip.y - (dy / len) * 0.12, tip.z - (dz / len) * 0.12};
                const std::array<float, 4> ec{desc.edgeColor.r / 255.0f, desc.edgeColor.g / 255.0f, desc.edgeColor.b / 255.0f, 1.0f};
                appendArrowToMesh(nodeMesh, neck, tip, 0.008, 0.032, 0.10, 8U, &ec);
            }
        }
    }
    if (!nodeMesh.indices.empty()) {
        asset.meshes.push_back(std::move(nodeMesh));
    }
    Vector out(std::move(asset));
    if (!edgePath.segments.empty()) {
        out = std::move(out).mergeWith(Vector::fromVectorPath(edgePath));
    }
    return out;
}

Vector Vector::boundingBox(const VectorBoundingBoxDesc& desc) {
    const Point3d mn = desc.bounds.minimum;
    const Point3d mx = desc.bounds.maximum;
    const std::array<Point3d, 8> c{{
        {mn.x, mn.y, mn.z}, {mx.x, mn.y, mn.z}, {mx.x, mx.y, mn.z}, {mn.x, mx.y, mn.z},
        {mn.x, mn.y, mx.z}, {mx.x, mn.y, mx.z}, {mx.x, mx.y, mx.z}, {mn.x, mx.y, mx.z},
    }};
    const std::array<std::pair<std::size_t, std::size_t>, 12> edges{{
        {0, 1}, {1, 2}, {2, 3}, {3, 0},
        {4, 5}, {5, 6}, {6, 7}, {7, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7},
    }};
    VectorPath3dDesc pd{};
    pd.style = VectorPathStyle{.stroke = desc.color, .strokeWidth = desc.strokeWidthPx};
    for (const auto& [a, b] : edges) {
        pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = c[a]});
        pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = c[b]});
    }
    Vector out = Vector::fromVectorPath(pd);
    if (desc.showCornerNodes) {
        VectorAsset asset{};
        VectorMesh vm{};
        vm.style.colorMode = stucanvas::art::VectorColorMode::VertexColor;
        vm.style.primaryColor = {1.0f, 1.0f, 1.0f, 1.0f};
        vm.style.shadingMode = stucanvas::art::VectorShadingMode::MatCap;
        const std::array<float, 4> col{desc.color.r / 255.0f, desc.color.g / 255.0f, desc.color.b / 255.0f, 1.0f};
        for (const auto& p : c) {
            appendSphereToMesh(vm, p, std::max(1e-4, desc.cornerRadiusMeters), 8U, col);
        }
        asset.meshes.push_back(std::move(vm));
        out = std::move(out).mergeWith(Vector(std::move(asset)));
    }
    return out;
}

Vector Vector::coordinateBox3d(const VectorCoordinateBox3dDesc& desc) {
    const Point3d mn = desc.bounds.minimum;
    const Point3d mx = desc.bounds.maximum;
    const std::uint32_t dx = std::max(1U, desc.divisionsX);
    const std::uint32_t dy = std::max(1U, desc.divisionsY);
    const std::uint32_t dz = std::max(1U, desc.divisionsZ);

    VectorPath3dDesc gridPd{};
    gridPd.style = VectorPathStyle{.stroke = desc.gridColor, .strokeWidth = desc.strokeWidthPx};
    VectorPath3dDesc framePd{};
    framePd.style = VectorPathStyle{.stroke = desc.frameColor, .strokeWidth = desc.strokeWidthPx * 1.45};

    auto pushSeg = [](VectorPath3dDesc& pd, Point3d a, Point3d b) {
        pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::MoveTo, .p0 = a});
        pd.segments.push_back(VectorPathSegment{.verb = VectorPathVerb::LineTo, .p0 = b});
    };

    // Floor (y = mn.y), Back wall (z = mn.z), Left wall (x = mn.x)
    for (std::uint32_t i = 0; i <= dx; ++i) {
        const double x = mn.x + (mx.x - mn.x) * static_cast<double>(i) / static_cast<double>(dx);
        const bool edge = (i == 0U || i == dx);
        pushSeg(edge ? framePd : gridPd, {x, mn.y, mn.z}, {x, mn.y, mx.z});
        pushSeg(edge ? framePd : gridPd, {x, mn.y, mn.z}, {x, mx.y, mn.z});
    }
    for (std::uint32_t j = 0; j <= dy; ++j) {
        const double y = mn.y + (mx.y - mn.y) * static_cast<double>(j) / static_cast<double>(dy);
        const bool edge = (j == 0U || j == dy);
        pushSeg(edge ? framePd : gridPd, {mn.x, y, mn.z}, {mx.x, y, mn.z});
        pushSeg(edge ? framePd : gridPd, {mn.x, y, mn.z}, {mn.x, y, mx.z});
    }
    for (std::uint32_t k = 0; k <= dz; ++k) {
        const double z = mn.z + (mx.z - mn.z) * static_cast<double>(k) / static_cast<double>(dz);
        const bool edge = (k == 0U || k == dz);
        pushSeg(edge ? framePd : gridPd, {mn.x, mn.y, z}, {mx.x, mn.y, z});
        pushSeg(edge ? framePd : gridPd, {mn.x, mn.y, z}, {mn.x, mx.y, z});
    }

    std::vector<Vector> parts;
    if (!gridPd.segments.empty()) parts.push_back(Vector::fromVectorPath(gridPd));
    if (!framePd.segments.empty()) parts.push_back(Vector::fromVectorPath(framePd));
    if (desc.showAxes) {
        const double axisLen = std::min({mx.x - mn.x, mx.y - mn.y, mx.z - mn.z}) * 0.35;
        parts.push_back(Vector::axes(VectorAxesDesc{
            .originMeters = mn,
            .lengthMeters = std::max(0.25, axisLen),
            .shaftRadiusMeters = 0.015,
            .headRadiusMeters = 0.042,
            .headLengthMeters = 0.11,
        }));
    }
    return Vector::merge(parts);
}

} // namespace stucanvas::modeling
