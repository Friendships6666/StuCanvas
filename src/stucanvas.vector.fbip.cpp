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

#include "vector_fbip_internal.h"

namespace stucanvas::modeling {

using namespace vector_detail;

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


Mat4d makeEulerMatrixDeg(Point3d eulerDeg) noexcept {
    constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
    const double rx = eulerDeg.x * kDeg2Rad;
    const double ry = eulerDeg.y * kDeg2Rad;
    const double rz = eulerDeg.z * kDeg2Rad;
    const double cx = std::cos(rx), sx = std::sin(rx);
    const double cy = std::cos(ry), sy = std::sin(ry);
    const double cz = std::cos(rz), sz = std::sin(rz);
    Mat4d rotRowMajor = Mat4d::identity();
    // Row-major R = Rz * Ry * Rx
    rotRowMajor.rows[0] = cy * cz;
    rotRowMajor.rows[1] = sx * sy * cz - cx * sz;
    rotRowMajor.rows[2] = cx * sy * cz + sx * sz;
    rotRowMajor.rows[4] = cy * sz;
    rotRowMajor.rows[5] = sx * sy * sz + cx * cz;
    rotRowMajor.rows[6] = cx * sy * sz - sx * cz;
    rotRowMajor.rows[8] = -sy;
    rotRowMajor.rows[9] = sx * cy;
    rotRowMajor.rows[10] = cx * cy;
    return rotRowMajor;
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
    Mat4d rotRowMajor = Mat4d::identity();
    // Row-major Rodrigues rotation
    rotRowMajor.rows[0] = c + ux * ux * ic;
    rotRowMajor.rows[1] = ux * uy * ic - uz * s;
    rotRowMajor.rows[2] = ux * uz * ic + uy * s;
    rotRowMajor.rows[4] = uy * ux * ic + uz * s;
    rotRowMajor.rows[5] = c + uy * uy * ic;
    rotRowMajor.rows[6] = uy * uz * ic - ux * s;
    rotRowMajor.rows[8] = uz * ux * ic - uy * s;
    rotRowMajor.rows[9] = uz * uy * ic + ux * s;
    rotRowMajor.rows[10] = c + uz * uz * ic;
    const Point3d rp = rotRowMajor.transformPoint(pivot);
    rotRowMajor.rows[3] = pivot.x - rp.x;
    rotRowMajor.rows[7] = pivot.y - rp.y;
    rotRowMajor.rows[11] = pivot.z - rp.z;
    return rotRowMajor;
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

void Vector::applyTransformImpl(const Mat4d& matrixRowMajor) {
    auto& a = mutableAsset();
    auto xformDir = [&](Point3d d) -> Point3d {
        const Point3d p1 = matrixRowMajor.transformPoint(d);
        const Point3d p0 = matrixRowMajor.transformPoint({0.0, 0.0, 0.0});
        return {p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
    };
    for (auto& mesh : a.meshes) {
        for (auto& p : mesh.positions) {
            p = matrixRowMajor.transformPoint(p);
        }
    }
    for (auto& cloud : a.pointClouds) {
        for (auto& p : cloud.points) {
            p = matrixRowMajor.transformPoint(p);
        }
    }
    for (auto& draw : a.draws) {
        draw.planeOrigin = matrixRowMajor.transformPoint(draw.planeOrigin);
        draw.planeU = xformDir(draw.planeU);
        draw.planeV = xformDir(draw.planeV);
        for (auto& seg : draw.segments) {
            if (seg.verb == VectorPathVerb::Close) continue;
            seg.p0 = matrixRowMajor.transformPoint(seg.p0);
            if (seg.verb == VectorPathVerb::QuadTo || seg.verb == VectorPathVerb::ConicTo || seg.verb == VectorPathVerb::CubicTo) {
                seg.p1 = matrixRowMajor.transformPoint(seg.p1);
            }
            if (seg.verb == VectorPathVerb::CubicTo) {
                seg.p2 = matrixRowMajor.transformPoint(seg.p2);
            }
        }
    }
}

Vector Vector::translate(this Vector self, Point3d delta) {
    Mat4d transRowMajor = Mat4d::identity();
    transRowMajor.rows[3] = delta.x;
    transRowMajor.rows[7] = delta.y;
    transRowMajor.rows[11] = delta.z;
    self.applyTransformImpl(transRowMajor);
    return self;
}

Vector Vector::scale(this Vector self, double uniform) {
    return std::move(self).scale(Point3d{uniform, uniform, uniform});
}

Vector Vector::scale(this Vector self, Point3d factors) {
    Mat4d scaleRowMajor = Mat4d::identity();
    scaleRowMajor.rows[0] = factors.x;
    scaleRowMajor.rows[5] = factors.y;
    scaleRowMajor.rows[10] = factors.z;
    self.applyTransformImpl(scaleRowMajor);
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

Vector Vector::transform(this Vector self, const Mat4d& matrixRowMajor) {
    self.applyTransformImpl(matrixRowMajor);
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


} // namespace stucanvas::modeling
