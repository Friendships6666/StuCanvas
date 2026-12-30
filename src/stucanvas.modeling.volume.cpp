module;

#include "modeling_sculpt.h"
#include "modeling_kernels.h"
#include "modeling_cgal.h"
#include "modeling_manifold.h"
#include "modeling_occt.h"
#include "modeling_openvdb.h"

#include <stuplot/utils/interval.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <numeric>
#include <numbers>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

module stucanvas.modeling;

#include "modeling_svgx.h"
#include "modeling_vector_path.h"


#include "modeling_internal.h"

namespace stucanvas::modeling {
using namespace modeling_detail;

// ============================================================================
// Volume3d Factories, Operators & Conversions
// ============================================================================

Volume3d Volume3d::sphere(Point3d center, double radius, double voxelSize, double halfWidth) {
    const double c[3]{center.x, center.y, center.z};
    return fromVdbDense(detail::createSphereVolumeVdb(c, radius, voxelSize, halfWidth));
}

Volume3d Volume3d::box(Point3d minPt, Point3d maxPt, double voxelSize, double halfWidth) {
    const double bMin[3]{minPt.x, minPt.y, minPt.z};
    const double bMax[3]{maxPt.x, maxPt.y, maxPt.z};
    return fromVdbDense(detail::createBoxVolumeVdb(bMin, bMax, voxelSize, halfWidth));
}

Volume3d Volume3d::platonic(PlatonicKind kind, double radius, Point3d center, double voxelSize, double halfWidth) {
    int faceCount = 6;
    switch (kind) {
        case PlatonicKind::Tetrahedron: faceCount = 4; break;
        case PlatonicKind::Hexahedron: faceCount = 6; break;
        case PlatonicKind::Octahedron: faceCount = 8; break;
        case PlatonicKind::Dodecahedron: faceCount = 12; break;
        case PlatonicKind::Icosahedron: faceCount = 20; break;
    }
    const double c[3]{center.x, center.y, center.z};
    return fromVdbDense(detail::createPlatonicVolumeVdb(faceCount, radius, c, voxelSize, halfWidth));
}

Volume3d Volume3d::capsule(Point3d p0, Point3d p1, double radius, double voxelSize, double halfWidth) {
    const double a[3]{p0.x, p0.y, p0.z};
    const double b[3]{p1.x, p1.y, p1.z};
    return fromVdbDense(detail::createCapsuleVolumeVdb(a, b, radius, voxelSize, halfWidth));
}

Volume3d Volume3d::taperedCapsule(Point3d p0, Point3d p1, double r0, double r1, double voxelSize, double halfWidth) {
    const double a[3]{p0.x, p0.y, p0.z};
    const double b[3]{p1.x, p1.y, p1.z};
    return fromVdbDense(detail::createTaperedCapsuleVolumeVdb(a, b, r0, r1, voxelSize, halfWidth));
}

Volume3d Volume3d::grid(std::uint32_t w, std::uint32_t h, std::uint32_t d,
                        Point3d minPt, Point3d maxPt, VolumeFieldKind kind,
                        std::vector<float> density, std::vector<float> temperature, std::vector<float> flame) {
    if (w == 0U || h == 0U || d == 0U) {
        throw std::invalid_argument("Volume3d::grid: dimensions must be positive");
    }
    if (!std::isfinite(minPt.x) || !std::isfinite(minPt.y) || !std::isfinite(minPt.z) ||
        !std::isfinite(maxPt.x) || !std::isfinite(maxPt.y) || !std::isfinite(maxPt.z)) {
        throw std::invalid_argument("Volume3d::grid: bounds must be finite");
    }
    if (!(maxPt.x > minPt.x && maxPt.y > minPt.y && maxPt.z > minPt.z)) {
        throw std::invalid_argument("Volume3d::grid: boundsMax must be strictly greater than boundsMin on all axes");
    }
    const std::size_t total = static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * static_cast<std::size_t>(d);
    if (!density.empty() && density.size() != total) {
        throw std::invalid_argument("Volume3d::grid: density size must equal w * h * d");
    }
    if (!temperature.empty() && temperature.size() != total) {
        throw std::invalid_argument("Volume3d::grid: temperature size must equal w * h * d");
    }
    if (!flame.empty() && flame.size() != total) {
        throw std::invalid_argument("Volume3d::grid: flame size must equal w * h * d");
    }
    Volume3d out;
    auto& p = out.mutableData();
    p.width = w;
    p.height = h;
    p.depth = d;
    p.boundsMin = minPt;
    p.boundsMax = maxPt;
    p.voxelSize = std::min({
        (maxPt.x - minPt.x) / static_cast<double>(w),
        (maxPt.y - minPt.y) / static_cast<double>(h),
        (maxPt.z - minPt.z) / static_cast<double>(d),
    });
    p.fieldKind = kind;
    p.density = std::move(density);
    p.temperature = std::move(temperature);
    p.flame = std::move(flame);
    return out;
}

Volume3d Volume3d::fromRaw(RawVolume3dDesc desc) {
    if (desc.width == 0U || desc.height == 0U || desc.depth == 0U) {
        throw std::invalid_argument("Volume3d::fromRaw: width, height, and depth must be positive");
    }
    if (!std::isfinite(desc.backgroundValue)) {
        throw std::invalid_argument("Volume3d::fromRaw: backgroundValue must be finite");
    }
    const std::size_t total =
        static_cast<std::size_t>(desc.width) * static_cast<std::size_t>(desc.height) * static_cast<std::size_t>(desc.depth);

    std::vector<float> density = std::move(desc.density);
    std::vector<float> temperature = std::move(desc.temperature);
    std::vector<float> flame = std::move(desc.flame);

    if (density.empty()) {
        density.assign(total, desc.backgroundValue);
    } else if (density.size() != total) {
        throw std::invalid_argument("Volume3d::fromRaw: density size must equal width * height * depth");
    }
    if (!temperature.empty() && temperature.size() != total) {
        throw std::invalid_argument("Volume3d::fromRaw: temperature size must equal width * height * depth");
    }
    if (!flame.empty() && flame.size() != total) {
        throw std::invalid_argument("Volume3d::fromRaw: flame size must equal width * height * depth");
    }

    if (!desc.sparseVoxels.empty()) {
        bool hasTemp = !temperature.empty();
        bool hasFlame = !flame.empty();
        for (const auto& v : desc.sparseVoxels) {
            if (v.temperature != 0.0f) hasTemp = true;
            if (v.flame != 0.0f) hasFlame = true;
        }
        if (hasTemp && temperature.empty()) temperature.assign(total, 0.0f);
        if (hasFlame && flame.empty()) flame.assign(total, 0.0f);
        for (const auto& v : desc.sparseVoxels) {
            if (v.x >= desc.width || v.y >= desc.height || v.z >= desc.depth) {
                throw std::invalid_argument("Volume3d::fromRaw: sparse voxel coordinate out of grid bounds");
            }
            const std::size_t idx =
                (static_cast<std::size_t>(v.z) * static_cast<std::size_t>(desc.height) +
                 static_cast<std::size_t>(v.y)) * static_cast<std::size_t>(desc.width) +
                static_cast<std::size_t>(v.x);
            density[idx] = v.density;
            if (hasTemp) temperature[idx] = v.temperature;
            if (hasFlame) flame[idx] = v.flame;
        }
    }

    return Volume3d::grid(desc.width, desc.height, desc.depth,
                          desc.boundsMin, desc.boundsMax, desc.fieldKind,
                          std::move(density), std::move(temperature), std::move(flame));
}

Volume3d Volume3d::fromPoints(const PointCloud3d& cloud, double particleRadius, double voxelSize, double halfWidth) {
    const auto pts = cloud.points();
    std::vector<double> coords;
    coords.reserve(pts.size() * 3U);
    for (const auto& p : pts) {
        coords.push_back(p.x);
        coords.push_back(p.y);
        coords.push_back(p.z);
    }
    return fromVdbDense(detail::pointsToVolumeVdb(coords.data(), pts.size(), particleRadius, voxelSize, halfWidth), cloud.art());
}

Volume3d Volume3d::fromMesh(const Mesh3d& mesh, double voxelSize, VolumeFieldKind kind, double exteriorBand, double interiorBand) {
    const auto pos = mesh.positions();
    const auto vdbKind = kind == VolumeFieldKind::LevelSet ? detail::VdbFieldKind::LevelSet : detail::VdbFieldKind::Fog;
    auto v = fromVdbDense(detail::meshToVolumeVdb(
        pos.data(), pos.size() / 3U, mesh.indices().data(), mesh.triangleCount(),
        voxelSize, vdbKind, exteriorBand, interiorBand), mesh.art());
    return v;
}

Volume3d Volume3d::fromBrep(const Brep3d& brep, double voxelSize, VolumeFieldKind kind, double exteriorBand, double interiorBand) {
    return brep.toVolume(voxelSize, kind, exteriorBand, interiorBand);
}

Volume3d Volume3d::fromVdb(std::string_view filePath, std::string_view gridName) {
    const std::string fp(filePath);
    const std::string gn(gridName);
    return fromVdbDense(detail::importVdbFile(fp.c_str(), gn.c_str()));
}

namespace {

float sampleVolumeTrilinear(const Volume3d& vol, Point3d worldPos, float fallback) noexcept {
    const std::uint32_t w = vol.width();
    const std::uint32_t h = vol.height();
    const std::uint32_t d = vol.depth();
    const auto& data = vol.density();
    if (w == 0U || h == 0U || d == 0U || data.size() != static_cast<std::size_t>(w) * h * d) {
        return fallback;
    }
    const Point3d bMin = vol.boundsMin();
    const Point3d bMax = vol.boundsMax();
    const double dx = (bMax.x - bMin.x) / static_cast<double>(w);
    const double dy = (bMax.y - bMin.y) / static_cast<double>(h);
    const double dz = (bMax.z - bMin.z) / static_cast<double>(d);
    if (!(dx > 0.0 && dy > 0.0 && dz > 0.0)) return fallback;

    const double fx = (worldPos.x - bMin.x) / dx - 0.5;
    const double fy = (worldPos.y - bMin.y) / dy - 0.5;
    const double fz = (worldPos.z - bMin.z) / dz - 0.5;
    if (fx < -0.5 || fx > static_cast<double>(w) - 0.5 ||
        fy < -0.5 || fy > static_cast<double>(h) - 0.5 ||
        fz < -0.5 || fz > static_cast<double>(d) - 0.5) {
        return fallback;
    }
    const double cx = std::clamp(fx, 0.0, static_cast<double>(w - 1U));
    const double cy = std::clamp(fy, 0.0, static_cast<double>(h - 1U));
    const double cz = std::clamp(fz, 0.0, static_cast<double>(d - 1U));
    const auto x0 = static_cast<std::uint32_t>(std::floor(cx));
    const auto y0 = static_cast<std::uint32_t>(std::floor(cy));
    const auto z0 = static_cast<std::uint32_t>(std::floor(cz));
    const std::uint32_t x1 = std::min(x0 + 1U, w - 1U);
    const std::uint32_t y1 = std::min(y0 + 1U, h - 1U);
    const std::uint32_t z1 = std::min(z0 + 1U, d - 1U);
    const float tx = static_cast<float>(cx - static_cast<double>(x0));
    const float ty = static_cast<float>(cy - static_cast<double>(y0));
    const float tz = static_cast<float>(cz - static_cast<double>(z0));

    auto at = [&](std::uint32_t ix, std::uint32_t iy, std::uint32_t iz) -> float {
        return data[(static_cast<std::size_t>(iz) * h + iy) * w + ix];
    };
    const float c00 = at(x0, y0, z0) * (1.0F - tx) + at(x1, y0, z0) * tx;
    const float c10 = at(x0, y1, z0) * (1.0F - tx) + at(x1, y1, z0) * tx;
    const float c01 = at(x0, y0, z1) * (1.0F - tx) + at(x1, y0, z1) * tx;
    const float c11 = at(x0, y1, z1) * (1.0F - tx) + at(x1, y1, z1) * tx;
    const float c0 = c00 * (1.0F - ty) + c10 * ty;
    const float c1 = c01 * (1.0F - ty) + c11 * ty;
    return c0 * (1.0F - tz) + c1 * tz;
}

void applyVolumeSelectorBlend(Volume3d& dst, const Volume3d& orig, const VolumeRegionSelector& sel) {
    if (!sel || dst.empty() || orig.empty()) {
        return;
    }
    const std::uint32_t w = dst.width();
    const std::uint32_t h = dst.height();
    const std::uint32_t d = dst.depth();
    const Point3d bMin = dst.boundsMin();
    const Point3d bMax = dst.boundsMax();
    const double dx = (bMax.x - bMin.x) / static_cast<double>(w);
    const double dy = (bMax.y - bMin.y) / static_cast<double>(h);
    const double dz = (bMax.z - bMin.z) / static_cast<double>(d);
    const bool sameGrid = (w == orig.width() && h == orig.height() && d == orig.depth() &&
                           std::abs(bMin.x - orig.boundsMin().x) <= 1e-9 &&
                           std::abs(bMin.y - orig.boundsMin().y) <= 1e-9 &&
                           std::abs(bMin.z - orig.boundsMin().z) <= 1e-9 &&
                           std::abs(bMax.x - orig.boundsMax().x) <= 1e-9 &&
                           std::abs(bMax.y - orig.boundsMax().y) <= 1e-9 &&
                           std::abs(bMax.z - orig.boundsMax().z) <= 1e-9);
    const float origBg = (orig.fieldKind() == VolumeFieldKind::LevelSet)
        ? static_cast<float>(3.0 * std::max(1e-5, orig.voxelSize()))
        : 0.0F;
    bool selected=false;
    std::vector<float> blended = dst.density();
    const auto& srcDen = orig.density();
    const auto& temp = sameGrid ? orig.temperature() : dst.temperature();
    const auto& fl = sameGrid ? orig.flame() : dst.flame();
    for (std::uint32_t iz = 0; iz < d; ++iz) {
        for (std::uint32_t iy = 0; iy < h; ++iy) {
            for (std::uint32_t ix = 0; ix < w; ++ix) {
                const std::size_t idx = (static_cast<std::size_t>(iz) * h + iy) * w + ix;
                const Point3d wp{
                    bMin.x + (static_cast<double>(ix) + 0.5) * dx,
                    bMin.y + (static_cast<double>(iy) + 0.5) * dy,
                    bMin.z + (static_cast<double>(iz) + 0.5) * dz,
                };
                const float origVal = sameGrid ? srcDen[idx] : sampleVolumeTrilinear(orig, wp, origBg);
                const VolumeVoxelSample sample{
                    .ix = ix, .iy = iy, .iz = iz,
                    .worldPos = wp,
                    .density = origVal,
                    .temperature = idx < temp.size() ? temp[idx] : 0.0F,
                    .flame = idx < fl.size() ? fl[idx] : 0.0F,
                };
                const float wt = static_cast<float>(sel.eval(sample));
                selected |= wt>0;
                blended[idx] = origVal * (1.0F - wt) + blended[idx] * wt;
            }
        }
    }
    if (!selected) { dst=orig; return; }
    dst = Volume3d::grid(w, h, d, bMin, bMax, dst.fieldKind(), std::move(blended), temp, fl);
}

} // namespace

void Volume3d::applyTransformImpl(Point3d delta, Point3d eulerDeg, Point3d scale) {
    if (eulerDeg.x==0 && eulerDeg.y==0 && eulerDeg.z==0 &&
        scale.x==1 && scale.y==1 && scale.z==1) {
        // Translation changes the transform only. A round trip through a
        // world-aligned resampler would blur the field and resize its domain.
        const auto move=[&](Point3d p){return Point3d{p.x+delta.x,p.y+delta.y,p.z+delta.z};};
        const auto lo=move(boundsMin()), hi=move(boundsMax());
        if (!std::isfinite(lo.x) || !std::isfinite(lo.y) || !std::isfinite(lo.z) ||
            !std::isfinite(hi.x) || !std::isfinite(hi.y) || !std::isfinite(hi.z) ||
            (!empty() && !(hi.x>lo.x && hi.y>lo.y && hi.z>lo.z)))
            throw std::invalid_argument("Volume3d: unrepresentable translated bounds");
        if (empty()) return;
        auto& data=mutableData();
        data.boundsMin=lo;
        data.boundsMax=hi;
        return;
    }
    const double t[3]{delta.x, delta.y, delta.z};
    const double r[3]{eulerDeg.x, eulerDeg.y, eulerDeg.z};
    const double s[3]{scale.x, scale.y, scale.z};
    data_ = fromVdbDense(detail::transformVolumeVdb(toVdbDense(*this), t, r, s)).data_;
}

void Volume3d::applyOffsetImpl(double offsetWorld, VolumeRegionSelector sel) {
    Volume3d next = fromVdbDense(detail::offsetVolumeVdb(toVdbDense(*this), offsetWorld, static_cast<bool>(sel)));
    if (sel) {
        applyVolumeSelectorBlend(next, *this, sel);
    }
    data_ = std::move(next.data_);
}

void Volume3d::applyFilterImpl(VolumeFilterKind kind, int iterations, int width, VolumeRegionSelector sel) {
    Volume3d next = fromVdbDense(detail::filterVolumeVdb(toVdbDense(*this), static_cast<int>(kind), iterations, width, static_cast<bool>(sel)));
    if (sel) {
        applyVolumeSelectorBlend(next, *this, sel);
    }
    data_ = std::move(next.data_);
}

void Volume3d::applySmoothImpl(int iterations, int filterWidth, VolumeRegionSelector sel) {
    Volume3d next = fromVdbDense(detail::smoothVolumeVdb(toVdbDense(*this), iterations, filterWidth, static_cast<bool>(sel)));
    if (sel) {
        applyVolumeSelectorBlend(next, *this, sel);
    }
    data_ = std::move(next.data_);
}

void Volume3d::applyRebuildLevelSetImpl(double isovalue, double halfWidth) {
    data_ = fromVdbDense(detail::rebuildLevelSetVolumeVdb(toVdbDense(*this), isovalue, halfWidth)).data_;
}

void Volume3d::applyMorphToImpl(const Volume3d& target, double t) {
    auto result=detail::morphVolumeVdb(toVdbDense(*this),toVdbDense(target),t);
    if (result.density.empty()) data_.reset();
    else data_=fromVdbDense(std::move(result)).data_;
}

void Volume3d::applySculptFieldImpl(VolumeRegionSelector sel, std::function<float(const VolumeVoxelSample&)> fn) {
    if (!fn || empty()) return;
    auto& p = mutableData();
    const double dx = (p.boundsMax.x - p.boundsMin.x) / static_cast<double>(p.width);
    const double dy = (p.boundsMax.y - p.boundsMin.y) / static_cast<double>(p.height);
    const double dz = (p.boundsMax.z - p.boundsMin.z) / static_cast<double>(p.depth);
    for (std::uint32_t iz = 0; iz < p.depth; ++iz) {
        for (std::uint32_t iy = 0; iy < p.height; ++iy) {
            for (std::uint32_t ix = 0; ix < p.width; ++ix) {
                const std::size_t idx = (static_cast<std::size_t>(iz) * p.height + iy) * p.width + ix;
                const VolumeVoxelSample sample{
                    .ix = ix, .iy = iy, .iz = iz,
                    .worldPos = {
                        p.boundsMin.x + (static_cast<double>(ix) + 0.5) * dx,
                        p.boundsMin.y + (static_cast<double>(iy) + 0.5) * dy,
                        p.boundsMin.z + (static_cast<double>(iz) + 0.5) * dz,
                    },
                    .density = p.density[idx],
                    .temperature = idx < p.temperature.size() ? p.temperature[idx] : 0.0F,
                    .flame = idx < p.flame.size() ? p.flame[idx] : 0.0F,
                };
                const float wt = std::clamp(static_cast<float>(sel.eval(sample)), 0.0F, 1.0F);
                if (wt <= 0.0F) continue;
                const float target = fn(sample);
                if (!std::isfinite(target)) continue;
                p.density[idx] = p.density[idx] * (1.0F - wt) + target * wt;
            }
        }
    }
}

void Volume3d::applyResampleImpl(double newVoxelSize) {
    data_ = fromVdbDense(detail::resampleVolumeVdb(toVdbDense(*this), newVoxelSize)).data_;
}

void Volume3d::applySdfToFogImpl(double cutoffDistance) {
    data_ = fromVdbDense(detail::sdfToFogVolumeVdb(toVdbDense(*this), cutoffDistance)).data_;
}

void Volume3d::applyBooleanImpl(const Volume3d& other, BooleanOperation op) {
    const int opCode = static_cast<int>(op);
    auto result=detail::booleanVolumeVdb(toVdbDense(*this),toVdbDense(other),opCode);
    if (result.density.empty()) data_.reset();
    else data_=fromVdbDense(std::move(result)).data_;
}

void Volume3d::applyCompositeImpl(const Volume3d& other, VolumeCompositeOp op) {
    data_ = fromVdbDense(detail::compositeVolumeVdb(toVdbDense(*this), toVdbDense(other), static_cast<int>(op))).data_;
}

void Volume3d::applyClipBoxImpl(Point3d minPt, Point3d maxPt) {
    if (empty()) return;
    const double lo[3]{minPt.x, minPt.y, minPt.z};
    const double hi[3]{maxPt.x, maxPt.y, maxPt.z};
    auto result=detail::clipBoxVolumeVdb(toVdbDense(*this), lo, hi);
    if (result.density.empty()) data_.reset();
    else data_=fromVdbDense(std::move(result)).data_;
}

void Volume3d::applyClipByImpl(const Volume3d& maskVolume, bool invert) {
    if (empty()) return;
    if (maskVolume.empty()) {
        if (!invert) data_.reset();
        return;
    }
    auto result=detail::clipMaskVolumeVdb(toVdbDense(*this), toVdbDense(maskVolume), invert);
    if (result.density.empty()) data_.reset();
    else data_=fromVdbDense(std::move(result)).data_;
}

void Volume3d::applyDifferentialFieldImpl(int diffKind) {
    data_ = fromVdbDense(detail::differentialFieldVolumeVdb(toVdbDense(*this), diffKind)).data_;
}

VolumeMetrics3d Volume3d::measure() const {
    if (empty()) return {};
    const auto m = detail::measureLevelSetVolumeVdb(toVdbDense(*this));
    return VolumeMetrics3d{
        .volume = m.volume,
        .surfaceArea = m.surfaceArea,
        .averageMeanCurvature = m.averageMeanCurvature,
        .eulerCharacteristic = m.eulerCharacteristic,
        .genus = m.genus,
    };
}

void Volume3d::exportVdb(std::string_view filePath, std::string_view gridName) const {
    const std::string fp(filePath);
    const std::string gn(gridName);
    detail::exportVdbFile(toVdbDense(*this), fp.c_str(), gn.c_str());
}

Mesh3d Volume3d::toMesh(double isovalue, double adaptivity) const {
    if (empty()) return {};
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    detail::volumeToMeshVdb(toVdbDense(*this), isovalue, adaptivity, pos, idx);
    auto m = Mesh3d::fromRaw(std::move(pos), std::move(idx));
    if (art_.materialId != 0) m = std::move(m).withMaterial(art_.materialId);
    if (art_.vectorArtId != 0) m = std::move(m).withVectorArt(art_.vectorArtId);
    if (art_.customShaderArtId != 0) m = std::move(m).withCustomShader(art_.customShaderArtId);
    return m;
}


} // namespace stucanvas::modeling
