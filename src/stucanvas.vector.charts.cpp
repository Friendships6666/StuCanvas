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

// ============================================================================
// Vector 3D Charts & Scientific Visualization Factories
// ============================================================================

namespace {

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
