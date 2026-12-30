module;

#include "modeling_kernels.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

module stucanvas.storm.bridge;

import stucanvas.art;
import stucanvas.modeling;

import stucanvas.storm;

namespace stucanvas::storm {

Shape3DDesc makeShapeFromMesh(const stucanvas::modeling::Mesh3d& mesh,
                              Shape3DKind kind,
                              double convexRadiusMeters) {
    Shape3DDesc shape{};
    shape.kind = kind;
    shape.meshPositions = mesh.positions();
    if (kind == Shape3DKind::TriangleMesh) {
        shape.meshIndices = mesh.indices();
    }
    shape.convexRadius = convexRadiusMeters;
    return shape;
}

Shape3DDesc makeShapeFromBrep(const stucanvas::modeling::Brep3d& brep,
                              Shape3DKind kind,
                              double deflectionMeters,
                              double convexRadiusMeters) {
    return makeShapeFromMesh(brep.tessellate(deflectionMeters), kind, convexRadiusMeters);
}

RigidBody3DDesc makeRigidBodyFromMesh(const stucanvas::modeling::Mesh3d& mesh,
                                      BodyMotionType motionType,
                                      Shape3DKind kind,
                                      std::array<double, 3> positionMeters,
                                      double massKg,
                                      double friction,
                                      double restitution) {
    RigidBody3DDesc desc{};
    desc.motionType = motionType;
    desc.shape = makeShapeFromMesh(mesh, kind);
    desc.position = positionMeters;
    desc.massKg = massKg;
    desc.friction = friction;
    desc.restitution = restitution;
    return desc;
}

SoftBody3DDesc makeSoftBodyFromMesh(const stucanvas::modeling::Mesh3d& mesh,
                                    std::array<double, 3> positionMeters,
                                    std::vector<double> vertexInvMasses,
                                    double compliance,
                                    double bendCompliance) {
    SoftBody3DDesc desc{};
    desc.meshPositions = mesh.positions();
    desc.meshIndices = mesh.indices();
    desc.vertexInvMasses = std::move(vertexInvMasses);
    desc.position = positionMeters;
    desc.compliance = compliance;
    desc.bendCompliance = bendCompliance;
    return desc;
}

stucanvas::modeling::Mat4d bodyStateToMat4d(const BodyState3D& state) noexcept {
    // BodyState3D::matrixCols is column-major; stucanvas::modeling::Mat4d is row-major.
    const auto& colsColMajor = state.matrixCols;
    stucanvas::modeling::Mat4d matRowMajor{};
    matRowMajor.rows = {
        colsColMajor[0], colsColMajor[4], colsColMajor[8],  colsColMajor[12],
        colsColMajor[1], colsColMajor[5], colsColMajor[9],  colsColMajor[13],
        colsColMajor[2], colsColMajor[6], colsColMajor[10], colsColMajor[14],
        colsColMajor[3], colsColMajor[7], colsColMajor[11], colsColMajor[15],
    };
    return matRowMajor;
}

stucanvas::modeling::Mesh3d applyBodyState(stucanvas::modeling::Mesh3d mesh,
                                           const BodyState3D& state) {
    return std::move(mesh).transform(bodyStateToMat4d(state));
}

stucanvas::modeling::Mesh3d meshFromSoftBodyState(const SoftBodyState3D& state) {
    return stucanvas::modeling::Mesh3d::fromRaw(state.vertexPositions, state.indices);
}

stucanvas::modeling::Volume3d volumeFromFluidGrid(const FluidVoxelGrid& grid,
                                                  stucanvas::modeling::VolumeFieldKind kind) {
    return stucanvas::modeling::Volume3d::grid(
        grid.width,
        grid.height,
        grid.depth,
        {.x = grid.boundsMin[0], .y = grid.boundsMin[1], .z = grid.boundsMin[2]},
        {.x = grid.boundsMax[0], .y = grid.boundsMax[1], .z = grid.boundsMax[2]},
        kind,
        grid.smoke,
        grid.temperature,
        grid.burn);
}


namespace {

std::array<float, 4> sampleStressColormap(double t, FieldColormap cmap) noexcept {
    const float u = static_cast<float>(std::clamp(t, 0.0, 1.0));
    if (cmap == FieldColormap::Plasma) {
        const float r = std::clamp(0.08f + 1.45f * u, 0.0f, 1.0f);
        const float g = std::clamp(0.05f + 0.95f * std::pow(u, 1.5f), 0.0f, 1.0f);
        const float b = std::clamp(0.62f + 0.38f * std::sin(3.14159265f * u) - 0.60f * u * u, 0.0f, 1.0f);
        return {r, g, b, 1.0f};
    }
    // Vivid ANSYS/Abaqus engineering rainbow: deep blue -> cyan -> green -> yellow -> orange -> red
    struct Stop { float t; float r; float g; float b; };
    static constexpr Stop kStops[6] = {
        {0.00f, 0.06f, 0.22f, 0.88f}, // blue
        {0.22f, 0.04f, 0.72f, 0.96f}, // cyan
        {0.46f, 0.12f, 0.88f, 0.34f}, // green
        {0.70f, 0.98f, 0.90f, 0.10f}, // yellow
        {0.86f, 1.00f, 0.48f, 0.05f}, // orange
        {1.00f, 0.96f, 0.08f, 0.08f}, // red
    };
    for (int i = 0; i < 5; ++i) {
        if (u <= kStops[i + 1].t) {
            const float f = (u - kStops[i].t) / std::max(1e-6f, kStops[i + 1].t - kStops[i].t);
            return {
                kStops[i].r + (kStops[i + 1].r - kStops[i].r) * f,
                kStops[i].g + (kStops[i + 1].g - kStops[i].g) * f,
                kStops[i].b + (kStops[i + 1].b - kStops[i].b) * f,
                1.0f,
            };
        }
    }
    return {0.96f, 0.08f, 0.08f, 1.0f};
}

} // namespace

TetMesh3D tetMeshFromMesh(const stucanvas::modeling::Mesh3d& mesh,
                          double cellSizeMeters,
                          double facetSizeMeters) {
    const auto pos = mesh.positions();
    const auto& idx = mesh.indices();
    if (pos.size() < 12U || idx.size() < 12U) {
        throw std::invalid_argument("storm::tetMeshFromMesh: surface mesh is empty or invalid");
    }
    ScTetMeshBuffer buf{};
    const int rc = sc_cgal_tetmesh_from_surface(
        pos.data(), pos.size() / 3U, idx.data(), idx.size() / 3U,
        cellSizeMeters, facetSizeMeters, &buf);
    if (rc != 0) {
        sc_cgal_release_tetmesh(&buf);
        throw std::runtime_error(std::string("storm::tetMeshFromMesh: ") + sc_geometry_last_error());
    }
    TetMesh3D out{};
    out.nodePositionsXyz.assign(buf.node_positions_xyz, buf.node_positions_xyz + buf.node_count * 3U);
    out.tetIndices.assign(buf.tet_indices, buf.tet_indices + buf.tet_count * 4U);
    out.surfaceTriIndices.assign(buf.surface_tri_indices, buf.surface_tri_indices + buf.surface_tri_count * 3U);
    sc_cgal_release_tetmesh(&buf);
    return out;
}

TetMesh3D tetMeshFromBrep(const stucanvas::modeling::Brep3d& brep,
                          double cellSizeMeters,
                          double surfaceDeflectionMeters) {
    return tetMeshFromMesh(brep.tessellate(surfaceDeflectionMeters), cellSizeMeters, cellSizeMeters);
}

stucanvas::modeling::Mesh3d deformedMeshFromFea(const FeaResult3D& result, double deformationScale) {
    return stucanvas::modeling::Mesh3d::fromRaw(
        result.deformedPositionsXyz(deformationScale),
        result.surfaceTriIndices);
}

StressFieldColorData stressFieldColors(const FeaResult3D& result, FieldColormap colormap) {
    StressFieldColorData out{};
    const std::size_t nNodes = result.nodeCount();
    out.nodeCount = nNodes;
    out.maxVonMisesPa = result.maxVonMisesPa;
    if (nNodes == 0U) return out;
    double minVm = result.maxVonMisesPa;
    const double maxVm = std::max(1e-6, result.maxVonMisesPa);
    out.nodeColorsRgba.resize(nNodes);
    for (std::size_t i = 0; i < nNodes; ++i) {
        const double vm = (i < result.vonMisesPa.size()) ? result.vonMisesPa[i] : 0.0;
        minVm = std::min(minVm, vm);
        out.nodeColorsRgba[i] = sampleStressColormap(vm / maxVm, colormap);
    }
    out.minVonMisesPa = minVm;
    return out;
}

stucanvas::modeling::Mesh3d stressColoredMeshFromFea(const FeaResult3D& result,
                                                     double deformationScale,
                                                     FieldColormap colormap) {
    const auto deformed = result.deformedPositionsXyz(deformationScale);
    const StressFieldColorData colors = stressFieldColors(result, colormap);
    std::vector<float> vCols;
    vCols.reserve(colors.nodeCount * 4U);
    for (const auto& c : colors.nodeColorsRgba) {
        vCols.insert(vCols.end(), {c[0], c[1], c[2], c[3]});
    }
    return stucanvas::modeling::Mesh3d::fromRaw(deformed, result.surfaceTriIndices)
        .withVertexColors(std::move(vCols));
}

namespace {

[[nodiscard]] std::array<float, 4> cfdTurboColor(float t) noexcept {
    t = std::clamp(t, 0.0f, 1.0f);
    // Smooth ANSYS/Turbo 5-stop ramp: deep navy -> cyan -> emerald -> amber -> crimson
    constexpr std::array<std::array<float, 3>, 5> stops = {{
        {0.07f, 0.14f, 0.42f},
        {0.04f, 0.68f, 0.92f},
        {0.18f, 0.86f, 0.42f},
        {0.98f, 0.84f, 0.14f},
        {0.94f, 0.15f, 0.12f},
    }};
    const float scaled = t * 4.0f;
    const std::size_t idx = std::min<std::size_t>(static_cast<std::size_t>(scaled), 3U);
    const float f = scaled - static_cast<float>(idx);
    const auto& a = stops[idx];
    const auto& b = stops[idx + 1U];
    return {a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f, 1.0f};
}

[[nodiscard]] std::array<float, 4> cfdDivergingColor(float s) noexcept {
    // s in [-1, 1]: -1 = electric cyan-blue, 0 = dark slate, +1 = fiery orange-red
    s = std::clamp(s, -1.0f, 1.0f);
    constexpr std::array<float, 3> mid = {0.07f, 0.10f, 0.16f};
    if (s >= 0.0f) {
        if (s < 0.5f) {
            const float f = s * 2.0f;
            return {mid[0] + (0.88f - mid[0]) * f,
                    mid[1] + (0.24f - mid[1]) * f,
                    mid[2] + (0.14f - mid[2]) * f, 1.0f};
        }
        const float f = (s - 0.5f) * 2.0f;
        return {0.88f + (1.00f - 0.88f) * f,
                0.24f + (0.86f - 0.24f) * f,
                0.14f + (0.36f - 0.14f) * f, 1.0f};
    }
    const float u = -s;
    if (u < 0.5f) {
        const float f = u * 2.0f;
        return {mid[0] + (0.10f - mid[0]) * f,
                mid[1] + (0.48f - mid[1]) * f,
                mid[2] + (0.94f - mid[2]) * f, 1.0f};
    }
    const float f = (u - 0.5f) * 2.0f;
    return {0.10f + (0.48f - 0.10f) * f,
            0.48f + (0.94f - 0.48f) * f,
            0.94f + (1.00f - 0.94f) * f, 1.0f};
}

[[nodiscard]] std::array<float, 4> cfdPlasmaColor(float t) noexcept {
    t = std::clamp(t, 0.0f, 1.0f);
    constexpr std::array<std::array<float, 3>, 4> stops = {{
        {0.05f, 0.03f, 0.53f},
        {0.62f, 0.10f, 0.61f},
        {0.93f, 0.47f, 0.33f},
        {0.94f, 0.97f, 0.13f},
    }};
    const float scaled = t * 3.0f;
    const std::size_t idx = std::min<std::size_t>(static_cast<std::size_t>(scaled), 2U);
    const float f = scaled - static_cast<float>(idx);
    const auto& a = stops[idx];
    const auto& b = stops[idx + 1U];
    return {a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f, 1.0f};
}

[[nodiscard]] std::array<float, 4> cfdBlackbodyColor(float t) noexcept {
    // Inferno / Thermal Blackbody ramp: dark indigo -> crimson -> fiery orange -> incandescent white-yellow
    t = std::clamp(t, 0.0f, 1.0f);
    constexpr std::array<std::array<float, 3>, 5> stops = {{
        {0.04f, 0.05f, 0.14f},
        {0.52f, 0.08f, 0.34f},
        {0.92f, 0.24f, 0.08f},
        {0.99f, 0.72f, 0.12f},
        {1.00f, 0.98f, 0.82f},
    }};
    const float scaled = t * 4.0f;
    const std::size_t idx = std::min<std::size_t>(static_cast<std::size_t>(scaled), 3U);
    const float f = scaled - static_cast<float>(idx);
    const auto& a = stops[idx];
    const auto& b = stops[idx + 1U];
    return {a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f, 1.0f};
}

} // namespace

VelocityFieldColorData velocityFieldColors(const VelocityField2D& field, VelocityFieldVizMode mode) {
    VelocityFieldColorData out{};
    out.nx = field.nx;
    out.ny = field.ny;
    out.dxMeters = field.dxMeters;
    if (field.nx == 0U || field.ny == 0U) {
        return out;
    }
    const std::size_t n = static_cast<std::size_t>(field.nx) * static_cast<std::size_t>(field.ny);
    const bool hasSolid = (field.solidMask.size() == n);

    std::vector<double> scalar(n, 0.0);
    double minVal = 1e30;
    double maxVal = -1e30;
    double maxAbs = 0.0;

    if (mode == VelocityFieldVizMode::Speed) {
        for (std::size_t i = 0; i < n; ++i) {
            if (hasSolid && field.solidMask[i] != 0U) continue;
            const double u = (i < field.uxMps.size()) ? field.uxMps[i] : 0.0;
            const double v = (i < field.uyMps.size()) ? field.uyMps[i] : 0.0;
            const double spd = std::sqrt(u * u + v * v);
            scalar[i] = spd;
            minVal = std::min(minVal, spd);
            maxVal = std::max(maxVal, spd);
        }
    } else if (mode == VelocityFieldVizMode::Vorticity) {
        VelocityField2D tmp;
        const std::vector<double>* vortPtr = &field.vorticityPerSec;
        if (vortPtr->size() != n) {
            tmp = field;
            tmp.computeVorticity();
            vortPtr = &tmp.vorticityPerSec;
        }
        for (std::size_t i = 0; i < n; ++i) {
            if (hasSolid && field.solidMask[i] != 0U) continue;
            const double w = (*vortPtr)[i];
            scalar[i] = w;
            minVal = std::min(minVal, w);
            maxVal = std::max(maxVal, w);
            maxAbs = std::max(maxAbs, std::abs(w));
        }
    } else if (mode == VelocityFieldVizMode::Pressure) {
        for (std::size_t i = 0; i < n; ++i) {
            if (hasSolid && field.solidMask[i] != 0U) continue;
            const double p = (i < field.pressurePa.size()) ? field.pressurePa[i] : 0.0;
            scalar[i] = p;
            minVal = std::min(minVal, p);
            maxVal = std::max(maxVal, p);
        }
    } else {
        for (std::size_t i = 0; i < n; ++i) {
            if (hasSolid && field.solidMask[i] != 0U) continue;
            const double temp = (i < field.temperatureK.size()) ? field.temperatureK[i] : 300.0;
            scalar[i] = temp;
            minVal = std::min(minVal, temp);
            maxVal = std::max(maxVal, temp);
        }
    }

    if (minVal > maxVal) {
        minVal = 0.0;
        maxVal = 0.0;
    }
    out.minScalar = minVal;
    out.maxScalar = maxVal;
    const double span = (maxVal > minVal + 1e-12) ? (maxVal - minVal) : 1.0;
    const double vortScale = (maxAbs > 1e-12) ? maxAbs : 1.0;

    out.cellColorsRgba.resize(n, {0.18f, 0.21f, 0.28f, 1.0f});
    for (std::size_t i = 0; i < n; ++i) {
        if (hasSolid && field.solidMask[i] != 0U) {
            out.cellColorsRgba[i] = {0.18f, 0.21f, 0.28f, 1.0f};
            continue;
        }
        const double val = scalar[i];
        if (mode == VelocityFieldVizMode::Speed) {
            out.cellColorsRgba[i] = cfdTurboColor(static_cast<float>((val - minVal) / span));
        } else if (mode == VelocityFieldVizMode::Vorticity) {
            const double norm = std::clamp(val / vortScale, -1.0, 1.0);
            const double boosted = std::copysign(std::pow(std::abs(norm), 0.72), norm);
            out.cellColorsRgba[i] = cfdDivergingColor(static_cast<float>(boosted));
        } else if (mode == VelocityFieldVizMode::Pressure) {
            out.cellColorsRgba[i] = cfdPlasmaColor(static_cast<float>((val - minVal) / span));
        } else {
            out.cellColorsRgba[i] = cfdBlackbodyColor(static_cast<float>((val - minVal) / span));
        }
    }
    return out;
}

stucanvas::modeling::Mesh3d meshFromVelocityField(const VelocityField2D& field,
                                                  VelocityFieldVizMode mode,
                                                  double zOffsetMeters) {
    const VelocityFieldColorData colors = velocityFieldColors(field, mode);
    if (colors.nx < 2U || colors.ny < 2U) {
        return stucanvas::modeling::Mesh3d::grid(1.0, 1.0, 1U, 1U);
    }

    const double dx = (field.dxMeters > 0.0) ? field.dxMeters : 0.01;
    const double width = static_cast<double>(colors.nx - 1U) * dx;
    const double height = static_cast<double>(colors.ny - 1U) * dx;
    const std::size_t nVerts = static_cast<std::size_t>(colors.nx) * static_cast<std::size_t>(colors.ny);

    std::vector<double> positions;
    positions.reserve(nVerts * 3U);
    std::vector<float> vCols;
    vCols.reserve(nVerts * 4U);

    for (std::uint32_t j = 0U; j < colors.ny; ++j) {
        const double y = static_cast<double>(j) * dx - 0.5 * height;
        for (std::uint32_t i = 0U; i < colors.nx; ++i) {
            const double x = static_cast<double>(i) * dx - 0.5 * width;
            positions.push_back(x);
            positions.push_back(y);
            positions.push_back(zOffsetMeters);
            const auto& c = colors.cellColorsRgba[static_cast<std::size_t>(j) * colors.nx + i];
            vCols.insert(vCols.end(), {c[0], c[1], c[2], c[3]});
        }
    }

    std::vector<std::uint32_t> indices;
    indices.reserve(static_cast<std::size_t>(colors.nx - 1U) * (colors.ny - 1U) * 6U);
    for (std::uint32_t j = 0U; j + 1U < colors.ny; ++j) {
        for (std::uint32_t i = 0U; i + 1U < colors.nx; ++i) {
            const std::uint32_t v00 = j * colors.nx + i;
            const std::uint32_t v10 = v00 + 1U;
            const std::uint32_t v01 = (j + 1U) * colors.nx + i;
            const std::uint32_t v11 = v01 + 1U;
            indices.insert(indices.end(), {v00, v10, v11, v00, v11, v01});
        }
    }

    return stucanvas::modeling::Mesh3d::fromRaw(std::move(positions), std::move(indices))
        .withVertexColors(std::move(vCols));
}

LiquidColorData liquidFrameColors(const LiquidFrame3D& frame, LiquidVizMode mode) {
    LiquidColorData out{};
    const std::size_t n = frame.particleCount();
    out.particleCount = n;
    if (n == 0U) return out;

    std::vector<double> scalar(n, 0.0);
    double minVal = 1e30;
    double maxVal = -1e30;

    for (std::size_t i = 0; i < n; ++i) {
        double v = 0.0;
        if (mode == LiquidVizMode::Speed) {
            if (i * 3U + 2U < frame.velocitiesXyz.size()) {
                const double vx = frame.velocitiesXyz[i * 3U + 0U];
                const double vy = frame.velocitiesXyz[i * 3U + 1U];
                const double vz = frame.velocitiesXyz[i * 3U + 2U];
                v = std::sqrt(vx * vx + vy * vy + vz * vz);
            }
        } else if (mode == LiquidVizMode::Temperature) {
            v = (i < frame.temperaturesK.size()) ? frame.temperaturesK[i] : 293.15;
        } else if (mode == LiquidVizMode::Density) {
            v = (i < frame.densitiesKgPerM3.size()) ? frame.densitiesKgPerM3[i] : 1000.0;
        } else {
            v = (i < frame.vorticityMag.size()) ? frame.vorticityMag[i] : 0.0;
        }
        scalar[i] = v;
        minVal = std::min(minVal, v);
        maxVal = std::max(maxVal, v);
    }

    out.minScalar = minVal;
    out.maxScalar = maxVal;
    const double span = (maxVal > minVal + 1e-12) ? (maxVal - minVal) : 1.0;

    out.particleColorsRgba.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        const float t = static_cast<float>((scalar[i] - minVal) / span);
        if (mode == LiquidVizMode::Temperature) {
            out.particleColorsRgba[i] = cfdBlackbodyColor(t);
        } else if (mode == LiquidVizMode::Density) {
            out.particleColorsRgba[i] = cfdPlasmaColor(t);
        } else if (mode == LiquidVizMode::Vorticity) {
            out.particleColorsRgba[i] = cfdTurboColor(t);
        } else {
            // Water speed ramp: deep ocean blue -> vivid cyan -> foamy bright white
            constexpr std::array<std::array<float, 3>, 4> waterStops = {{
                {0.05f, 0.24f, 0.62f},
                {0.08f, 0.56f, 0.88f},
                {0.34f, 0.86f, 0.96f},
                {0.92f, 0.98f, 1.00f},
            }};
            const float sc = std::clamp(t, 0.0f, 1.0f) * 3.0f;
            const std::size_t idx = std::min<std::size_t>(static_cast<std::size_t>(sc), 2U);
            const float f = sc - static_cast<float>(idx);
            const auto& a = waterStops[idx];
            const auto& b = waterStops[idx + 1U];
            out.particleColorsRgba[i] = {a[0] + (b[0] - a[0]) * f,
                                         a[1] + (b[1] - a[1]) * f,
                                         a[2] + (b[2] - a[2]) * f, 1.0f};
        }
    }
    return out;
}

stucanvas::modeling::Mesh3d meshFromLiquidFrame(const LiquidFrame3D& frame,
                                                LiquidVizMode mode,
                                                double dropletRadiusMeters) {
    const LiquidColorData colors = liquidFrameColors(frame, mode);
    const std::size_t n = colors.particleCount;
    if (n == 0U) {
        return stucanvas::modeling::Mesh3d::grid(0.1, 0.1, 1U, 1U);
    }

    const double r = std::max(0.005, dropletRadiusMeters);
    constexpr std::array<std::array<double, 3>, 6> octVerts = {{
        { 1.0,  0.0,  0.0},
        {-1.0,  0.0,  0.0},
        { 0.0,  1.0,  0.0},
        { 0.0, -1.0,  0.0},
        { 0.0,  0.0,  1.0},
        { 0.0,  0.0, -1.0},
    }};
    constexpr std::array<std::uint32_t, 24> octIdx = {
        0, 2, 4,  4, 2, 1,  1, 2, 5,  5, 2, 0,
        4, 3, 0,  1, 3, 4,  5, 3, 1,  0, 3, 5,
    };

    std::vector<double> positions;
    positions.reserve(n * 6U * 3U);
    std::vector<float> vCols;
    vCols.reserve(n * 6U * 4U);
    std::vector<std::uint32_t> indices;
    indices.reserve(n * 24U);

    for (std::size_t i = 0; i < n; ++i) {
        const double px = frame.positionsXyz[i * 3U + 0U];
        const double py = frame.positionsXyz[i * 3U + 1U];
        const double pz = frame.positionsXyz[i * 3U + 2U];
        const auto& c = colors.particleColorsRgba[i];
        const std::uint32_t base = static_cast<std::uint32_t>(i * 6U);
        for (const auto& ov : octVerts) {
            positions.push_back(px + ov[0] * r);
            positions.push_back(py + ov[1] * r);
            positions.push_back(pz + ov[2] * r);
            vCols.insert(vCols.end(), {c[0], c[1], c[2], c[3]});
        }
        for (std::uint32_t idx : octIdx) {
            indices.push_back(base + idx);
        }
    }

    return stucanvas::modeling::Mesh3d::fromRaw(std::move(positions), std::move(indices))
        .withVertexColors(std::move(vCols));
}

stucanvas::modeling::Mesh3d skeletonMeshFromCharacterFrame(const CharacterFrame3D& frame,
                                                           const std::vector<std::int32_t>& boneParents,
                                                           double boneRadiusMeters) {
    using namespace stucanvas::modeling;
    const std::size_t nb = frame.boneCount();
    std::vector<Mesh3d> parts;
    parts.reserve(nb * 2U);
    const double r = std::max(0.005, boneRadiusMeters);
    for (std::size_t i = 0; i < nb; ++i) {
        const Point3d p{
            .x = frame.bonePositionsXyz[i * 3U + 0U],
            .y = frame.bonePositionsXyz[i * 3U + 1U],
            .z = frame.bonePositionsXyz[i * 3U + 2U],
        };
        parts.push_back(Mesh3d::sphere(r * 1.45, 10).translate(p));
        if (i < boneParents.size() && boneParents[i] >= 0 &&
            static_cast<std::size_t>(boneParents[i]) < nb) {
            const std::size_t pi = static_cast<std::size_t>(boneParents[i]);
            const Point3d pp{
                .x = frame.bonePositionsXyz[pi * 3U + 0U],
                .y = frame.bonePositionsXyz[pi * 3U + 1U],
                .z = frame.bonePositionsXyz[pi * 3U + 2U],
            };
            const double dx = p.x - pp.x;
            const double dy = p.y - pp.y;
            const double dz = p.z - pp.z;
            if (dx * dx + dy * dy + dz * dz > 1e-6) {
                parts.push_back(Mesh3d::beam(pp, p, r, 8));
            }
        }
    }
    return parts.empty() ? Mesh3d::sphere(0.02, 8) : Mesh3d::merge(parts);
}

stucanvas::modeling::Mesh3d skinnedMeshFromCharacterFrame(const CharacterFrame3D& frame) {
    using namespace stucanvas::modeling;
    return (frame.skinnedPositionsXyz.size() >= 9U && !frame.skinnedTriIndices.empty())
               ? Mesh3d::fromRaw(frame.skinnedPositionsXyz, frame.skinnedTriIndices)
               : Mesh3d::sphere(0.05, 8);
}

stucanvas::modeling::Mesh3d hairMeshFromCharacterFrame(const CharacterFrame3D& frame,
                                                       double strandRadiusMeters) {
    using namespace stucanvas::modeling;
    const std::size_t edgeCount = frame.hairEdgeIndices.size() / 2U;
    const std::size_t nv = frame.hairVertexCount();
    const double r = std::max(1e-5, strandRadiusMeters);
    std::vector<Mesh3d> segs;
    segs.reserve(edgeCount);
    for (std::size_t e = 0; e < edgeCount; ++e) {
        const std::uint32_t i0 = frame.hairEdgeIndices[e * 2U + 0U];
        const std::uint32_t i1 = frame.hairEdgeIndices[e * 2U + 1U];
        if (i0 >= nv || i1 >= nv) continue;
        const Point3d p0{
            .x = frame.hairPositionsXyz[static_cast<std::size_t>(i0) * 3U + 0U],
            .y = frame.hairPositionsXyz[static_cast<std::size_t>(i0) * 3U + 1U],
            .z = frame.hairPositionsXyz[static_cast<std::size_t>(i0) * 3U + 2U],
        };
        const Point3d p1{
            .x = frame.hairPositionsXyz[static_cast<std::size_t>(i1) * 3U + 0U],
            .y = frame.hairPositionsXyz[static_cast<std::size_t>(i1) * 3U + 1U],
            .z = frame.hairPositionsXyz[static_cast<std::size_t>(i1) * 3U + 2U],
        };
        const double dx = p1.x - p0.x;
        const double dy = p1.y - p0.y;
        const double dz = p1.z - p0.z;
        if (dx * dx + dy * dy + dz * dz > 1e-8) {
            segs.push_back(Mesh3d::beam(p0, p1, r, 6));
        }
    }
    return segs.empty() ? Mesh3d::sphere(0.01, 6) : Mesh3d::merge(segs);
}

stucanvas::modeling::Mesh3d vehicleChassisMeshFromFrame(const VehicleFrame3D& frame,
                                                        std::array<double, 3> halfExtentsMeters) {
    using namespace stucanvas::modeling;
    BodyState3D st{};
    st.position = frame.chassisPositionMeters;
    st.rotationQuat = frame.chassisRotationQuat;
    return applyBodyState(
        Mesh3d::box({.x = halfExtentsMeters[0] * 2.0,
                     .y = halfExtentsMeters[1] * 2.0,
                     .z = halfExtentsMeters[2] * 2.0}, true),
        st);
}

stucanvas::modeling::Mesh3d vehicleWheelsMeshFromFrame(const VehicleFrame3D& frame,
                                                       double wheelRadiusMeters,
                                                       double wheelWidthMeters) {
    using namespace stucanvas::modeling;
    std::vector<Mesh3d> wheels;
    wheels.reserve(frame.wheels.size());
    const Mesh3d baseWheel = Mesh3d::cylinder(wheelRadiusMeters, wheelWidthMeters, 16, true)
                                 .rotate({.z = 90.0});
    for (const auto& w : frame.wheels) {
        BodyState3D st{};
        st.position = w.positionMeters;
        st.rotationQuat = w.rotationQuat;
        wheels.push_back(applyBodyState(baseWheel, st));
    }
    return wheels.empty() ? baseWheel : Mesh3d::merge(wheels);
}

} // namespace stucanvas::storm
