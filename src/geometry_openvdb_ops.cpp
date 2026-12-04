#include "geometry_openvdb_ops.h"

#include <openvdb/openvdb.h>
#include <openvdb/tools/Composite.h>
#include <openvdb/tools/Filter.h>
#include <openvdb/tools/GridTransformer.h>
#include <openvdb/tools/LevelSetFilter.h>
#include <openvdb/tools/LevelSetSphere.h>
#include <openvdb/tools/LevelSetUtil.h>
#include <openvdb/tools/MeshToVolume.h>
#include <openvdb/tools/SignedFloodFill.h>
#include <openvdb/tools/VolumeToMesh.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>

namespace stucanvas::geometry::detail {
namespace {

void ensureOpenVdbInitialized() {
    static std::once_flag flag;
    std::call_once(flag, []() { openvdb::initialize(); });
}

openvdb::FloatGrid::Ptr denseToFloatGrid(const VdbDenseVolume& vol) {
    ensureOpenVdbInitialized();
    if (vol.width == 0 || vol.height == 0 || vol.depth == 0) {
        throw std::invalid_argument("OpenVDB: volume dimensions must be positive");
    }
    const std::size_t total =
        static_cast<std::size_t>(vol.width) * vol.height * vol.depth;
    if (vol.density.size() != total) {
        throw std::invalid_argument("OpenVDB: volume density buffer size mismatch");
    }

    const double dx = (vol.boundsMax[0] - vol.boundsMin[0]) / static_cast<double>(vol.width);
    const double dy = (vol.boundsMax[1] - vol.boundsMin[1]) / static_cast<double>(vol.height);
    const double dz = (vol.boundsMax[2] - vol.boundsMin[2]) / static_cast<double>(vol.depth);
    const double vs = std::max(1e-5, std::min({dx, dy, dz}));

    const float background = (vol.kind == VdbFieldKind::LevelSet)
        ? static_cast<float>(3.0 * vs)
        : 0.0f;

    auto grid = openvdb::FloatGrid::create(background);
    grid->setGridClass(vol.kind == VdbFieldKind::LevelSet
                           ? openvdb::GRID_LEVEL_SET
                           : openvdb::GRID_FOG_VOLUME);

    openvdb::Mat4d mat = openvdb::Mat4d::identity();
    mat(0, 0) = dx;
    mat(1, 1) = dy;
    mat(2, 2) = dz;
    mat(3, 0) = vol.boundsMin[0] + 0.5 * dx;
    mat(3, 1) = vol.boundsMin[1] + 0.5 * dy;
    mat(3, 2) = vol.boundsMin[2] + 0.5 * dz;
    grid->setTransform(openvdb::math::Transform::createLinearTransform(mat));

    auto acc = grid->getAccessor();
    for (std::uint32_t z = 0; z < vol.depth; ++z) {
        for (std::uint32_t y = 0; y < vol.height; ++y) {
            for (std::uint32_t x = 0; x < vol.width; ++x) {
                const std::size_t idx =
                    (static_cast<std::size_t>(z) * vol.height + y) * vol.width + x;
                const float v = vol.density[idx];
                if (vol.kind == VdbFieldKind::LevelSet) {
                    if (std::abs(v) < background + static_cast<float>(vs)) {
                        acc.setValue(openvdb::Coord(
                                         static_cast<int>(x),
                                         static_cast<int>(y),
                                         static_cast<int>(z)),
                                     v);
                    }
                } else {
                    if (v > 1e-6f) {
                        acc.setValue(openvdb::Coord(
                                         static_cast<int>(x),
                                         static_cast<int>(y),
                                         static_cast<int>(z)),
                                     v);
                    }
                }
            }
        }
    }
    if (vol.kind == VdbFieldKind::LevelSet) {
        openvdb::tools::signedFloodFill(grid->tree());
    }
    grid->pruneGrid();
    return grid;
}

VdbDenseVolume floatGridToDense(const openvdb::FloatGrid::ConstPtr& grid,
                                VdbFieldKind kind,
                                double fallbackVoxelSize) {
    VdbDenseVolume out{};
    out.kind = kind;
    const openvdb::Vec3d vsVec = grid->voxelSize();
    out.voxelSize = std::max(1e-5, std::min({vsVec.x(), vsVec.y(), vsVec.z()}));
    if (out.voxelSize <= 0.0) {
        out.voxelSize = fallbackVoxelSize;
    }

    const openvdb::CoordBBox bbox = grid->evalActiveVoxelBoundingBox();
    if (bbox.empty()) {
        out.width = 4;
        out.height = 4;
        out.depth = 4;
        out.boundsMin[0] = out.boundsMin[1] = out.boundsMin[2] = -out.voxelSize * 2.0;
        out.boundsMax[0] = out.boundsMax[1] = out.boundsMax[2] = out.voxelSize * 2.0;
        out.density.assign(64, kind == VdbFieldKind::LevelSet ? static_cast<float>(grid->background()) : 0.0f);
        return out;
    }

    // Pad by 1 voxel around active bounding box for clean boundary interpolation.
    const openvdb::Coord minC = bbox.min().offsetBy(-1);
    const openvdb::Coord maxC = bbox.max().offsetBy(1);
    const int nx = std::max(1, maxC.x() - minC.x() + 1);
    const int ny = std::max(1, maxC.y() - minC.y() + 1);
    const int nz = std::max(1, maxC.z() - minC.z() + 1);

    // Clamp max dense dimension to avoid accidental OOM on huge domains.
    constexpr int kMaxDim = 256;
    if (nx <= kMaxDim && ny <= kMaxDim && nz <= kMaxDim) {
        out.width = static_cast<std::uint32_t>(nx);
        out.height = static_cast<std::uint32_t>(ny);
        out.depth = static_cast<std::uint32_t>(nz);

        const openvdb::Vec3d wMin = grid->indexToWorld(openvdb::Vec3d(minC.x() - 0.5, minC.y() - 0.5, minC.z() - 0.5));
        const openvdb::Vec3d wMax = grid->indexToWorld(openvdb::Vec3d(maxC.x() + 0.5, maxC.y() + 0.5, maxC.z() + 0.5));
        out.boundsMin[0] = std::min(wMin.x(), wMax.x());
        out.boundsMin[1] = std::min(wMin.y(), wMax.y());
        out.boundsMin[2] = std::min(wMin.z(), wMax.z());
        out.boundsMax[0] = std::max(wMin.x(), wMax.x());
        out.boundsMax[1] = std::max(wMin.y(), wMax.y());
        out.boundsMax[2] = std::max(wMin.z(), wMax.z());

        const auto unx = static_cast<std::size_t>(nx);
        const auto uny = static_cast<std::size_t>(ny);
        const auto unz = static_cast<std::size_t>(nz);
        out.density.resize(unx * uny * unz);
        auto acc = grid->getConstAccessor();
        for (int z = 0; z < nz; ++z) {
            for (int y = 0; y < ny; ++y) {
                for (int x = 0; x < nx; ++x) {
                    const std::size_t idx =
                        (static_cast<std::size_t>(z) * uny + static_cast<std::size_t>(y)) * unx +
                        static_cast<std::size_t>(x);
                    out.density[idx] = acc.getValue(openvdb::Coord(
                        minC.x() + x, minC.y() + y, minC.z() + z));
                }
            }
        }
    } else {
        const double scale = static_cast<double>(std::max({nx, ny, nz})) / static_cast<double>(kMaxDim);
        const int rx = std::max(1, static_cast<int>(std::ceil(nx / scale)));
        const int ry = std::max(1, static_cast<int>(std::ceil(ny / scale)));
        const int rz = std::max(1, static_cast<int>(std::ceil(nz / scale)));
        out.width = static_cast<std::uint32_t>(rx);
        out.height = static_cast<std::uint32_t>(ry);
        out.depth = static_cast<std::uint32_t>(rz);

        const openvdb::Vec3d wMin = grid->indexToWorld(openvdb::Vec3d(minC.x() - 0.5, minC.y() - 0.5, minC.z() - 0.5));
        const openvdb::Vec3d wMax = grid->indexToWorld(openvdb::Vec3d(maxC.x() + 0.5, maxC.y() + 0.5, maxC.z() + 0.5));
        out.boundsMin[0] = std::min(wMin.x(), wMax.x());
        out.boundsMin[1] = std::min(wMin.y(), wMax.y());
        out.boundsMin[2] = std::min(wMin.z(), wMax.z());
        out.boundsMax[0] = std::max(wMin.x(), wMax.x());
        out.boundsMax[1] = std::max(wMin.y(), wMax.y());
        out.boundsMax[2] = std::max(wMin.z(), wMax.z());

        const auto urx = static_cast<std::size_t>(rx);
        const auto ury = static_cast<std::size_t>(ry);
        const auto urz = static_cast<std::size_t>(rz);
        out.density.resize(urx * ury * urz);
        auto acc = grid->getConstAccessor();
        for (int z = 0; z < rz; ++z) {
            const int sz = minC.z() + std::min(nz - 1, static_cast<int>(std::floor((z + 0.5) * nz / rz)));
            for (int y = 0; y < ry; ++y) {
                const int sy = minC.y() + std::min(ny - 1, static_cast<int>(std::floor((y + 0.5) * ny / ry)));
                for (int x = 0; x < rx; ++x) {
                    const int sx = minC.x() + std::min(nx - 1, static_cast<int>(std::floor((x + 0.5) * nx / rx)));
                    const std::size_t idx =
                        (static_cast<std::size_t>(z) * ury + static_cast<std::size_t>(y)) * urx +
                        static_cast<std::size_t>(x);
                    out.density[idx] = acc.getValue(openvdb::Coord(sx, sy, sz));
                }
            }
        }
    }
    return out;
}

} // namespace

VdbDenseVolume createSphereVolumeVdb(const double center[3],
                                     double radius,
                                     double voxelSize,
                                     double halfWidth) {
    ensureOpenVdbInitialized();
    const float vs = static_cast<float>(std::max(1e-4, voxelSize));
    const float hw = static_cast<float>(std::max(1.5, halfWidth));
    const openvdb::Vec3f c(
        static_cast<float>(center[0]),
        static_cast<float>(center[1]),
        static_cast<float>(center[2]));
    auto grid = openvdb::tools::createLevelSetSphere<openvdb::FloatGrid>(
        static_cast<float>(std::max(1e-4, radius)), c, vs, hw);
    return floatGridToDense(grid, VdbFieldKind::LevelSet, voxelSize);
}

VdbDenseVolume createBoxVolumeVdb(const double boundsMin[3],
                                  const double boundsMax[3],
                                  double voxelSize,
                                  double halfWidth) {
    ensureOpenVdbInitialized();
    const double vs = std::max(1e-4, voxelSize);
    const double hw = std::max(1.5, halfWidth);
    const openvdb::BBoxd bbox(
        openvdb::Vec3d(std::min(boundsMin[0], boundsMax[0]),
                       std::min(boundsMin[1], boundsMax[1]),
                       std::min(boundsMin[2], boundsMax[2])),
        openvdb::Vec3d(std::max(boundsMin[0], boundsMax[0]),
                       std::max(boundsMin[1], boundsMax[1]),
                       std::max(boundsMin[2], boundsMax[2])));
    auto transform = openvdb::math::Transform::createLinearTransform(vs);
    auto grid = openvdb::tools::createLevelSetBox<openvdb::FloatGrid>(bbox, *transform, hw);
    return floatGridToDense(grid, VdbFieldKind::LevelSet, vs);
}

VdbDenseVolume meshToVolumeVdb(const double* xyz,
                               std::size_t vertexCount,
                               const std::uint32_t* indices,
                               std::size_t triangleCount,
                               double voxelSize,
                               VdbFieldKind kind,
                               double exteriorBandWidth,
                               double interiorBandWidth) {
    ensureOpenVdbInitialized();
    if (xyz == nullptr || vertexCount == 0 || indices == nullptr || triangleCount == 0) {
        throw std::invalid_argument("OpenVDB meshToVolume: empty input mesh");
    }
    const double vs = std::max(1e-4, voxelSize);
    auto transform = openvdb::math::Transform::createLinearTransform(vs);

    std::vector<openvdb::Vec3s> points(vertexCount);
    for (std::size_t i = 0; i < vertexCount; ++i) {
        const openvdb::Vec3d idxPt = transform->worldToIndex(openvdb::Vec3d(
            xyz[i * 3 + 0],
            xyz[i * 3 + 1],
            xyz[i * 3 + 2]));
        points[i] = openvdb::Vec3s(
            static_cast<float>(idxPt.x()),
            static_cast<float>(idxPt.y()),
            static_cast<float>(idxPt.z()));
    }
    std::vector<openvdb::Vec3I> triangles(triangleCount);
    for (std::size_t t = 0; t < triangleCount; ++t) {
        triangles[t] = openvdb::Vec3I(
            indices[t * 3 + 0],
            indices[t * 3 + 1],
            indices[t * 3 + 2]);
    }

    openvdb::tools::QuadAndTriangleDataAdapter<openvdb::Vec3s, openvdb::Vec3I> meshAdapter(points, triangles);
    auto grid = openvdb::tools::meshToVolume<openvdb::FloatGrid>(
        meshAdapter,
        *transform,
        static_cast<float>(std::max(1.0, exteriorBandWidth)),
        static_cast<float>(std::max(1.0, interiorBandWidth)));

    if (kind == VdbFieldKind::Fog) {
        openvdb::tools::sdfToFogVolume(*grid);
    }
    return floatGridToDense(grid, kind, vs);
}

void volumeToMeshVdb(const VdbDenseVolume& vol,
                     double isovalue,
                     double adaptivity,
                     std::vector<double>& outXyz,
                     std::vector<std::uint32_t>& outIndices) {
    ensureOpenVdbInitialized();
    auto grid = denseToFloatGrid(vol);
    std::vector<openvdb::Vec3s> points;
    std::vector<openvdb::Vec3I> triangles;
    std::vector<openvdb::Vec4I> quads;
    openvdb::tools::volumeToMesh(*grid, points, triangles, quads, isovalue, adaptivity);

    outXyz.resize(points.size() * 3);
    for (std::size_t i = 0; i < points.size(); ++i) {
        outXyz[i * 3 + 0] = static_cast<double>(points[i].x());
        outXyz[i * 3 + 1] = static_cast<double>(points[i].y());
        outXyz[i * 3 + 2] = static_cast<double>(points[i].z());
    }

    outIndices.clear();
    outIndices.reserve((triangles.size() + quads.size() * 2) * 3);
    // OpenVDB volumeToMesh emits clockwise (inward) winding; flip to CCW outward normals.
    for (const auto& tri : triangles) {
        outIndices.push_back(tri[0]);
        outIndices.push_back(tri[2]);
        outIndices.push_back(tri[1]);
    }
    for (const auto& q : quads) {
        outIndices.push_back(q[0]);
        outIndices.push_back(q[3]);
        outIndices.push_back(q[2]);
        outIndices.push_back(q[0]);
        outIndices.push_back(q[2]);
        outIndices.push_back(q[1]);
    }
}

VdbDenseVolume booleanVolumeVdb(const VdbDenseVolume& a,
                                const VdbDenseVolume& b,
                                int op) {
    ensureOpenVdbInitialized();
    auto gridA = denseToFloatGrid(a);
    auto gridB = denseToFloatGrid(b);
    if (gridB->transform() != gridA->transform()) {
        auto resampledB = openvdb::FloatGrid::create(gridB->background());
        resampledB->setGridClass(gridB->getGridClass());
        resampledB->setTransform(gridA->transformPtr());
        openvdb::tools::resampleToMatch<openvdb::tools::BoxSampler>(*gridB, *resampledB);
        gridB = resampledB;
    }

    openvdb::FloatGrid::Ptr result;
    if (op == 1) {
        result = openvdb::tools::csgDifferenceCopy(*gridA, *gridB);
    } else if (op == 2) {
        result = openvdb::tools::csgIntersectionCopy(*gridA, *gridB);
    } else {
        result = openvdb::tools::csgUnionCopy(*gridA, *gridB);
    }
    return floatGridToDense(result, a.kind, a.voxelSize);
}

VdbDenseVolume offsetVolumeVdb(const VdbDenseVolume& vol, double offsetWorld) {
    ensureOpenVdbInitialized();
    auto grid = denseToFloatGrid(vol);
    if (vol.kind != VdbFieldKind::LevelSet) {
        throw std::invalid_argument("OpenVDB offsetVolume: requires LevelSet volume");
    }
    openvdb::tools::LevelSetFilter<openvdb::FloatGrid> filter(*grid);
    filter.offset(static_cast<float>(offsetWorld));
    return floatGridToDense(grid, vol.kind, vol.voxelSize);
}

VdbDenseVolume smoothVolumeVdb(const VdbDenseVolume& vol, int iterations, int filterWidth) {
    ensureOpenVdbInitialized();
    auto grid = denseToFloatGrid(vol);
    const int iters = std::max(1, iterations);
    const int width = std::max(1, filterWidth);
    if (vol.kind == VdbFieldKind::LevelSet) {
        openvdb::tools::LevelSetFilter<openvdb::FloatGrid> filter(*grid);
        for (int i = 0; i < iters; ++i) {
            filter.gaussian(width);
        }
    } else {
        openvdb::tools::Filter<openvdb::FloatGrid> filter(*grid);
        for (int i = 0; i < iters; ++i) {
            filter.gaussian(width);
        }
    }
    return floatGridToDense(grid, vol.kind, vol.voxelSize);
}

VdbDenseVolume resampleVolumeVdb(const VdbDenseVolume& vol, double newVoxelSize) {
    ensureOpenVdbInitialized();
    const double vs = std::max(1e-4, newVoxelSize);
    auto grid = denseToFloatGrid(vol);
    auto outGrid = openvdb::FloatGrid::create(grid->background());
    outGrid->setGridClass(grid->getGridClass());
    outGrid->setTransform(openvdb::math::Transform::createLinearTransform(vs));
    openvdb::tools::resampleToMatch<openvdb::tools::BoxSampler>(*grid, *outGrid);
    return floatGridToDense(outGrid, vol.kind, vs);
}

VdbDenseVolume sdfToFogVolumeVdb(const VdbDenseVolume& vol, double cutoffDistance) {
    ensureOpenVdbInitialized();
    auto grid = denseToFloatGrid(vol);
    if (vol.kind == VdbFieldKind::LevelSet) {
        if (cutoffDistance > 0.0) {
            openvdb::tools::sdfToFogVolume(*grid, static_cast<float>(cutoffDistance));
        } else {
            openvdb::tools::sdfToFogVolume(*grid);
        }
    }
    return floatGridToDense(grid, VdbFieldKind::Fog, vol.voxelSize);
}

} // namespace stucanvas::geometry::detail
