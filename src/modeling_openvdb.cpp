#include "modeling_openvdb.h"

#include <openvdb/openvdb.h>
#include <openvdb/io/File.h>
#include <openvdb/tools/Clip.h>
#include <openvdb/tools/TopologyToLevelSet.h>
#include <openvdb/tools/Composite.h>
#include <openvdb/tools/Filter.h>
#include <openvdb/tools/GridOperators.h>
#include <openvdb/tools/GridTransformer.h>
#include <openvdb/tools/LevelSetFilter.h>
#include <openvdb/tools/LevelSetMeasure.h>
#include <openvdb/tools/LevelSetMorph.h>
#include <openvdb/tools/LevelSetPlatonic.h>
#include <openvdb/tools/LevelSetRebuild.h>
#include <openvdb/tools/LevelSetSphere.h>
#include <openvdb/tools/LevelSetTubes.h>
#include <openvdb/tools/LevelSetUtil.h>
#include <openvdb/tools/MeshToVolume.h>
#include <openvdb/tools/ParticlesToLevelSet.h>
#include <openvdb/tools/SignedFloodFill.h>
#include <openvdb/tools/VolumeToMesh.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <vector>

namespace stucanvas::modeling::detail {
namespace {

void ensureOpenVdbInitialized() {
    static std::once_flag flag;
    std::call_once(flag, []() { openvdb::initialize(); });
}

void requireFinite(double v, const char* msg) {
    if (!std::isfinite(v)) {
        throw std::invalid_argument(msg);
    }
}

void requirePositiveFinite(double v, const char* msg) {
    if (!std::isfinite(v) || !(v > 0.0)) {
        throw std::invalid_argument(msg);
    }
}

void requireFiniteVec3(const double v[3], const char* msg) {
    if (!v || !std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) {
        throw std::invalid_argument(msg);
    }
}

openvdb::FloatGrid::Ptr denseToFloatGrid(const VdbDenseVolume& vol, bool densityOnly=false) {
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
                    // Saturated +/- background is inactive. Activating it makes every
                    // conversion grow the bounding box and breaks sparse CSG.
                    if (std::abs(v) < background) {
                        acc.setValue(openvdb::Coord(
                                         static_cast<int>(x),
                                         static_cast<int>(y),
                                         static_cast<int>(z)),
                                     v);
                    }
                } else {
                    // Sparse support must include hot or emissive cells even at zero density.
                    if (v!=0 || (!densityOnly && ((!vol.temperature.empty() && vol.temperature[idx]!=0) ||
                        (!vol.flame.empty() && vol.flame[idx]!=0)))) {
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
                                double fallbackVoxelSize, const VdbDenseVolume* domain=nullptr) {
    VdbDenseVolume out{};
    out.kind = kind;
    const openvdb::Vec3d vsVec = grid->voxelSize();
    out.voxelSize = std::max(1e-5, std::min({vsVec.x(), vsVec.y(), vsVec.z()}));
    if (out.voxelSize <= 0.0) {
        out.voxelSize = fallbackVoxelSize;
    }

    auto bbox = grid->evalActiveVoxelBoundingBox();
    if (!bbox.empty()) bbox.expand(1);
    // A regional filter still needs the original cells outside its selection.
    // These filters operate in place, so both index spaces are identical.
    if (domain) {
        bbox.expand(openvdb::Coord(0));
        bbox.expand(openvdb::Coord(domain->width-1,domain->height-1,domain->depth-1));
    }
    if (bbox.empty()) {
        out.width = 4;
        out.height = 4;
        out.depth = 4;
        out.boundsMin[0] = out.boundsMin[1] = out.boundsMin[2] = -out.voxelSize * 2.0;
        out.boundsMax[0] = out.boundsMax[1] = out.boundsMax[2] = out.voxelSize * 2.0;
        out.density.assign(64, kind == VdbFieldKind::LevelSet ? static_cast<float>(grid->background()) : 0.0f);
        return out;
    }

    const openvdb::Coord minC = bbox.min();
    const openvdb::Coord maxC = bbox.max();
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

        // Round dimensions up, padding symmetrically instead of stretching each
        // axis independently. LevelSetFilter requires uniform voxel spacing.
        const openvdb::Vec3d center=(minC.asVec3d()+maxC.asVec3d())*0.5;
        const openvdb::Vec3d corner=center-openvdb::Vec3d(rx,ry,rz)*(0.5*scale);
        const auto lo=grid->indexToWorld(corner);
        const auto hi=grid->indexToWorld(center*2.0-corner);
        for (int axis=0;axis<3;++axis) {
            out.boundsMin[axis]=std::min(lo[axis],hi[axis]);
            out.boundsMax[axis]=std::max(lo[axis],hi[axis]);
        }
        out.voxelSize*=scale;

        const auto urx = static_cast<std::size_t>(rx);
        const auto ury = static_cast<std::size_t>(ry);
        const auto urz = static_cast<std::size_t>(rz);
        out.density.resize(urx * ury * urz);
        auto acc = grid->getConstAccessor();
        for (int z = 0; z < rz; ++z) {
            for (int y = 0; y < ry; ++y) {
                for (int x = 0; x < rx; ++x) {
                    const std::size_t idx =
                        (static_cast<std::size_t>(z) * ury + static_cast<std::size_t>(y)) * urx +
                        static_cast<std::size_t>(x);
                    const auto ijk=corner+openvdb::Vec3d(x+0.5,y+0.5,z+0.5)*scale;
                    out.density[idx]=openvdb::tools::BoxSampler::sample(acc,ijk);
                }
            }
        }
    }
    return out;
}

// Expose an existing dense scalar buffer to OpenVDB's trilinear sampler.
// Resample auxiliary fields at the same world-space centers as density,
// including when the output was cropped or capped to the dense size limit.
struct DenseChannel {
    using ValueType=float;
    const VdbDenseVolume& vol;
    const std::vector<float>& data;
    float getValue(const openvdb::Coord& c) const {
        const auto x=static_cast<unsigned>(c.x()), y=static_cast<unsigned>(c.y()), z=static_cast<unsigned>(c.z());
        if (x>=vol.width || y>=vol.height || z>=vol.depth) return 0;
        return data[(static_cast<std::size_t>(z)*vol.height+y)*vol.width+x];
    }
};

VdbDenseVolume withChannels(VdbDenseVolume out,const VdbDenseVolume& src,
                            const openvdb::math::Transform& sourceTransform,
                            const openvdb::FloatGrid* support=nullptr, int op=-1) {
    if (src.temperature.empty() && src.flame.empty()) return out;
    // A field supplied by just one operand passes through, in either order.
    const bool hasTemp=!out.temperature.empty(), hasFlame=!out.flame.empty();
    if (!src.temperature.empty()) out.temperature.resize(out.density.size());
    if (!src.flame.empty()) out.flame.resize(out.density.size());
    const auto combine=[op](bool present,float a,float b) {
        if (!present) return b;
        switch (op) {
            case 0: return a+b;
            case 1: return std::max(a,b);
            case 2: return std::min(a,b);
            case 3: return a*b;
            default: return b;
        }
    };
    const DenseChannel temp{src,src.temperature}, flame{src,src.flame};
    const openvdb::Vec3d step((out.boundsMax[0]-out.boundsMin[0])/out.width,
                              (out.boundsMax[1]-out.boundsMin[1])/out.height,
                              (out.boundsMax[2]-out.boundsMin[2])/out.depth);
    std::size_t i=0;
    for (unsigned z=0;z<out.depth;++z)
        for (unsigned y=0;y<out.height;++y)
            for (unsigned x=0;x<out.width;++x,++i) {
                const openvdb::Vec3d world(
                    out.boundsMin[0]+(x+0.5)*step.x(),out.boundsMin[1]+(y+0.5)*step.y(),
                    out.boundsMin[2]+(z+0.5)*step.z());
                if (support) {
                    const auto c=support->transform().worldToIndexCellCentered(world);
                    if (support->getGridClass()==openvdb::GRID_LEVEL_SET && op<0
                        ? support->tree().getValue(c)>0 : !support->tree().isValueOn(c)) continue;
                }
                const auto ijk=sourceTransform.worldToIndex(world);
                if (!src.temperature.empty()) out.temperature[i]=combine(hasTemp,out.temperature[i],openvdb::tools::BoxSampler::sample(temp,ijk));
                if (!src.flame.empty()) out.flame[i]=combine(hasFlame,out.flame[i],openvdb::tools::BoxSampler::sample(flame,ijk));
            }
    return out;
}

void alignTo(const openvdb::FloatGrid::Ptr& gridA, openvdb::FloatGrid::Ptr& gridB) {
    if (gridB->transform() != gridA->transform()) {
        auto resampledB = openvdb::FloatGrid::create(gridB->background());
        resampledB->setGridClass(gridB->getGridClass());
        resampledB->setTransform(gridA->transformPtr());
        openvdb::tools::resampleToMatch<openvdb::tools::BoxSampler>(*gridB, *resampledB);
        gridB = resampledB;
    }

}

VdbDenseVolume finishClip(const VdbDenseVolume& vol,const openvdb::FloatGrid::Ptr& clipped) {
    if (clipped->empty()) return {};
    return withChannels(floatGridToDense(clipped,vol.kind,vol.voxelSize),vol,
                        clipped->transform(),clipped.get());
}

} // namespace

VdbDenseVolume createSphereVolumeVdb(const double center[3],
                                     double radius,
                                     double voxelSize,
                                     double halfWidth) {
    ensureOpenVdbInitialized();
    requireFiniteVec3(center, "Volume3d::sphere: center must be finite");
    requirePositiveFinite(radius, "Volume3d::sphere: radius must be positive and finite");
    requirePositiveFinite(voxelSize, "Volume3d::sphere: voxelSize must be positive and finite");
    requirePositiveFinite(halfWidth, "Volume3d::sphere: halfWidth must be positive and finite");
    const float vs = static_cast<float>(voxelSize);
    const float hw = static_cast<float>(std::max(1.5, halfWidth));
    const openvdb::Vec3f c(
        static_cast<float>(center[0]),
        static_cast<float>(center[1]),
        static_cast<float>(center[2]));
    auto grid = openvdb::tools::createLevelSetSphere<openvdb::FloatGrid>(
        static_cast<float>(radius), c, vs, hw);
    return floatGridToDense(grid, VdbFieldKind::LevelSet, voxelSize);
}

VdbDenseVolume createBoxVolumeVdb(const double boundsMin[3],
                                  const double boundsMax[3],
                                  double voxelSize,
                                  double halfWidth) {
    ensureOpenVdbInitialized();
    requireFiniteVec3(boundsMin, "Volume3d::box: boundsMin must be finite");
    requireFiniteVec3(boundsMax, "Volume3d::box: boundsMax must be finite");
    requirePositiveFinite(voxelSize, "Volume3d::box: voxelSize must be positive and finite");
    requirePositiveFinite(halfWidth, "Volume3d::box: halfWidth must be positive and finite");
    const double minX = std::min(boundsMin[0], boundsMax[0]);
    const double minY = std::min(boundsMin[1], boundsMax[1]);
    const double minZ = std::min(boundsMin[2], boundsMax[2]);
    const double maxX = std::max(boundsMin[0], boundsMax[0]);
    const double maxY = std::max(boundsMin[1], boundsMax[1]);
    const double maxZ = std::max(boundsMin[2], boundsMax[2]);
    if (!(maxX > minX && maxY > minY && maxZ > minZ)) {
        throw std::invalid_argument("Volume3d::box: bounds must have positive extent on all axes");
    }
    const double vs = voxelSize;
    const double hw = std::max(1.5, halfWidth);
    const openvdb::BBoxd bbox(openvdb::Vec3d(minX, minY, minZ), openvdb::Vec3d(maxX, maxY, maxZ));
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
    requirePositiveFinite(voxelSize, "OpenVDB meshToVolume: voxelSize must be positive and finite");
    requirePositiveFinite(exteriorBandWidth, "OpenVDB meshToVolume: exteriorBandWidth must be positive and finite");
    requirePositiveFinite(interiorBandWidth, "OpenVDB meshToVolume: interiorBandWidth must be positive and finite");
    const double vs = voxelSize;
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
    if (a.kind!=VdbFieldKind::LevelSet || b.kind!=VdbFieldKind::LevelSet)
        throw std::invalid_argument("Volume3d: CSG requires two level sets");
    auto gridA = denseToFloatGrid(a);
    auto gridB = denseToFloatGrid(b);
    alignTo(gridA,gridB);
    openvdb::FloatGrid::Ptr result;
    if (op == 1) {
        result = openvdb::tools::csgDifferenceCopy(*gridA, *gridB);
    } else if (op == 2) {
        result = openvdb::tools::csgIntersectionCopy(*gridA, *gridB);
    } else {
        result = openvdb::tools::csgUnionCopy(*gridA, *gridB);
    }
    if (result->empty()) return {};
    return floatGridToDense(result, a.kind, a.voxelSize);
}

VdbDenseVolume offsetVolumeVdb(const VdbDenseVolume& vol, double offsetWorld, bool preserveDomain) {
    ensureOpenVdbInitialized();
    requireFinite(offsetWorld, "Volume3d::offset: offsetWorld must be finite");
    auto grid = denseToFloatGrid(vol);
    if (vol.kind != VdbFieldKind::LevelSet) {
        throw std::invalid_argument("OpenVDB offsetVolume: requires LevelSet volume");
    }
    openvdb::tools::LevelSetFilter<openvdb::FloatGrid> filter(*grid);
    filter.offset(static_cast<float>(offsetWorld));
    return withChannels(floatGridToDense(grid,vol.kind,vol.voxelSize,preserveDomain ? &vol : nullptr),vol,grid->transform());
}

VdbDenseVolume smoothVolumeVdb(const VdbDenseVolume& vol, int iterations, int filterWidth, bool preserveDomain) {
    ensureOpenVdbInitialized();
    if (iterations < 1 || filterWidth < 1) {
        throw std::invalid_argument("Volume3d::smooth: iterations and filterWidth must be >= 1");
    }
    auto grid = denseToFloatGrid(vol);
    const int iters = iterations;
    const int width = filterWidth;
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
    return withChannels(floatGridToDense(grid,vol.kind,vol.voxelSize,preserveDomain ? &vol : nullptr),vol,grid->transform());
}

VdbDenseVolume resampleVolumeVdb(const VdbDenseVolume& vol, double newVoxelSize) {
    ensureOpenVdbInitialized();
    requirePositiveFinite(newVoxelSize, "Volume3d::resample: newVoxelSize must be positive and finite");
    const double vs = newVoxelSize;
    auto grid = denseToFloatGrid(vol);
    auto outGrid = openvdb::FloatGrid::create(grid->background());
    outGrid->setGridClass(grid->getGridClass());
    outGrid->setTransform(openvdb::math::Transform::createLinearTransform(vs));
    openvdb::tools::resampleToMatch<openvdb::tools::BoxSampler>(*grid, *outGrid);
    return withChannels(floatGridToDense(outGrid, vol.kind, vs),vol,grid->transform());
}

VdbDenseVolume sdfToFogVolumeVdb(const VdbDenseVolume& vol, double cutoffDistance) {
    ensureOpenVdbInitialized();
    if (!std::isfinite(cutoffDistance) || cutoffDistance < 0.0) {
        throw std::invalid_argument("Volume3d::sdfToFog: cutoffDistance must be finite and >= 0");
    }
    auto grid = denseToFloatGrid(vol);
    if (vol.kind == VdbFieldKind::LevelSet) {
        if (cutoffDistance > 0.0) {
            openvdb::tools::sdfToFogVolume(*grid, static_cast<float>(cutoffDistance));
        } else {
            openvdb::tools::sdfToFogVolume(*grid);
        }
    }
    return withChannels(floatGridToDense(grid, VdbFieldKind::Fog, vol.voxelSize),vol,grid->transform());
}

VdbDenseVolume createPlatonicVolumeVdb(int faceCount,
                                       double radius,
                                       const double center[3],
                                       double voxelSize,
                                       double halfWidth) {
    ensureOpenVdbInitialized();
    if (faceCount != 4 && faceCount != 6 && faceCount != 8 && faceCount != 12 && faceCount != 20) {
        throw std::invalid_argument("Volume3d::platonic: faceCount must be 4, 6, 8, 12, or 20");
    }
    requireFiniteVec3(center, "Volume3d::platonic: center must be finite");
    requirePositiveFinite(radius, "Volume3d::platonic: radius must be positive and finite");
    requirePositiveFinite(voxelSize, "Volume3d::platonic: voxelSize must be positive and finite");
    requirePositiveFinite(halfWidth, "Volume3d::platonic: halfWidth must be positive and finite");
    const float vs = static_cast<float>(voxelSize);
    const float hw = static_cast<float>(std::max(2.0, halfWidth));
    const float sc = static_cast<float>(radius);
    const openvdb::Vec3f c(static_cast<float>(center[0]),
                           static_cast<float>(center[1]),
                           static_cast<float>(center[2]));
    auto grid = openvdb::tools::createLevelSetPlatonic<openvdb::FloatGrid>(faceCount, sc, c, vs, hw);
    return floatGridToDense(grid, VdbFieldKind::LevelSet, vs);
}

VdbDenseVolume createCapsuleVolumeVdb(const double p0[3],
                                      const double p1[3],
                                      double radius,
                                      double voxelSize,
                                      double halfWidth) {
    ensureOpenVdbInitialized();
    requireFiniteVec3(p0, "Volume3d::capsule: p0 must be finite");
    requireFiniteVec3(p1, "Volume3d::capsule: p1 must be finite");
    requirePositiveFinite(radius, "Volume3d::capsule: radius must be positive and finite");
    requirePositiveFinite(voxelSize, "Volume3d::capsule: voxelSize must be positive and finite");
    requirePositiveFinite(halfWidth, "Volume3d::capsule: halfWidth must be positive and finite");
    const float vs = static_cast<float>(voxelSize);
    const float hw = static_cast<float>(std::max(2.0, halfWidth));
    const float r = static_cast<float>(radius);
    const openvdb::Vec3s a(static_cast<float>(p0[0]), static_cast<float>(p0[1]), static_cast<float>(p0[2]));
    const openvdb::Vec3s b(static_cast<float>(p1[0]), static_cast<float>(p1[1]), static_cast<float>(p1[2]));
    auto grid = openvdb::tools::createLevelSetCapsule<openvdb::FloatGrid>(a, b, r, vs, hw);
    return floatGridToDense(grid, VdbFieldKind::LevelSet, vs);
}

VdbDenseVolume createTaperedCapsuleVolumeVdb(const double p0[3],
                                             const double p1[3],
                                             double r0,
                                             double r1,
                                             double voxelSize,
                                             double halfWidth) {
    ensureOpenVdbInitialized();
    requireFiniteVec3(p0, "Volume3d::taperedCapsule: p0 must be finite");
    requireFiniteVec3(p1, "Volume3d::taperedCapsule: p1 must be finite");
    requirePositiveFinite(r0, "Volume3d::taperedCapsule: r0 must be positive and finite");
    requirePositiveFinite(r1, "Volume3d::taperedCapsule: r1 must be positive and finite");
    requirePositiveFinite(voxelSize, "Volume3d::taperedCapsule: voxelSize must be positive and finite");
    requirePositiveFinite(halfWidth, "Volume3d::taperedCapsule: halfWidth must be positive and finite");
    const float vs = static_cast<float>(voxelSize);
    const float hw = static_cast<float>(std::max(2.0, halfWidth));
    const float rad0 = static_cast<float>(r0);
    const float rad1 = static_cast<float>(r1);
    const openvdb::Vec3s a(static_cast<float>(p0[0]), static_cast<float>(p0[1]), static_cast<float>(p0[2]));
    const openvdb::Vec3s b(static_cast<float>(p1[0]), static_cast<float>(p1[1]), static_cast<float>(p1[2]));
    auto grid = openvdb::tools::createLevelSetTaperedCapsule<openvdb::FloatGrid>(a, b, rad0, rad1, vs, hw);
    return floatGridToDense(grid, VdbFieldKind::LevelSet, vs);
}

namespace {
struct VdbPointListAdapter {
    using PosType = openvdb::Vec3R;
    const double* coords;
    std::size_t n;
    openvdb::Real r;
    [[nodiscard]] std::size_t size() const noexcept { return n; }
    void getPos(std::size_t i, openvdb::Vec3R& p) const noexcept {
        p = openvdb::Vec3R(coords[i * 3U + 0U], coords[i * 3U + 1U], coords[i * 3U + 2U]);
    }
    void getPosRad(std::size_t i, openvdb::Vec3R& p, openvdb::Real& radius) const noexcept {
        getPos(i, p);
        radius = r;
    }
};
} // namespace

VdbDenseVolume pointsToVolumeVdb(const double* xyz,
                                 std::size_t count,
                                 double particleRadius,
                                 double voxelSize,
                                 double halfWidth) {
    ensureOpenVdbInitialized();
    if (!xyz || count == 0U) {
        throw std::invalid_argument("Volume3d::fromPoints: point cloud is empty");
    }
    requirePositiveFinite(particleRadius, "Volume3d::fromPoints: particleRadius must be positive and finite");
    requirePositiveFinite(voxelSize, "Volume3d::fromPoints: voxelSize must be positive and finite");
    requirePositiveFinite(halfWidth, "Volume3d::fromPoints: halfWidth must be positive and finite");
    const float vs = static_cast<float>(voxelSize);
    const float hw = static_cast<float>(std::max(2.0, halfWidth));
    const openvdb::Real rad = std::max(static_cast<double>(vs) * 1.5, particleRadius);

    auto grid = openvdb::createLevelSet<openvdb::FloatGrid>(vs, hw);
    openvdb::tools::ParticlesToLevelSet<openvdb::FloatGrid> raster(*grid);
    raster.setRmin(0.5);
    raster.setRmax(1e15);
    VdbPointListAdapter pa{xyz, count, rad};
    raster.rasterizeSpheres(pa);
    raster.finalize(true);
    return floatGridToDense(grid, VdbFieldKind::LevelSet, vs);
}

VdbDenseVolume importVdbFile(const char* filePath, const char* gridName) {
    ensureOpenVdbInitialized();
    if (!filePath || filePath[0] == '\0') {
        throw std::invalid_argument("Volume3d::fromVdb: filePath is empty");
    }
    openvdb::io::File file(filePath);
    file.open();
    openvdb::GridBase::Ptr base;
    if (gridName && gridName[0] != '\0') {
        base = file.readGrid(gridName);
    } else {
        for (auto it = file.beginName(); it != file.endName(); ++it) {
            base = file.readGrid(it.gridName());
            if (base && base->isType<openvdb::FloatGrid>()) break;
        }
    }
    file.close();
    auto grid = openvdb::gridPtrCast<openvdb::FloatGrid>(base);
    if (!grid) {
        throw std::runtime_error("Volume3d::fromVdb: no FloatGrid found in file");
    }
    const VdbFieldKind kind =
        (grid->getGridClass() == openvdb::GRID_LEVEL_SET) ? VdbFieldKind::LevelSet : VdbFieldKind::Fog;
    // Dense volumes store axis-aligned bounds only. Preserve rotation, shear
    // and reflection by sampling in world space before dropping the transform.
    if (!grid->transform().isLinear())
        throw std::invalid_argument("Volume3d::fromVdb: nonlinear grid transforms are unsupported");
    const auto matrix=grid->transform().baseMap()->getAffineMap()->getMat4();
    bool aligned=true;
    for (int i=0;i<3;++i)
        for (int j=0;j<3;++j)
            aligned &= i==j ? matrix(i,j)>0 : matrix(i,j)==0;
    if (!aligned) {
        const auto vs=grid->voxelSize();
        auto world=openvdb::FloatGrid::create(grid->background());
        world->setGridClass(grid->getGridClass());
        auto transform=openvdb::math::Transform::createLinearTransform(std::min({vs.x(),vs.y(),vs.z()}));
        transform->postTranslate(grid->indexToWorld(openvdb::Vec3d(0)));
        world->setTransform(transform);
        alignTo(world,grid);
    }
    return floatGridToDense(grid, kind, grid->voxelSize().x());
}

void exportVdbFile(const VdbDenseVolume& vol, const char* filePath, const char* gridName) {
    ensureOpenVdbInitialized();
    if (!filePath || filePath[0] == '\0') {
        throw std::invalid_argument("Volume3d::exportVdb: filePath is empty");
    }
    auto grid = denseToFloatGrid(vol);
    grid->setName((gridName && gridName[0] != '\0') ? gridName : "density");
    openvdb::io::File file(filePath);
    openvdb::GridPtrVec grids;
    grids.push_back(grid);
    file.write(grids);
    file.close();
}

VdbDenseVolume transformVolumeVdb(const VdbDenseVolume& vol,
                                  const double translate[3],
                                  const double eulerDeg[3],
                                  const double scale[3]) {
    ensureOpenVdbInitialized();
    requireFiniteVec3(translate, "Volume3d::transform: translate must be finite");
    requireFiniteVec3(eulerDeg, "Volume3d::transform: eulerDeg must be finite");
    requireFiniteVec3(scale, "Volume3d::transform: scale must be finite");
    requirePositiveFinite(scale[0], "Volume3d::transform: scale.x must be positive and finite");
    requirePositiveFinite(scale[1], "Volume3d::transform: scale.y must be positive and finite");
    requirePositiveFinite(scale[2], "Volume3d::transform: scale.z must be positive and finite");
    auto grid = denseToFloatGrid(vol);
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const openvdb::Vec3d s(scale[0], scale[1], scale[2]);
    const openvdb::Vec3d r(eulerDeg[0] * kDegToRad,
                           eulerDeg[1] * kDegToRad,
                           eulerDeg[2] * kDegToRad);
    const openvdb::Vec3d t(translate[0], translate[1], translate[2]);

    grid->transform().postScale(s);
    if (std::abs(r.x()) > 1e-12) grid->transform().postRotate(r.x(), openvdb::math::X_AXIS);
    if (std::abs(r.y()) > 1e-12) grid->transform().postRotate(r.y(), openvdb::math::Y_AXIS);
    if (std::abs(r.z()) > 1e-12) grid->transform().postRotate(r.z(), openvdb::math::Z_AXIS);
    grid->transform().postTranslate(t);

    auto outGrid = openvdb::FloatGrid::create(grid->background());
    outGrid->setGridClass(grid->getGridClass());
    outGrid->setTransform(openvdb::math::Transform::createLinearTransform(std::max(1e-9, vol.voxelSize)));
    if (vol.kind==VdbFieldKind::Fog)
        openvdb::tools::resampleToMatch<openvdb::tools::BoxSampler>(*grid,*outGrid);
    else
        openvdb::tools::resampleToMatch<openvdb::tools::QuadraticSampler>(*grid,*outGrid);
    if (vol.kind == VdbFieldKind::LevelSet) {
        const bool isScaled = (std::abs(scale[0] - 1.0) > 1e-9 ||
                               std::abs(scale[1] - 1.0) > 1e-9 ||
                               std::abs(scale[2] - 1.0) > 1e-9);
        if (isScaled) {
            outGrid = openvdb::tools::levelSetRebuild(*outGrid, 0.0f, 3.0f, 3.0f);
        } else {
            openvdb::tools::signedFloodFill(outGrid->tree());
        }
    }
    outGrid->pruneGrid();
    return withChannels(floatGridToDense(outGrid, vol.kind, vol.voxelSize),vol,grid->transform());
}

VdbDenseVolume filterVolumeVdb(const VdbDenseVolume& vol,
                               int filterKind,
                               int iterations,
                               int width, bool preserveDomain) {
    ensureOpenVdbInitialized();
    if (iterations < 1 || width < 1) {
        throw std::invalid_argument("Volume3d::filter: iterations and width must be >= 1");
    }
    if (filterKind < 0 || filterKind > 5) {
        throw std::invalid_argument("Volume3d::filter: invalid filter kind");
    }
    auto grid = denseToFloatGrid(vol);
    const int iters = iterations;
    const int w = width;
    if (vol.kind==VdbFieldKind::Fog && filterKind>2)
        throw std::invalid_argument("Volume3d::filter: curvature, Laplacian and fillet require a level set");
    if (vol.kind == VdbFieldKind::LevelSet) {
        openvdb::tools::LevelSetFilter<openvdb::FloatGrid> f(*grid);
        for (int i = 0; i < iters; ++i) {
            switch (filterKind) {
                case 0: f.mean(w); break;
                case 1: f.gaussian(w); break;
                case 2: f.median(w); break;
                case 3: f.meanCurvature(); break;
                case 4: f.laplacian(); break;
                case 5: f.fillet(); break;
                default: f.gaussian(w); break;
            }
        }
    } else {
        openvdb::tools::Filter<openvdb::FloatGrid> f(*grid);
        for (int i = 0; i < iters; ++i) {
            switch (filterKind) {
                case 0: f.mean(w); break;
                case 2: f.median(w); break;
                case 1:
                default: f.gaussian(w); break;
            }
        }
    }
    return withChannels(floatGridToDense(grid,vol.kind,vol.voxelSize,preserveDomain ? &vol : nullptr),vol,grid->transform());
}

VdbDenseVolume rebuildLevelSetVolumeVdb(const VdbDenseVolume& vol,
                                        double isovalue,
                                        double halfWidth) {
    ensureOpenVdbInitialized();
    requireFinite(isovalue, "Volume3d::rebuildLevelSet: isovalue must be finite");
    requirePositiveFinite(halfWidth, "Volume3d::rebuildLevelSet: halfWidth must be positive and finite");
    auto grid = denseToFloatGrid(vol);
    const float hw = static_cast<float>(std::max(2.0, halfWidth));
    auto rebuilt = openvdb::tools::levelSetRebuild(*grid, static_cast<float>(isovalue), hw, hw);
    return withChannels(floatGridToDense(rebuilt, VdbFieldKind::LevelSet, vol.voxelSize),vol,grid->transform());
}

VdbDenseVolume morphVolumeVdb(const VdbDenseVolume& src,
                              const VdbDenseVolume& tgt,
                              double t) {
    ensureOpenVdbInitialized();
    requireFinite(t, "Volume3d::morphTo: t must be finite");
    if (t<=0 && src.kind==VdbFieldKind::LevelSet) return src;
    if (t>=1 && tgt.kind==VdbFieldKind::LevelSet) return tgt;
    auto gridA = denseToFloatGrid(src);
    auto gridB = denseToFloatGrid(tgt);
    if (src.kind != VdbFieldKind::LevelSet) {
        gridA = openvdb::tools::levelSetRebuild(*gridA, 0.5f, 3.0f, 3.0f);
    }
    if (tgt.kind != VdbFieldKind::LevelSet) {
        gridB = openvdb::tools::levelSetRebuild(*gridB, 0.5f, 3.0f, 3.0f);
    }
    if (gridA->transform() != gridB->transform()) {
        auto alignedB = openvdb::FloatGrid::create(gridB->background());
        alignedB->setGridClass(openvdb::GRID_LEVEL_SET);
        alignedB->setTransform(gridA->transform().copy());
        openvdb::tools::resampleToMatch<openvdb::tools::BoxSampler>(*gridB, *alignedB);
        openvdb::tools::signedFloodFill(alignedB->tree());
        gridB = alignedB;
    }
    const float alpha = static_cast<float>(std::clamp(t, 0.0, 1.0));
    if (alpha <= 1e-6f) return floatGridToDense(gridA, VdbFieldKind::LevelSet, src.voxelSize);
    if (alpha >= 1.0f - 1e-6f) return floatGridToDense(gridB, VdbFieldKind::LevelSet, src.voxelSize);

    // Compute union active index bbox so both SDFs have valid distance across the full morph domain
    const auto bboxA = gridA->evalActiveVoxelBoundingBox();
    const auto bboxB = gridB->evalActiveVoxelBoundingBox();
    openvdb::CoordBBox unionBox = bboxA;
    unionBox.expand(bboxB);
    const openvdb::Coord dim = unionBox.dim();
    const float maxSpanVoxels = static_cast<float>(std::max({dim.x(), dim.y(), dim.z(), 6}));
    const float wideHalfWidth = std::min(maxSpanVoxels + 4.0f, 128.0f);

    auto wideA = openvdb::tools::levelSetRebuild(*gridA, 0.0f, wideHalfWidth, wideHalfWidth);
    auto wideB = openvdb::tools::levelSetRebuild(*gridB, 0.0f, wideHalfWidth, wideHalfWidth);

    // Blend SDFs: phi(x) = (1 - alpha) * phiA(x) + alpha * phiB(x), then rebuild crisp narrow-band level set
    const float wA = 1.0f - alpha;
    const float wB = alpha;
    auto blended = openvdb::FloatGrid::create(wideA->background());
    blended->setGridClass(openvdb::GRID_LEVEL_SET);
    blended->setTransform(wideA->transform().copy());

    // A convex blend of two positive distances stays positive. Only the two
    // operand boxes can contain a zero crossing, regardless of their separation.
    auto accA = wideA->getConstAccessor();
    auto accB = wideB->getConstAccessor();
    auto accOut = blended->getAccessor();
    auto first=bboxA,second=bboxB;
    if (!first.empty()) first.expand(3);
    if (!second.empty()) second.expand(3);
    const auto evaluate=[&](const openvdb::CoordBBox& box,bool skipOverlap) {
        if (box.empty()) return;
        for (auto it=box.begin();it;++it) {
            const auto& ijk=*it;
            if (skipOverlap && first.isInside(ijk)) continue;
            accOut.setValue(ijk,wA*accA.getValue(ijk)+wB*accB.getValue(ijk));
        }
    };
    evaluate(first,false);
    evaluate(second,true);
    auto rebuilt = openvdb::tools::levelSetRebuild(*blended, 0.0f, 3.0f, 3.0f);
    if (rebuilt->empty()) return {};
    return floatGridToDense(rebuilt, VdbFieldKind::LevelSet, src.voxelSize);
}

VdbDenseVolume compositeVolumeVdb(const VdbDenseVolume& a,
                                  const VdbDenseVolume& b,
                                  int op) {
    ensureOpenVdbInitialized();
    if (op < 0 || op > 4) {
        throw std::invalid_argument("Volume3d::composite: invalid composite operation");
    }
    auto gridA = denseToFloatGrid(a);
    auto gridB = denseToFloatGrid(b);
    const auto sourceB=gridB->transformPtr();
    alignTo(gridA,gridB);
    switch (op) {
        case 0: openvdb::tools::compSum(*gridA, *gridB); break;
        case 1: openvdb::tools::compMax(*gridA, *gridB); break;
        case 2: openvdb::tools::compMin(*gridA, *gridB); break;
        case 3: openvdb::tools::compMul(*gridA, *gridB); break;
        case 4: openvdb::tools::compReplace(*gridA, *gridB); break;
        default: openvdb::tools::compSum(*gridA, *gridB); break;
    }
    gridA->pruneGrid();
    auto out=withChannels(floatGridToDense(gridA,a.kind,a.voxelSize),a,gridA->transform());
    // compReplace retains B and writes only its active cells.
    return withChannels(std::move(out),b,*sourceB,op==4 ? gridB.get() : nullptr,op);
}

VdbDenseVolume clipBoxVolumeVdb(const VdbDenseVolume& vol,
                                const double minPt[3],
                                const double maxPt[3]) {
    ensureOpenVdbInitialized();
    requireFiniteVec3(minPt, "Volume3d::clipBox: minPt must be finite");
    requireFiniteVec3(maxPt, "Volume3d::clipBox: maxPt must be finite");
    auto grid = denseToFloatGrid(vol);
    openvdb::Vec3d lo,hi;
    for (int axis=0;axis<3;++axis) {
        lo[axis]=std::max(vol.boundsMin[axis],std::min(minPt[axis],maxPt[axis]));
        hi[axis]=std::min(vol.boundsMax[axis],std::max(minPt[axis],maxPt[axis]));
        if (lo[axis]>=hi[axis]) return {};
    }
    const openvdb::BBoxd bbox(lo,hi);
    if (vol.kind==VdbFieldKind::LevelSet) {
        // Topology clipping alone cannot create a cut surface inside a solid.
        auto box=openvdb::tools::createLevelSetBox<openvdb::FloatGrid>(bbox,grid->transform(),3.0f);
        return finishClip(vol,openvdb::tools::csgIntersectionCopy(*grid,*box));
    }
    return finishClip(vol,openvdb::tools::clip(*grid,bbox));
}

VdbDenseVolume clipMaskVolumeVdb(const VdbDenseVolume& vol,
                                 const VdbDenseVolume& maskVol,
                                 bool invert) {
    ensureOpenVdbInitialized();
    auto mask=denseToFloatGrid(maskVol,true);
    if (mask->empty()) return invert ? vol : VdbDenseVolume{};
    auto grid=denseToFloatGrid(vol);
    if (vol.kind==VdbFieldKind::LevelSet) {
        if (maskVol.kind==VdbFieldKind::Fog)
            mask=openvdb::tools::topologyToLevelSet(*mask,3,0,0,0);
        alignTo(grid,mask);
        return finishClip(vol,invert ? openvdb::tools::csgDifferenceCopy(*grid,*mask)
                                     : openvdb::tools::csgIntersectionCopy(*grid,*mask));
    }
    if (maskVol.kind==VdbFieldKind::LevelSet) {
        auto interior=openvdb::tools::sdfInteriorMask(*mask);
        return finishClip(vol,openvdb::tools::clip(*grid,*interior,!invert));
    }
    return finishClip(vol,openvdb::tools::clip(*grid,*mask,!invert));
}

VdbDenseVolume differentialFieldVolumeVdb(const VdbDenseVolume& vol, int diffKind) {
    ensureOpenVdbInitialized();
    if (diffKind < 0 || diffKind > 2) {
        throw std::invalid_argument("Volume3d::differentialField: invalid differential field kind");
    }
    auto grid = denseToFloatGrid(vol);
    openvdb::FloatGrid::Ptr out;
    switch (diffKind) {
        case 0: {
            auto grad = openvdb::tools::gradient(*grid);
            out = openvdb::tools::magnitude(*grad);
            break;
        }
        case 1:
            out = openvdb::tools::laplacian(*grid);
            break;
        case 2:
        default:
            out = openvdb::tools::meanCurvature(*grid);
            break;
    }
    out->setGridClass(openvdb::GRID_FOG_VOLUME);
    return floatGridToDense(out, VdbFieldKind::Fog, vol.voxelSize);
}

VdbLevelSetMetrics measureLevelSetVolumeVdb(const VdbDenseVolume& vol) {
    ensureOpenVdbInitialized();
    auto grid = denseToFloatGrid(vol);
    if (vol.kind != VdbFieldKind::LevelSet) {
        grid = openvdb::tools::levelSetRebuild(*grid, 0.5f, 3.0f, 3.0f);
    }
    openvdb::tools::LevelSetMeasure<openvdb::FloatGrid> m(*grid);
    VdbLevelSetMetrics out{};
    out.volume = static_cast<double>(m.volume(true));
    out.surfaceArea = static_cast<double>(m.area(true));
    out.averageMeanCurvature = (out.surfaceArea > 1e-12) ? static_cast<double>(m.avgMeanCurvature(true)) : 0.0;
    out.eulerCharacteristic = m.eulerCharacteristic();
    out.genus = m.genus();
    return out;
}

} // namespace stucanvas::modeling::detail
