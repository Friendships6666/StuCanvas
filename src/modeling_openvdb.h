#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace stucanvas::modeling::detail {

enum class VdbFieldKind : std::uint8_t {
    Fog = 0,
    LevelSet = 1
};

struct VdbDenseVolume {
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::uint32_t depth{0};
    double boundsMin[3]{0.0, 0.0, 0.0};
    double boundsMax[3]{0.0, 0.0, 0.0};
    double voxelSize{0.05};
    VdbFieldKind kind{VdbFieldKind::Fog};
    std::vector<float> density{};
    std::vector<float> temperature{};
    std::vector<float> flame{};
};

VdbDenseVolume createSphereVolumeVdb(const double center[3],
                                     double radius,
                                     double voxelSize,
                                     double halfWidth = 3.0);

VdbDenseVolume createBoxVolumeVdb(const double boundsMin[3],
                                  const double boundsMax[3],
                                  double voxelSize,
                                  double halfWidth = 3.0);

VdbDenseVolume meshToVolumeVdb(const double* xyz,
                               std::size_t vertexCount,
                               const std::uint32_t* indices,
                               std::size_t triangleCount,
                               double voxelSize,
                               VdbFieldKind kind,
                               double exteriorBandWidth = 3.0,
                               double interiorBandWidth = 3.0);

void volumeToMeshVdb(const VdbDenseVolume& vol,
                     double isovalue,
                     double adaptivity,
                     std::vector<double>& outXyz,
                     std::vector<std::uint32_t>& outIndices);

VdbDenseVolume booleanVolumeVdb(const VdbDenseVolume& a,
                                const VdbDenseVolume& b,
                                int op /* 0=Union, 1=Difference, 2=Intersection */);

VdbDenseVolume offsetVolumeVdb(const VdbDenseVolume& vol, double offsetWorld);

VdbDenseVolume smoothVolumeVdb(const VdbDenseVolume& vol, int iterations, int filterWidth = 1);

VdbDenseVolume resampleVolumeVdb(const VdbDenseVolume& vol, double newVoxelSize);

VdbDenseVolume sdfToFogVolumeVdb(const VdbDenseVolume& vol, double cutoffDistance = 0.0);

} // namespace stucanvas::modeling::detail
