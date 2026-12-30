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

VdbDenseVolume offsetVolumeVdb(const VdbDenseVolume& vol, double offsetWorld, bool preserveDomain);

VdbDenseVolume smoothVolumeVdb(const VdbDenseVolume& vol, int iterations, int filterWidth, bool preserveDomain);

VdbDenseVolume resampleVolumeVdb(const VdbDenseVolume& vol, double newVoxelSize);

VdbDenseVolume sdfToFogVolumeVdb(const VdbDenseVolume& vol, double cutoffDistance = 0.0);

struct VdbLevelSetMetrics {
    double volume{0.0};
    double surfaceArea{0.0};
    double averageMeanCurvature{0.0};
    int eulerCharacteristic{0};
    int genus{0};
};

VdbDenseVolume createPlatonicVolumeVdb(int faceCount,
                                       double radius,
                                       const double center[3],
                                       double voxelSize,
                                       double halfWidth = 3.0);

VdbDenseVolume createCapsuleVolumeVdb(const double p0[3],
                                      const double p1[3],
                                      double radius,
                                      double voxelSize,
                                      double halfWidth = 3.0);

VdbDenseVolume createTaperedCapsuleVolumeVdb(const double p0[3],
                                             const double p1[3],
                                             double r0,
                                             double r1,
                                             double voxelSize,
                                             double halfWidth = 3.0);

VdbDenseVolume pointsToVolumeVdb(const double* xyz,
                                 std::size_t count,
                                 double particleRadius,
                                 double voxelSize,
                                 double halfWidth = 3.0);

VdbDenseVolume importVdbFile(const char* filePath, const char* gridName);

void exportVdbFile(const VdbDenseVolume& vol, const char* filePath, const char* gridName);

VdbDenseVolume transformVolumeVdb(const VdbDenseVolume& vol,
                                  const double translate[3],
                                  const double eulerDeg[3],
                                  const double scale[3]);

// filterKind: 0=Mean, 1=Gaussian, 2=Median, 3=MeanCurvature, 4=Laplacian, 5=Fillet
VdbDenseVolume filterVolumeVdb(const VdbDenseVolume& vol,
                               int filterKind,
                               int iterations,
                               int width, bool preserveDomain);

VdbDenseVolume rebuildLevelSetVolumeVdb(const VdbDenseVolume& vol,
                                        double isovalue,
                                        double halfWidth);

VdbDenseVolume morphVolumeVdb(const VdbDenseVolume& src,
                              const VdbDenseVolume& tgt,
                              double t);

// op: 0=Sum, 1=Max, 2=Min, 3=Mul, 4=Replace
VdbDenseVolume compositeVolumeVdb(const VdbDenseVolume& a,
                                  const VdbDenseVolume& b,
                                  int op);

VdbDenseVolume clipBoxVolumeVdb(const VdbDenseVolume& vol,
                                const double minPt[3],
                                const double maxPt[3]);

VdbDenseVolume clipMaskVolumeVdb(const VdbDenseVolume& vol,
                                 const VdbDenseVolume& maskVol,
                                 bool invert);

// diffKind: 0=GradientMagnitude, 1=Laplacian, 2=MeanCurvature
VdbDenseVolume differentialFieldVolumeVdb(const VdbDenseVolume& vol, int diffKind);

VdbLevelSetMetrics measureLevelSetVolumeVdb(const VdbDenseVolume& vol);

} // namespace stucanvas::modeling::detail
