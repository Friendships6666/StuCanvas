#pragma once
#include <cstddef>
#include <cstdint>

namespace stucanvas::detail {
struct TetView {
    const double* xyz;
    const std::uint32_t* indices;
    std::size_t count;
};
// The caller checks index bounds. These adapters keep CGAL outside module interfaces.
void orientAndCheckTets(const double* xyz, std::uint32_t* indices, std::size_t count, const char* part);
void checkInternalOverlap(TetView mesh, const char* part);
void checkContactOverlap(TetView a, TetView b, const char* partA, const char* partB);
bool validSolidJacobian(const double (*points)[3], unsigned nodes);
void computeFaceCentroidAndNormal(const double* a, const double* b, const double* c,
                                  const double* dOpt, double outCentroid[3], double outNormal[3]);
}
