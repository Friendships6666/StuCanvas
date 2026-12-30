#pragma once
#include "physics_solvers.h"
#include <memory>
#include <vector>

namespace stucanvas::storm::detail {
// One collision surface across the world's cloth bodies, in insertion order.
// Packed xyz coordinates keep IPC/Eigen out of both Jolt and public module types.
class ClothContact {
  public:
    ClothContact(const ScWorld3DConfig &config, const std::vector<double> &positions,
                 const std::vector<std::uint32_t> &triangles, const std::vector<double> &inverseMass);
    ~ClothContact();
    void project(const std::vector<double> &before, std::vector<double> &predicted, double dt);
    void verifyStep(const std::vector<double>& before, const std::vector<double>& actual) const;

  private:
    struct Data;
    std::unique_ptr<Data> data_;
};

// Unified Codimensional IPC Contact (1D Hair Strands + 2D Skinned Body/Head Triangles + Coulomb Friction)
struct CodimensionalContactResult {
    bool collisionFree{true};
    double minDistanceMeters{1.0};
};

class CodimensionalContact {
  public:
    CodimensionalContact(const std::vector<double> &restPositionsXyz,
                         const std::vector<std::uint32_t> &hairEdges,
                         const std::vector<std::uint32_t> &bodyTriangles,
                         const std::vector<double> &inverseMass,
                         double activationDistanceMeters,
                         double minimumGapMeters,
                         double stiffness,
                         double frictionCoeff,
                         std::uint32_t maxNewtonIterations);
    ~CodimensionalContact();

    CodimensionalContactResult project(const std::vector<double> &beforeXyz,
                                       std::vector<double> &predictedXyz,
                                       double dt);

  private:
    struct Data;
    std::unique_ptr<Data> data_;
};
} // namespace stucanvas::storm::detail
