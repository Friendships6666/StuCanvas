// Continue the periodic OpenFOAM shear mode with OpenLB D2Q9 BGK.
#include <cmath>
#include <fstream>
#include <iomanip>
#include <olb.h>

int main(int argc, char **argv) {
  using namespace olb;
  if (argc != 3)
    return 1;
  std::ifstream input(argv[1]);
  std::ofstream output(argv[2]);
  initialize(&argc, &argv);
  constexpr int nx = 8, ny = 16;
  constexpr double dxMeters = .01, dtSeconds = .0005, nuM2ps = .02;
  IndicatorCuboid2D<double> box({(nx - 1) * dxMeters, (ny - 1) * dxMeters},
                                {0., 0.});
  Mesh<double, 2> mesh(box, dxMeters, 1);
  mesh.setOverlap(2);
  auto &domain = mesh.getCuboidDecomposition();
  domain.setPeriodicity({true, true});
  SuperGeometry<double, 2> geometry(domain, mesh.getLoadBalancer(), 2);
  geometry.rename(0, 1);
  SuperLattice<double, descriptors::D2Q9<>> lattice(mesh);
  lattice.setUnitConverter(dxMeters, dtSeconds, ny * dxMeters, 1., nuM2ps, 1.);
  lattice.defineDynamics<BGKdynamics>(geometry, 1);
  lattice.setParameter<descriptors::OMEGA>(
      1. / (.5 + 3 * nuM2ps * dtSeconds / (dxMeters * dxMeters)));
  for (int y = 0; y < ny; ++y)
    for (int x = 0; x < nx; ++x) {
      double speedMps;
      if (!(input >> speedMps) || !std::isfinite(speedMps) ||
          std::abs(speedMps) > 1.5)
        return 2;
      const double u[]{speedMps * dtSeconds / dxMeters, 0.};
      lattice.get(0, x, y).iniEquilibrium(1., u);
    }
  lattice.initialize();
  for (int i = 0; i < 20; ++i)
    lattice.collideAndStream();
  lattice.setProcessingContext(ProcessingContext::Evaluation);
  output << std::setprecision(16);
  for (int y = 0; y < ny; ++y)
    for (int x = 0; x < nx; ++x) {
      double u[2]{};
      lattice.get(0, x, y).computeU(u);
      output << u[0] * dxMeters / dtSeconds << '\n';
    }
  return output ? 0 : 3;
}
