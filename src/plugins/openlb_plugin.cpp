#include "physics_plugin_abi.h"

#include <olb.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fcntl.h>
#include <filesystem>
#include <mutex>
#include <unistd.h>
#include <vector>

namespace {

void ensureOlbInitialized() {
    static std::once_flag flag;
    std::call_once(flag, []() {
        // Silence OpenLB's startup banner and prevent it from creating ./tmp/ in the caller's cwd.
        std::error_code ec;
        const auto savedCwd = std::filesystem::current_path(ec);
        const std::filesystem::path scratch = "/tmp/stucanvas_olb";
        std::filesystem::create_directories(scratch, ec);
        const int savedStdout = ::dup(STDOUT_FILENO);
        const int devNull = ::open("/dev/null", O_WRONLY);
        if (devNull >= 0) {
            ::dup2(devNull, STDOUT_FILENO);
            ::close(devNull);
        }
        if (::chdir(scratch.c_str()) != 0) {}

        int argc = 1;
        char arg0[] = "stucanvas_olb";
        char* argvBuf[2] = {arg0, nullptr};
        char** argv = argvBuf;
        olb::initialize(&argc, &argv, false, false);
        olb::singleton::directories().setOutputDir("/tmp/stucanvas_olb/");

        if (!savedCwd.empty() && ::chdir(savedCwd.c_str()) != 0) {}
        if (savedStdout >= 0) {
            ::dup2(savedStdout, STDOUT_FILENO);
            ::close(savedStdout);
        }
    });
}

bool isInsideObstacle(double x, double y, const ScOlbObstacle2dC* obs, std::uint32_t count) noexcept {
    if (obs == nullptr || count == 0U) return false;
    for (std::uint32_t i = 0; i < count; ++i) {
        if (obs[i].kind == 0U) {
            const double dx = x - obs[i].a[0];
            const double dy = y - obs[i].a[1];
            const double r = obs[i].a[2];
            if (dx * dx + dy * dy <= r * r) return true;
        } else if (obs[i].kind == 1U) {
            if (x >= obs[i].a[0] && x <= obs[i].a[2] && y >= obs[i].a[1] && y <= obs[i].a[3]) {
                return true;
            }
        }
    }
    return false;
}

} // namespace

extern "C" __attribute__((visibility("default")))
int sc_olb_simulate_2d(const ScOlb2dParamsC* params,
                       const ScOlbObstacle2dC* obstacles,
                       const ScOlbHeatSource2dC* heatSources,
                       const ScOlbBlast2dC* blasts,
                       const double* inUxMps,
                       const double* inUyMps,
                       double* outUxMps,
                       double* outUyMps,
                       double* outPressurePa,
                       double* outTemperatureK,
                       std::uint8_t* outSolidMask) {
    using namespace olb;
    if (params == nullptr || inUxMps == nullptr || inUyMps == nullptr ||
        outUxMps == nullptr || outUyMps == nullptr ||
        params->nx < 4U || params->ny < 4U ||
        params->dxMeters <= 0.0 || params->dtSeconds <= 0.0 || params->viscosityM2ps <= 0.0) {
        return 1;
    }

    try {
        ensureOlbInitialized();
        const int nx = static_cast<int>(params->nx);
        const int ny = static_cast<int>(params->ny);
        const std::size_t nCells = static_cast<std::size_t>(nx) * static_cast<std::size_t>(ny);
        const double dx = params->dxMeters;
        const double dt = params->dtSeconds;
        const double nu = params->viscosityM2ps;
        const double velToLat = dt / dx;
        const double latToVel = dx / dt;
        const double omega = 1.0 / (0.5 + 3.0 * nu * dt / (dx * dx));
        if (!std::isfinite(omega) || omega <= 0.05 || omega >= 1.98) {
            return 4; // unstable relaxation parameter
        }

        const bool isPeriodic = (params->boundaryMode == 0U);
        const bool isWindTunnel = (params->boundaryMode == 1U);
        const bool isCavity = (params->boundaryMode == 2U);
        const bool isClosedBox = (params->boundaryMode == 3U);

        IndicatorCuboid2D<double> box({static_cast<double>(nx - 1) * dx, static_cast<double>(ny - 1) * dx},
                                      {0.0, 0.0});
        Mesh<double, 2> mesh(box, dx, 1);
        mesh.setOverlap(2);
        auto& domain = mesh.getCuboidDecomposition();
        domain.setPeriodicity({isPeriodic && (params->periodicX != 0U),
                               isPeriodic && (params->periodicY != 0U)});

        SuperGeometry<double, 2> geometry(domain, mesh.getLoadBalancer(), 2);
        // Material IDs: 1 = fluid, 2 = solid bounce-back wall/obstacle
        geometry.rename(0, 1);

        std::vector<std::uint8_t> solidMask(nCells, 0U);
        for (int y = 0; y < ny; ++y) {
            for (int x = 0; x < nx; ++x) {
                const double wx = (static_cast<double>(x) + 0.5) * dx;
                const double wy = (static_cast<double>(y) + 0.5) * dx;
                bool solid = isInsideObstacle(wx, wy, obstacles, params->obstacleCount);
                if (isWindTunnel && (y == 0 || y == ny - 1)) {
                    solid = true;
                } else if (isCavity && (y == 0 || x == 0 || x == nx - 1)) {
                    solid = true;
                } else if (isClosedBox && (y == 0 || y == ny - 1 || x == 0 || x == nx - 1)) {
                    solid = true;
                }
                if (solid) {
                    solidMask[static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x)] = 1U;
                    geometry.getBlockGeometry(0).set({x, y}, 2);
                }
            }
        }

        SuperLattice<double, descriptors::D2Q9<>> lattice(mesh);
        lattice.setUnitConverter(dx, dt, static_cast<double>(ny) * dx,
                                 std::max(1e-3, std::abs(params->inletVelocityMps)), nu, 1.0);
        if (params->turbulenceModel == 1U) {
            lattice.defineDynamics<SmagorinskyBGKdynamics>(geometry, 1);
            lattice.setParameter<collision::LES::SMAGORINSKY>(
                std::clamp(params->smagorinskyConstant, 0.05, 0.40));
        } else {
            lattice.defineDynamics<BGKdynamics>(geometry, 1);
        }
        lattice.defineDynamics<BounceBack>(geometry, 2);
        lattice.setParameter<descriptors::OMEGA>(omega);

        const double tAmb = (params->ambientTempK > 1.0) ? params->ambientTempK : 300.0;
        const bool thermalOn = (params->enableThermal != 0U) ||
                               (params->heatSourceCount > 0U) ||
                               (params->blastCount > 0U);
        std::vector<double> tempField(nCells, tAmb);
        std::vector<double> tempNext(nCells, tAmb);

        for (int y = 0; y < ny; ++y) {
            for (int x = 0; x < nx; ++x) {
                const std::size_t idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x);
                if (solidMask[idx] != 0U) {
                    const double zeroU[2]{0.0, 0.0};
                    lattice.get(0, x, y).iniEquilibrium(1.0, zeroU);
                    continue;
                }
                double ux = inUxMps[idx];
                double uy = inUyMps[idx];
                if (!std::isfinite(ux) || !std::isfinite(uy)) return 2;
                const double uLat[2]{std::clamp(ux * velToLat, -0.25, 0.25),
                                     std::clamp(uy * velToLat, -0.25, 0.25)};
                lattice.get(0, x, y).iniEquilibrium(1.0, uLat);
            }
        }
        lattice.initialize();

        const double uInLat = std::clamp(params->inletVelocityMps * velToLat, -0.20, 0.20);
        const double invH = 1.0 / static_cast<double>(std::max(1, ny - 2));
        const double diffCoeff = std::min(0.20, std::max(0.0, params->thermalDiffusivityM2ps) * dt / (dx * dx));
        const double buoyScale = params->gravityMps2 * params->thermalExpansionPerK * dt * velToLat;

        for (std::uint32_t step = 0; step < params->iterations; ++step) {
            // 1. Timed blast / shockwave impulses (radial velocity + overpressure density jump + fireball temperature)
            if (blasts != nullptr && params->blastCount > 0U) {
                for (std::uint32_t b = 0; b < params->blastCount; ++b) {
                    if (blasts[b].stepIndex != step) continue;
                    const double r0 = std::max(dx, blasts[b].radiusMeters);
                    const double vMaxLat = std::clamp(blasts[b].radialSpeedMps * velToLat, 0.0, 0.22);
                    const double dRhoMax = std::clamp(blasts[b].densityJump, 0.0, 0.30);
                    for (int y = 0; y < ny; ++y) {
                        for (int x = 0; x < nx; ++x) {
                            const std::size_t idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x);
                            if (solidMask[idx] != 0U) continue;
                            const double rx = (static_cast<double>(x) + 0.5) * dx - blasts[b].centerXMeters;
                            const double ry = (static_cast<double>(y) + 0.5) * dx - blasts[b].centerYMeters;
                            const double dist = std::sqrt(rx * rx + ry * ry);
                            if (dist <= r0 * 2.5) {
                                const double w = std::exp(-(dist * dist) / (r0 * r0));
                                double uCur[2]{};
                                const double rhoCur = lattice.get(0, x, y).computeRho();
                                lattice.get(0, x, y).computeU(uCur);
                                if (dist > 1e-9) {
                                    const double radialW = (dist / r0) * w * 1.65;
                                    uCur[0] = std::clamp(uCur[0] + (rx / dist) * vMaxLat * radialW, -0.24, 0.24);
                                    uCur[1] = std::clamp(uCur[1] + (ry / dist) * vMaxLat * radialW, -0.24, 0.24);
                                }
                                const double rhoNew = std::clamp(rhoCur + dRhoMax * w, 0.75, 1.40);
                                lattice.get(0, x, y).iniEquilibrium(rhoNew, uCur);
                                tempField[idx] = std::max(tempField[idx], tAmb + (blasts[b].peakTemperatureK - tAmb) * w);
                            }
                        }
                    }
                }
            }

            // 2. Persistent heat sources + Boussinesq thermal buoyancy coupling
            if (thermalOn) {
                if (heatSources != nullptr && params->heatSourceCount > 0U) {
                    for (std::uint32_t h = 0; h < params->heatSourceCount; ++h) {
                        const double r2 = heatSources[h].radiusMeters * heatSources[h].radiusMeters;
                        for (int y = 0; y < ny; ++y) {
                            for (int x = 0; x < nx; ++x) {
                                const std::size_t idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x);
                                if (solidMask[idx] != 0U) continue;
                                const double rx = (static_cast<double>(x) + 0.5) * dx - heatSources[h].centerXMeters;
                                const double ry = (static_cast<double>(y) + 0.5) * dx - heatSources[h].centerYMeters;
                                if (rx * rx + ry * ry <= r2) {
                                    tempField[idx] = heatSources[h].temperatureK;
                                }
                            }
                        }
                    }
                }
                if (std::abs(buoyScale) > 1e-12) {
                    for (int y = 1; y < ny - 1; ++y) {
                        for (int x = 1; x < nx - 1; ++x) {
                            const std::size_t idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x);
                            if (solidMask[idx] != 0U) continue;
                            const double dT = tempField[idx] - tAmb;
                            if (std::abs(dT) < 0.05) continue;
                            double uCur[2]{};
                            const double rhoCur = lattice.get(0, x, y).computeRho();
                            lattice.get(0, x, y).computeU(uCur);
                            const double duY = std::clamp(buoyScale * dT, -0.012, 0.012);
                            uCur[1] = std::clamp(uCur[1] + duY, -0.22, 0.22);
                            lattice.get(0, x, y).iniEquilibrium(rhoCur, uCur);
                        }
                    }
                }
            }

            // 3. Domain boundary conditions
            if (isWindTunnel) {
                const double ramp = std::min(1.0, static_cast<double>(step + 1U) / 40.0);
                for (int y = 1; y < ny - 1; ++y) {
                    const double yn = (static_cast<double>(y) - 0.5) * invH;
                    const double profile = 4.0 * yn * (1.0 - yn);
                    const double asym = 1.0 + 0.02 * std::sin(6.283185307179586 * yn);
                    const double uIn[2]{uInLat * ramp * profile * asym, 0.0};
                    lattice.get(0, 0, y).iniEquilibrium(1.0, uIn);
                    double uPrev[2]{};
                    lattice.get(0, nx - 2, y).computeU(uPrev);
                    lattice.get(0, nx - 1, y).iniEquilibrium(1.0, uPrev);
                }
            } else if (isCavity) {
                const double uLid[2]{uInLat, 0.0};
                for (int x = 1; x < nx - 1; ++x) {
                    lattice.get(0, x, ny - 1).iniEquilibrium(1.0, uLid);
                }
            }

            // 4. LBM collide & stream
            lattice.collideAndStream();

            // 5. Semi-Lagrangian thermal advection + 5-point thermal diffusion
            if (thermalOn) {
                for (int y = 0; y < ny; ++y) {
                    for (int x = 0; x < nx; ++x) {
                        const std::size_t idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x);
                        if (solidMask[idx] != 0U) {
                            tempNext[idx] = tAmb;
                            continue;
                        }
                        double uLat[2]{};
                        lattice.get(0, x, y).computeU(uLat);
                        const double sx = std::clamp(static_cast<double>(x) - uLat[0], 0.0, static_cast<double>(nx - 1));
                        const double sy = std::clamp(static_cast<double>(y) - uLat[1], 0.0, static_cast<double>(ny - 1));
                        const int x0 = static_cast<int>(std::floor(sx));
                        const int y0 = static_cast<int>(std::floor(sy));
                        const int x1 = std::min(x0 + 1, nx - 1);
                        const int y1 = std::min(y0 + 1, ny - 1);
                        const double fx = sx - static_cast<double>(x0);
                        const double fy = sy - static_cast<double>(y0);
                        const double t00 = tempField[static_cast<std::size_t>(y0) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x0)];
                        const double t10 = tempField[static_cast<std::size_t>(y0) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x1)];
                        const double t01 = tempField[static_cast<std::size_t>(y1) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x0)];
                        const double t11 = tempField[static_cast<std::size_t>(y1) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x1)];
                        const double tAdv = (t00 + (t10 - t00) * fx) * (1.0 - fy) + (t01 + (t11 - t01) * fx) * fy;

                        const int xm = std::max(0, x - 1);
                        const int xp = std::min(nx - 1, x + 1);
                        const int ym = std::max(0, y - 1);
                        const int yp = std::min(ny - 1, y + 1);
                        const double tL = tempField[static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(xm)];
                        const double tR = tempField[static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(xp)];
                        const double tB = tempField[static_cast<std::size_t>(ym) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x)];
                        const double tT = tempField[static_cast<std::size_t>(yp) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x)];
                        const double lap = (tL + tR + tB + tT - 4.0 * tempField[idx]);
                        tempNext[idx] = std::clamp(tAdv + diffCoeff * lap, 50.0, 5000.0);
                    }
                }
                tempField.swap(tempNext);
            }
        }
        lattice.setProcessingContext(ProcessingContext::Evaluation);

        // Speed of sound squared in D2Q9 is cs^2 = 1/3 (lattice units)
        const double pScale = (latToVel * latToVel) / 3.0;
        for (int y = 0; y < ny; ++y) {
            for (int x = 0; x < nx; ++x) {
                const std::size_t idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x);
                if (outSolidMask != nullptr) outSolidMask[idx] = solidMask[idx];
                if (outTemperatureK != nullptr) outTemperatureK[idx] = tempField[idx];
                if (solidMask[idx] != 0U) {
                    outUxMps[idx] = 0.0;
                    outUyMps[idx] = 0.0;
                    if (outPressurePa != nullptr) outPressurePa[idx] = 0.0;
                    continue;
                }
                double uLat[2]{};
                const double rho = lattice.get(0, x, y).computeRho();
                lattice.get(0, x, y).computeU(uLat);
                outUxMps[idx] = uLat[0] * latToVel;
                outUyMps[idx] = uLat[1] * latToVel;
                if (outPressurePa != nullptr) {
                    outPressurePa[idx] = (rho - 1.0) * pScale;
                }
            }
        }
        return 0;
    } catch (...) {
        return 3;
    }
}
