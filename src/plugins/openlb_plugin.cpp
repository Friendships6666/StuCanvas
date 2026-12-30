#include "physics_plugin_abi.h"

#include <olb.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fcntl.h>
#include <filesystem>
#include <mutex>
#include <limits>
#include <unistd.h>
#include <unordered_map>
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
int sc_olb_simulate_2d_v2(const ScOlb2dParamsC* params,
                       const ScOlbObstacle2dC* obstacles,
                       const ScOlbHeatSource2dC* heatSources,
                       const ScOlbBlast2dC* blasts,
                       const double* inUxMps,
                       const double* inUyMps,
                       double* outUxMps,
                       double* outUyMps,
                       double* outPressurePa,
                       double* outTemperatureK,
                       std::uint8_t* outSolidMask,
                       const ScOlbInitial2dC* initial) {
    using namespace olb;
    if (params == nullptr || inUxMps == nullptr || inUyMps == nullptr ||
        outUxMps == nullptr || outUyMps == nullptr ||
        params->nx < 4U || params->ny < 4U || params->nx > 2147483647U / params->ny ||
        (params->obstacleCount && !obstacles) || (params->heatSourceCount && !heatSources) ||
        (params->blastCount && !blasts) || params->boundaryMode > 3 || params->turbulenceModel > 1 ||
        !std::isfinite(params->dxMeters + params->dtSeconds + params->viscosityM2ps) ||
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
        // Reference density is 1 kg/m^3. D2Q9 gauge pressure = (rho-1)*cs².
        const double pScale = latToVel * latToVel / 3.0;
        if (!(pScale > 0) || !std::isfinite(pScale)) return 2;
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
                const auto idx = static_cast<std::size_t>(y)*params->nx + static_cast<std::size_t>(x);
                bool solid = (initial && initial->solidMask && initial->solidMask[idx]) ||
                             (isPeriodic && !params->periodicX && (x == 0 || x == nx-1)) ||
                             (isPeriodic && !params->periodicY && (y == 0 || y == ny-1)) ||
                             isInsideObstacle(wx, wy, obstacles, params->obstacleCount);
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
                params->smagorinskyConstant);
        } else {
            lattice.defineDynamics<BGKdynamics>(geometry, 1);
        }
        lattice.defineDynamics<BounceBack>(geometry, 2);
        lattice.setParameter<descriptors::OMEGA>(omega);

        const double tAmb = params->ambientTempK;
        const bool thermalOn = (initial && initial->temperatureK) || (params->enableThermal != 0U) ||
                               (params->heatSourceCount > 0U) ||
                               (params->blastCount > 0U);
        std::vector<double> tempField(nCells, tAmb);
        std::vector<double> tempNext(thermalOn ? nCells : 0, 0.0);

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
                const double uLat[2]{ux * velToLat, uy * velToLat};
                if (std::hypot(uLat[0], uLat[1]) > 0.25) return 5;
                const double rho = initial && initial->gaugePressurePa ? 1 + initial->gaugePressurePa[idx]/pScale : 1;
                if (initial && initial->temperatureK) tempField[idx] = initial->temperatureK[idx];
                if (!(rho > 0 && tempField[idx] > 0) || !std::isfinite(rho + tempField[idx])) return 2;
                lattice.get(0, x, y).iniEquilibrium(rho, uLat);
            }
        }
        lattice.initialize();

        const bool wrapX = isPeriodic && params->periodicX;
        const bool wrapY = isPeriodic && params->periodicY;
        const double uInLatRaw = params->inletVelocityMps * velToLat;
        if ((isWindTunnel || isCavity) && std::abs(uInLatRaw) > 0.22) {
            return 5; // Inlet lattice Mach number exceeds BGK stability limit (refuse silent velocity clamping)
        }
        const double uInLat = uInLatRaw;
        const double invH = 1.0 / static_cast<double>(std::max(1, ny - 2));
        const double rawDiffCoeff = std::max(0.0, params->thermalDiffusivityM2ps) * dt / (dx * dx);
        if (!std::isfinite(rawDiffCoeff) || rawDiffCoeff > 0.2 * (std::numeric_limits<int>::max() - 1))
            return 6;
        const int diffSubSteps = (rawDiffCoeff > 0.0)
                                     ? std::max(1, static_cast<int>(std::ceil(4.0 * rawDiffCoeff / 0.8)))
                                     : 0;
        const double diffSubCoeff = (diffSubSteps > 0) ? (rawDiffCoeff / static_cast<double>(diffSubSteps)) : 0.0;
        const double buoyScale = params->gravityMps2 * params->thermalExpansionPerK * dt * velToLat;

        if (!std::isfinite(buoyScale)) return 2;
        // Rasterize persistent sources once. Minimum-image distances also
        // cover sources straddling a periodic edge or corner without duplicates.
        auto delta = [dx](int i, double center, int n, bool periodic) {
            const double d = (i + 0.5)*dx - center;
            return periodic ? std::remainder(d, n*dx) : d;
        };
        std::vector<std::pair<std::size_t, double>> heaters;
        for (std::uint32_t h = 0; h < params->heatSourceCount; ++h) {
            const auto& src = heatSources[h];
            std::vector<int> columns;
            for (int x = 0; x < nx; ++x)
                if (std::abs(delta(x,src.centerXMeters,nx,wrapX)) <= src.radiusMeters) columns.push_back(x);
            for (int y = 0; y < ny; ++y) {
                const double ry = delta(y,src.centerYMeters,ny,wrapY);
                if (std::abs(ry) > src.radiusMeters) continue;
                for (const int x : columns) {
                    const auto idx = static_cast<std::size_t>(y)*params->nx + static_cast<std::size_t>(x);
                    if (!solidMask[idx] && std::hypot(delta(x,src.centerXMeters,nx,wrapX),ry) <= src.radiusMeters)
                        tempNext[idx] = src.temperatureK;
                }
            }
        }
        // Reuse the advection scratch buffer to coalesce overlapping heaters.
        // The last source wins, just as in sequential application.
        if (params->heatSourceCount) {
            for (std::size_t i = 0; i < nCells; ++i)
                if (tempNext[i] > 0) heaters.emplace_back(i, tempNext[i]);
        }
        const auto imposeTemperature = [&] {
            for (const auto& [idx, temp] : heaters) tempField[idx] = temp;
        };
        // Pre-validate and group timed blasts by stepIndex so per-step lookup is O(1)
        std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> blastsByStep;
        if (blasts != nullptr && params->blastCount > 0U) {
            for (std::uint32_t b = 0; b < params->blastCount; ++b) {
                if (!(blasts[b].radiusMeters > 0.0) ||
                    !std::isfinite(blasts[b].radiusMeters + blasts[b].centerXMeters + blasts[b].centerYMeters +
                                   blasts[b].radialSpeedMps + blasts[b].densityJump + blasts[b].peakTemperatureK)) {
                    return 1;
                }
                blastsByStep[blasts[b].stepIndex].push_back(b);
            }
        }
        for (std::uint32_t step = 0; step < params->iterations; ++step) {
            // 1. Timed blast / shockwave impulses (step-indexed + bounding-box clipped)
            if (auto itB = blastsByStep.find(step); itB != blastsByStep.end()) {
                for (const std::uint32_t b : itB->second) {
                    const double r0 = blasts[b].radiusMeters;
                    const double cut = r0 * 2.5;
                    const double vMaxLat = blasts[b].radialSpeedMps * velToLat;
                    const double dRhoMax = blasts[b].densityJump;
                    const int xMin = wrapX ? 0 : std::max(0, static_cast<int>(std::floor((blasts[b].centerXMeters - cut) / dx)) - 1);
                    const int xMax = wrapX ? (nx - 1) : std::min(nx - 1, static_cast<int>(std::ceil((blasts[b].centerXMeters + cut) / dx)) + 1);
                    const int yMin = wrapY ? 0 : std::max(0, static_cast<int>(std::floor((blasts[b].centerYMeters - cut) / dx)) - 1);
                    const int yMax = wrapY ? (ny - 1) : std::min(ny - 1, static_cast<int>(std::ceil((blasts[b].centerYMeters + cut) / dx)) + 1);
                    for (int y = yMin; y <= yMax; ++y) {
                        for (int x = xMin; x <= xMax; ++x) {
                            const std::size_t idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x);
                            if (solidMask[idx] != 0U) continue;
                            const double rx = delta(x, blasts[b].centerXMeters, nx, wrapX);
                            const double ry = delta(y, blasts[b].centerYMeters, ny, wrapY);
                            const double dist = std::hypot(rx, ry);
                            if (dist <= cut) {
                                const double w = std::exp(-(dist / r0) * (dist / r0));
                                double uCur[2]{};
                                const double rhoCur = lattice.get(0, x, y).computeRho();
                                lattice.get(0, x, y).computeU(uCur);
                                // Normalize q*exp(-q²) to unit peak at q=1/sqrt(2).
                                const double scale = std::sqrt(2.0 * std::exp(1.0)) * vMaxLat * w;
                                uCur[0] += (rx / r0) * scale;
                                uCur[1] += (ry / r0) * scale;
                                const double rhoNew = rhoCur + dRhoMax * w;
                                if (!(rhoNew > 0) || !std::isfinite(rhoNew) || std::hypot(uCur[0], uCur[1]) > 0.25) return 8;
                                lattice.get(0, x, y).defineRhoU(rhoNew, uCur);
                                tempField[idx] = std::max(tempField[idx], tAmb + (blasts[b].peakTemperatureK - tAmb) * w);
                            }
                        }
                    }
                }
            }

            // 2. Persistent heat sources (bounding-box clipped O(covered cells)) + Boussinesq thermal buoyancy coupling
            if (thermalOn) {
                imposeTemperature();
                if (buoyScale != 0) {
                    for (int y = wrapY ? 0 : 1; y < (wrapY ? ny : ny - 1); ++y) {
                        for (int x = wrapX ? 0 : 1; x < (wrapX ? nx : nx - 1); ++x) {
                            const std::size_t idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x);
                            if (solidMask[idx] != 0U) continue;
                            const double dT = tempField[idx] - tAmb;
                            if (dT == 0) continue;
                            double uCur[2]{};
                            lattice.get(0, x, y).computeU(uCur);
                            uCur[1] += buoyScale * dT;
                            if (!std::isfinite(uCur[1]) || std::abs(uCur[1]) > 0.25) return 8;
                            // Shift momentum without erasing the non-equilibrium viscous stress.
                            lattice.get(0, x, y).defineU(uCur);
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
                    const auto row = static_cast<std::size_t>(y) * nx;
                    if (!solidMask[row]) {
                        const double uIn[2]{uInLat * ramp * profile, 0.0};
                        lattice.get(0, 0, y).iniEquilibrium(1.0, uIn);
                    }
                    if (solidMask[row + nx - 1]) continue;
                    double uPrev[2]{};
                    if (!solidMask[row + nx - 2])
                        lattice.get(0, nx - 2, y).computeU(uPrev);
                    lattice.get(0, nx - 1, y).iniEquilibrium(1.0, uPrev);
                }
            } else if (isCavity) {
                const double uLid[2]{uInLat, 0.0};
                for (int x = 1; x < nx - 1; ++x) {
                    if (solidMask[static_cast<std::size_t>(ny - 1) * nx + x]) continue;
                    lattice.get(0, x, ny - 1).iniEquilibrium(1.0, uLid);
                }
            }

            // 4. LBM collide & stream
            lattice.collideAndStream();

            // 5. Operator-split thermal transport:
            //    (a) strictly convex bilinear semi-Lagrangian advection (preserves [min, max]),
            //    (b) sub-stepped 5-point diffusion with center weight (1 - 4*diffSubCoeff) >= 0.20 > 0
            //        (strictly satisfies discrete maximum principle — never undershoots or overshoots).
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
                        if (!std::isfinite(uLat[0]) || !std::isfinite(uLat[1])) return 7;
                        auto backtrace = [](double coord, int n, bool wrap) {
                            if (!wrap) return std::clamp(coord, 0.0, static_cast<double>(n - 1));
                            const double r = std::fmod(coord, static_cast<double>(n));
                            return r < 0.0 ? r + n : r;
                        };
                        const double sx = backtrace(x - uLat[0], nx, wrapX);
                        const double sy = backtrace(y - uLat[1], ny, wrapY);
                        const int x0 = std::min(static_cast<int>(sx), nx - 1);
                        const int y0 = std::min(static_cast<int>(sy), ny - 1);
                        const int x1 = wrapX ? (x0 + 1) % nx : std::min(x0 + 1, nx - 1);
                        const int y1 = wrapY ? (y0 + 1) % ny : std::min(y0 + 1, ny - 1);
                        const double fx = sx - static_cast<double>(x0);
                        const double fy = sy - static_cast<double>(y0);
                        const double t00 = tempField[static_cast<std::size_t>(y0) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x0)];
                        const double t10 = tempField[static_cast<std::size_t>(y0) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x1)];
                        const double t01 = tempField[static_cast<std::size_t>(y1) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x0)];
                        const double t11 = tempField[static_cast<std::size_t>(y1) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x1)];
                        tempNext[idx] = (t00 + (t10 - t00) * fx) * (1.0 - fy) + (t01 + (t11 - t01) * fx) * fy;
                    }
                }
                tempField.swap(tempNext);
                imposeTemperature();
                for (int sub = 0; sub < diffSubSteps; ++sub) {
                    for (int y = 0; y < ny; ++y) {
                        const int ym = (y > 0 ? y - 1 : (wrapY ? ny - 1 : 0));
                        const int yp = (y + 1 < ny ? y + 1 : (wrapY ? 0 : ny - 1));
                        for (int x = 0; x < nx; ++x) {
                            const std::size_t idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x);
                            if (solidMask[idx] != 0U) {
                                tempNext[idx] = tAmb;
                                continue;
                            }
                            const int xm = (x > 0 ? x - 1 : (wrapX ? nx - 1 : 0));
                            const int xp = (x + 1 < nx ? x + 1 : (wrapX ? 0 : nx - 1));
                            const double tC = tempField[idx];
                            const double tL = tempField[static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(xm)];
                            const double tR = tempField[static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(xp)];
                            const double tB = tempField[static_cast<std::size_t>(ym) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x)];
                            const double tT = tempField[static_cast<std::size_t>(yp) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x)];
                            tempNext[idx] = tC + diffSubCoeff * (tL + tR + tB + tT - 4.0 * tC);
                        }
                    }
                    tempField.swap(tempNext);
                    imposeTemperature();
                }
            }
        }
        lattice.setProcessingContext(ProcessingContext::Evaluation);

        // Speed of sound squared in D2Q9 is cs^2 = 1/3 (lattice units)
        for (int y = 0; y < ny; ++y) {
            for (int x = 0; x < nx; ++x) {
                const std::size_t idx = static_cast<std::size_t>(y) * static_cast<std::size_t>(nx) + static_cast<std::size_t>(x);
                if (outSolidMask != nullptr) outSolidMask[idx] = solidMask[idx];
                if (!(tempField[idx] > 0) || !std::isfinite(tempField[idx])) return 7;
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
                if (!(rho > 0) || !std::isfinite((rho-1)*pScale) ||
                    !std::isfinite(outUxMps[idx]) || !std::isfinite(outUyMps[idx])) return 7;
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
    return sc_olb_simulate_2d_v2(params, obstacles, heatSources, blasts, inUxMps, inUyMps,
                                 outUxMps, outUyMps, outPressurePa, outTemperatureK, outSolidMask, nullptr);
}
