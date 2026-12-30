module;

#include "plugins/physics_plugin_abi.h"

#include "detail_reflect_hash.h"
#include <zstd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <pwd.h>
#include <regex>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <cerrno>
#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#include <unordered_map>
#include <vector>
#include <type_traits>

module stucanvas.storm;

#include "storm_solver_process.h"


#include "storm_multiphysics_internal.h"
#include "storm_foam_field.h"

namespace stucanvas::storm {
// ============================================================================
// OpenFoamScene2D (FBIP + Isolated Subprocess + Zstd Cross-Process Cache)
// ============================================================================

bool openFoamBackendAvailable() noexcept {
    return !findOpenFoamPrefix().empty();
}

struct OpenFoamScene2D::Data {
    std::uint32_t nx{8U};
    std::uint32_t ny{16U};
    double dxMeters{0.01};
    double dtSeconds{0.0005};
    double viscosityM2ps{0.02};
    FoamBoundaryMode boundaryMode{FoamBoundaryMode::PeriodicShear};
    FoamSolverKind solverKind{FoamSolverKind::IcoFoam};
    FoamTurbulenceModel turbulenceModel{FoamTurbulenceModel::Laminar};
    double lidVelocityMps{1.0};
    double hotWallTempK{340.0};
    double coldWallTempK{290.0};
    double ambientTempK{300.0};
    double blastCenterXMeters{0.32};
    double blastCenterYMeters{0.32};
    double blastRadiusMeters{0.08};
    double blastPeakPressurePa{3.5e5};
    double blastPeakTempK{1200.0};
    bool importedVelocity{};
    std::vector<double> initUxMps{};
    std::vector<double> initUyMps{}, initPressure{}, initTemperature{};
    std::optional<double> pressureDatumPa{};
    bool explicitViscosity{false};
    PhysicsCachePolicy cachePolicy{};

    [[nodiscard]] MpHash128 computeHash(std::uint32_t iterations) const {
        stucanvas::reflect::ReflectHasher h;
        h.add(kMpVersion);
        h.add(kBackendFoam2D);
        h.add(*this);
        h.add(iterations);
        return h.finish128();
    }
};

OpenFoamScene2D::OpenFoamScene2D() : data_(std::make_shared<Data>()) {}

OpenFoamScene2D OpenFoamScene2D::thermalConvectionCavity(std::uint32_t nx,
                                                         std::uint32_t ny,
                                                         double dxMeters,
                                                         double hotWallTempK,
                                                         double coldWallTempK) {
    return OpenFoamScene2D{}
        .withGrid(nx, ny, dxMeters)
        .withTimeStep(0.01)
        .withViscosity(1.5e-5)
        .withBoundaryMode(FoamBoundaryMode::ClosedBox)
        .withSolver(FoamSolverKind::BuoyantBoussinesq)
        .withThermalWalls(hotWallTempK, coldWallTempK, 0.5 * (hotWallTempK + coldWallTempK));
}

OpenFoamScene2D OpenFoamScene2D::compressibleBlastWave(std::uint32_t nx,
                                                       std::uint32_t ny,
                                                       double dxMeters,
                                                       double peakPressurePa,
                                                       double peakTempK) {
    const double W = static_cast<double>(nx) * dxMeters;
    const double H = static_cast<double>(ny) * dxMeters;
    return OpenFoamScene2D{}
        .withGrid(nx, ny, dxMeters)
        .withTimeStep(1.5e-5)
        .withBoundaryMode(FoamBoundaryMode::ClosedBox)
        .withSolver(FoamSolverKind::SonicBlast)
        .withBlastRegion(0.5 * W, 0.5 * H, std::min(W, H) * 0.14, peakPressurePa, peakTempK);
}

OpenFoamScene2D::Data& OpenFoamScene2D::ensureUnique() {
    if (!data_) data_ = std::make_shared<Data>();
    else if (data_.use_count() > 1L) data_ = std::make_shared<Data>(*data_);
    return *const_cast<Data*>(data_.get());
}

OpenFoamScene2D OpenFoamScene2D::withGrid(this OpenFoamScene2D self,
                                          std::uint32_t nx,
                                          std::uint32_t ny,
                                          double dxMeters) {
    auto& d = self.ensureUnique();
    checkImportedGrid(d.importedVelocity || !d.initPressure.empty() || !d.initTemperature.empty(),
                      d.nx,d.ny,d.dxMeters,nx,ny,dxMeters);
    d.nx = nx;
    d.ny = ny;
    d.dxMeters = dxMeters;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withTimeStep(this OpenFoamScene2D self, double dtSeconds) {
    self.ensureUnique().dtSeconds = dtSeconds;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withViscosity(this OpenFoamScene2D self, double kinematicViscosityM2ps) {
    auto& d = self.ensureUnique();
    d.viscosityM2ps = kinematicViscosityM2ps;
    d.explicitViscosity = true;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withBoundaryMode(this OpenFoamScene2D self, FoamBoundaryMode mode) {
    self.ensureUnique().boundaryMode = mode;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withSolver(this OpenFoamScene2D self, FoamSolverKind solver) {
    self.ensureUnique().solverKind = solver;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withTurbulence(this OpenFoamScene2D self, FoamTurbulenceModel model) {
    self.ensureUnique().turbulenceModel = model;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withLidVelocity(this OpenFoamScene2D self, double lidVelocityMps) {
    self.ensureUnique().lidVelocityMps = lidVelocityMps;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withThermalWalls(this OpenFoamScene2D self,
                                                  double hotTempK,
                                                  double coldTempK,
                                                  double ambientTempK) {
    auto& d = self.ensureUnique();
    d.hotWallTempK = hotTempK;
    d.coldWallTempK = coldTempK;
    d.ambientTempK = ambientTempK;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withBlastRegion(this OpenFoamScene2D self,
                                                 double centerXMeters,
                                                 double centerYMeters,
                                                 double radiusMeters,
                                                 double peakPressurePa,
                                                 double peakTempK) {
    auto& d = self.ensureUnique();
    d.blastCenterXMeters = centerXMeters;
    d.blastCenterYMeters = centerYMeters;
    d.blastRadiusMeters = radiusMeters;
    d.blastPeakPressurePa = peakPressurePa;
    d.blastPeakTempK = peakTempK;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withInitialVelocity(this OpenFoamScene2D self,
                                                     std::vector<double> uxMps,
                                                     std::vector<double> uyMps) {
    auto& d = self.ensureUnique();
    d.importedVelocity = false;
    d.initUxMps = std::move(uxMps);
    d.initUyMps = std::move(uyMps);
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withInitialField(this OpenFoamScene2D self, const VelocityField2D& field) {
    if ((!field.solidMask.empty() && field.solidMask.size() != field.cellCount()) ||
        std::ranges::any_of(field.solidMask, [](auto v){ return v != 0; }))
        throw std::invalid_argument("OpenFOAM 2D: rectangular mesh cannot represent a solid mask");
    auto& d = self.ensureUnique();
    d.importedVelocity = !field.uxMps.empty() || !field.uyMps.empty();
    d.nx = field.nx;
    d.ny = field.ny;
    d.dxMeters = field.dxMeters;
    d.initUxMps = field.uxMps;
    d.initUyMps = field.uyMps;
    d.initPressure = field.pressurePa;
    d.pressureDatumPa=field.pressureDatumPa;
    d.initTemperature = field.temperatureK;
    return self;
}

OpenFoamScene2D OpenFoamScene2D::withCache(this OpenFoamScene2D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

std::string OpenFoamScene2D::contentHashHex(std::uint32_t iterations) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    return d.computeHash(iterations).toHex();
}

VelocityField2D OpenFoamScene2D::simulate(std::uint32_t iterations) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    if ((d.solverKind == FoamSolverKind::BuoyantBoussinesq || d.solverKind == FoamSolverKind::SonicBlast) &&
        d.boundaryMode != FoamBoundaryMode::ClosedBox) {
        throw std::invalid_argument(
            "OpenFoamScene2D::simulate: BuoyantBoussinesq and SonicBlast require FoamBoundaryMode::ClosedBox");
    }
    if (d.nx<2 || d.ny<2 || d.nx>2147483647U/d.ny || !(d.dxMeters>0 && d.dtSeconds>0 && d.viscosityM2ps>0) ||
        !std::isfinite(d.dxMeters*(double(d.nx)+d.ny) + d.dtSeconds*std::max(1U,iterations) + d.viscosityM2ps) ||
        !std::isfinite(d.lidVelocityMps) || d.solverKind>FoamSolverKind::SonicBlast ||
        d.boundaryMode>FoamBoundaryMode::ClosedBox || d.turbulenceModel>FoamTurbulenceModel::SmagorinskyLES)
        throw std::invalid_argument("OpenFOAM 2D: invalid grid, time step, transport, solver or boundary");
    if (d.solverKind != FoamSolverKind::PimpleFoam && d.turbulenceModel!=FoamTurbulenceModel::Laminar)
        throw std::invalid_argument("OpenFOAM 2D: select PimpleFoam to enable RANS or LES");
    const bool sonic = d.solverKind == FoamSolverKind::SonicBlast;
    const bool buoyant = d.solverKind == FoamSolverKind::BuoyantBoussinesq;
    const auto count = static_cast<std::size_t>(d.nx)*d.ny;
    const double datum=sonic ? 0.0 : kGaugeDatumPa;
    auto pressure=d.initPressure;
    rebasePressure(pressure,d.pressureDatumPa,datum);
    validateInitialComponents(count,d.initUxMps,d.initUyMps,pressure,d.initTemperature);
    if (!sonic && !buoyant && std::ranges::any_of(d.initTemperature,
            [&](double t){ return t != d.initTemperature.front(); }))
        throw std::invalid_argument("OpenFOAM 2D: nonuniform initial temperature requires a thermal solver");
    if (!(d.ambientTempK>0 && d.coldWallTempK>0 && d.hotWallTempK>0) ||
        !std::isfinite(d.ambientTempK+d.coldWallTempK+d.hotWallTempK))
        throw std::invalid_argument("OpenFOAM 2D: invalid absolute temperature");
    // Same density ratio as the generated transportProperties and p_rgh conversion.
    const auto densityRatio=[&](double t){ return 1-3.3e-3*(t-d.ambientTempK); };
    const auto badDensity=[&](double t){ return !(densityRatio(t)>0); };
    if (buoyant && (badDensity(d.hotWallTempK) || badDensity(d.coldWallTempK) ||
                    std::ranges::any_of(d.initTemperature,badDensity)))
        throw std::invalid_argument("OpenFOAM: non-positive Boussinesq density at wall or initial cell");
    const auto validOutput=[&](const VelocityField2D& f) {
        return (!sonic || std::ranges::all_of(f.pressurePa,[](double p){return p>0;})) &&
               (!(sonic || buoyant) || f.temperatureK.size()==count) &&
               (!buoyant || std::ranges::none_of(f.temperatureK,badDensity));
    };
    if (sonic && (!(d.blastRadiusMeters>0 && d.blastPeakPressurePa>0 && d.blastPeakTempK>0) ||
        !std::isfinite(d.blastCenterXMeters) || !std::isfinite(d.blastCenterYMeters) ||
        !std::isfinite(d.blastRadiusMeters+d.blastPeakPressurePa+d.blastPeakTempK) ||
        std::ranges::any_of(pressure, [](double p){ return p<=0; })))
        throw std::invalid_argument("OpenFOAM 2D: invalid blast or absolute pressure");
    const MpHash128 hash = d.computeHash(iterations);
    const auto cachePath = resolveMpCacheRoot(d.cachePolicy.cacheDirectory) / "foam2d" / (hash.toHex() + ".scpc");

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readMpBlob(cachePath, kBackendFoam2D, hash, raw)) {
            VelocityField2D cached{};
            if (deserializeVelocityField2D(raw, cached) && cached.nx==d.nx && cached.ny==d.ny &&
                cached.dxMeters==d.dxMeters && validOutput(cached)) {
                cached.pressureDatumPa=datum;
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    const auto foamPrefix = findOpenFoamPrefix();
    if (foamPrefix.empty()) {
        throw std::runtime_error("OpenFoamScene2D::simulate: OpenFOAM binaries not found under third_party/physics_deps/foam/usr");
    }

    static std::atomic<std::uint64_t> caseSeq{0};
    const std::filesystem::path caseDir =
        std::filesystem::temp_directory_path() /
        ("stucanvas_foam_" + std::to_string(static_cast<unsigned long long>(::getpid())) + "_" +
         std::to_string(caseSeq.fetch_add(1U, std::memory_order_relaxed)));

    if (!std::filesystem::create_directory(caseDir))
        throw std::runtime_error("OpenFOAM: case directory already exists");
    struct DirGuard {
        std::filesystem::path p;
        ~DirGuard() {
            std::error_code ec;
            std::filesystem::remove_all(p, ec);
        }
    } guard{caseDir};

    auto writeFoamFile = [&](std::string_view rel, std::string_view kind, std::string_view body) {
        const auto dest = caseDir / std::string(rel);
        std::filesystem::create_directories(dest.parent_path());
        std::ofstream out(dest);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out << "FoamFile\n{ version 2.0; format ascii; class " << kind << "; object " << dest.filename().string() << "; }\n"
            << body << "\n";
        out.close();
    };

    const double endTime = static_cast<double>(iterations) * d.dtSeconds;
    const std::size_t cells = static_cast<std::size_t>(d.nx) * d.ny;
    std::vector<double> inUx = d.initUxMps;
    std::vector<double> inUy = d.initUyMps;
    inUx.resize(cells, 0.0);
    inUy.resize(cells, 0.0);

    auto scalarInit = [](const std::vector<double>& field, double fallback) {
        std::ostringstream ss;
        ss << std::setprecision(16) << "internalField ";
        if (field.empty()) ss << "uniform " << fallback;
        else {
            ss << "nonuniform List<scalar> " << field.size() << "\n(\n";
            for (double v : field) ss << v << "\n";
            ss << ")";
        }
        ss << ";\n";
        return ss.str();
    };
    auto writeVelocity = [&](std::string_view boundary) {
        std::ostringstream ss;
        ss << std::setprecision(16) << "dimensions [0 1 -1 0 0 0 0];\n"
           << "internalField nonuniform List<vector> " << cells << "\n(\n";
        for (std::size_t i=0; i<cells; ++i) ss << "(" << inUx[i] << " " << inUy[i] << " 0)\n";
        ss << ");\n" << boundary;
        writeFoamFile("0/U","volVectorField",ss.str());
    };
    const char* solverApp = "icoFoam";
    if (d.solverKind == FoamSolverKind::PimpleFoam) solverApp = "pimpleFoam";
    else if (d.solverKind == FoamSolverKind::BuoyantBoussinesq) solverApp = "buoyantBoussinesqPimpleFoam";
    else if (d.solverKind == FoamSolverKind::SonicBlast) solverApp = "rhoCentralFoam";

    {
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "application " << solverApp << ";\nstartFrom startTime; startTime 0; stopAt endTime; endTime " << endTime
           << ";\ndeltaT " << d.dtSeconds << "; writeControl timeStep; writeInterval " << std::max(1U, iterations)
           << "; writePrecision 16; timePrecision 15; adjustTimeStep no; maxCo 1; maxDeltaT 1;\n";
        writeFoamFile("system/controlDict", "dictionary", ss.str());
    }
    const bool isCavity = (d.boundaryMode == FoamBoundaryMode::LidDrivenCavity);
    const bool isClosedBox = (d.boundaryMode == FoamBoundaryMode::ClosedBox);
    {
        std::ostringstream ss;
        ss << std::setprecision(16)
           << "scale " << d.dxMeters << ";\n"
           << "vertices ((0 0 0) (" << d.nx << " 0 0) (" << d.nx << " " << d.ny << " 0) (0 " << d.ny << " 0)\n"
           << "          (0 0 1) (" << d.nx << " 0 1) (" << d.nx << " " << d.ny << " 1) (0 " << d.ny << " 1));\n"
           << "blocks (hex (0 1 2 3 4 5 6 7) (" << d.nx << " " << d.ny << " 1) simpleGrading (1 1 1));\n"
           << "edges ();\n"
           << "boundary (\n";
        if (isClosedBox) {
            ss << " hotWall { type wall; faces ((0 4 7 3)); }\n"
               << " coldWall { type wall; faces ((1 2 6 5)); }\n"
               << " topBottom { type wall; faces ((3 7 6 2) (1 5 4 0)); }\n"
               << " ends { type empty; faces ((0 3 2 1) (4 5 6 7)); }\n";
        } else if (isCavity) {
            ss << " movingWall { type wall; faces ((3 7 6 2)); }\n"
               << " fixedWalls { type wall; faces ((0 4 7 3) (2 6 5 1) (1 5 4 0)); }\n"
               << " ends { type empty; faces ((0 3 2 1) (4 5 6 7)); }\n";
        } else {
            ss << " left { type cyclic; neighbourPatch right; faces ((0 4 7 3)); }\n"
               << " right { type cyclic; neighbourPatch left; faces ((1 2 6 5)); }\n"
               << " low { type cyclic; neighbourPatch high; faces ((0 1 5 4)); }\n"
               << " high { type cyclic; neighbourPatch low; faces ((3 7 6 2)); }\n"
               << " ends { type empty; faces ((0 3 2 1) (4 5 6 7)); }\n";
        }
        ss << ");\n";
        writeFoamFile("system/blockMeshDict", "dictionary", ss.str());
    }

    if (d.solverKind == FoamSolverKind::SonicBlast) {
        writeFoamFile("system/fvSchemes", "dictionary",
                      "fluxScheme Kurganov;\n"
                      "ddtSchemes { default Euler; }\n"
                      "gradSchemes { default Gauss linear; }\n"
                      "divSchemes { default none; div(tauMC) Gauss linear; }\n"
                      "laplacianSchemes { default Gauss linear orthogonal; }\n"
                      "interpolationSchemes { default linear; reconstruct(rho) vanLeer; reconstruct(U) vanLeerV; reconstruct(T) vanLeer; }\n"
                      "snGradSchemes { default orthogonal; }\n");
        writeFoamFile("system/fvSolution", "dictionary",
                      "solvers {\n"
                      "  \"(rho|rhoU|rhoE)\" { solver diagonal; }\n"
                      "  U { solver smoothSolver; smoother GaussSeidel; nSweeps 2; tolerance 1e-8; relTol 0; }\n"
                      "  e { $U; }\n"
                      "}\n");
        // Constant dynamic viscosity, calibrated at 100 kPa and ambient T
        // for the same perfect-gas molar mass as thermophysicalProperties.
        const double mu = d.explicitViscosity ? d.viscosityM2ps * 1e5 * 0.0289 / (8.314462618*d.ambientTempK) : 1.8e-5;
        if (!(mu>0) || !std::isfinite(mu)) throw std::invalid_argument("OpenFOAM: unrepresentable gas viscosity");
        std::ostringstream thermo;
        thermo << std::setprecision(16)
               << "thermoType { type hePsiThermo; mixture pureMixture; transport const; thermo hConst; equationOfState perfectGas; specie specie; energy sensibleInternalEnergy; }\n"
               << "mixture { specie { molWeight 28.9; } thermodynamics { Cp 1005; Hf 0; } transport { mu " << mu << "; Pr 0.71; } }\n";
        writeFoamFile("constant/thermophysicalProperties","dictionary",thermo.str());
        writeFoamFile("constant/turbulenceProperties", "dictionary", "simulationType laminar;\n");
        writeVelocity("boundaryField { hotWall { type slip; } coldWall { type slip; } topBottom { type slip; } ends { type empty; } }\n");
        {
            std::ostringstream pss, tss;
            pss << std::setprecision(16) << "dimensions [1 -1 -2 0 0 0 0];\ninternalField nonuniform List<scalar> " << cells << "\n(\n";
            tss << std::setprecision(16) << "dimensions [0 0 0 1 0 0 0];\ninternalField nonuniform List<scalar> " << cells << "\n(\n";
            const double r0 = d.blastRadiusMeters;
            for (std::uint32_t j = 0U; j < d.ny; ++j) {
                const double cy = (static_cast<double>(j) + 0.5) * d.dxMeters;
                for (std::uint32_t i = 0U; i < d.nx; ++i) {
                    const double cx = (static_cast<double>(i) + 0.5) * d.dxMeters;
                    const double dist = std::hypot(cx - d.blastCenterXMeters, cy - d.blastCenterYMeters);
                    const double w = std::exp(-(dist/r0)*(dist/r0));
                    const auto idx = static_cast<std::size_t>(j)*d.nx+i;
                    pss << (pressure.empty() ? std::lerp(1e5,d.blastPeakPressurePa,w) : pressure[idx]) << "\n";
                    tss << (d.initTemperature.empty() ? std::lerp(d.ambientTempK,d.blastPeakTempK,w) : d.initTemperature[idx]) << "\n";
                }
            }
            pss << ");\nboundaryField { hotWall { type zeroGradient; } coldWall { type zeroGradient; } topBottom { type zeroGradient; } ends { type empty; } }\n";
            tss << ");\nboundaryField { hotWall { type zeroGradient; } coldWall { type zeroGradient; } topBottom { type zeroGradient; } ends { type empty; } }\n";
            writeFoamFile("0/p", "volScalarField", pss.str());
            writeFoamFile("0/T", "volScalarField", tss.str());
        }
    } else if (d.solverKind == FoamSolverKind::BuoyantBoussinesq) {
        writeFoamFile("system/fvSchemes", "dictionary",
                      "ddtSchemes { default Euler; }\n"
                      "gradSchemes { default Gauss linear; }\n"
                      "divSchemes { default none; div(phi,U) Gauss upwind; div(phi,T) Gauss upwind; div((nuEff*dev2(T(grad(U))))) Gauss linear; }\n"
                      "laplacianSchemes { default Gauss linear orthogonal; }\n"
                      "interpolationSchemes { default linear; }\n"
                      "snGradSchemes { default orthogonal; }\n");
        writeFoamFile("system/fvSolution", "dictionary",
                      "solvers {\n"
                      "  p_rgh { solver PCG; preconditioner DIC; tolerance 1e-8; relTol 0.01; }\n"
                      "  p_rghFinal { $p_rgh; relTol 0; }\n"
                      "  U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol 0; }\n"
                      "  UFinal { $U; }\n"
                      "  T { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol 0; }\n"
                      "  TFinal { $T; }\n"
                      "}\n"
                      "PIMPLE { momentumPredictor no; nOuterCorrectors 1; nCorrectors 2; nNonOrthogonalCorrectors 0; pRefCell 0; pRefValue 0; }\n");
        writeFoamFile("constant/g", "uniformDimensionedVectorField", "dimensions [0 1 -2 0 0 0 0];\nvalue (0 -9.81 0);\n");
        {
            std::ostringstream ss;
            ss << std::setprecision(16)
               << "transportModel Newtonian;\n"
               << "nu [0 2 -1 0 0 0 0] " << d.viscosityM2ps << ";\n"
               << "beta [0 0 0 -1 0 0 0] 3.3e-03;\n"
               << "TRef [0 0 0 1 0 0 0] " << d.ambientTempK << ";\n"
               << "Pr [0 0 0 0 0 0 0] 0.71;\n"
               << "Prt [0 0 0 0 0 0 0] 0.85;\n";
            writeFoamFile("constant/transportProperties", "dictionary", ss.str());
        }
        writeFoamFile("constant/turbulenceProperties", "dictionary", "simulationType laminar;\n");
        writeVelocity("boundaryField { hotWall { type noSlip; } coldWall { type noSlip; } topBottom { type noSlip; } ends { type empty; } }\n");
        auto reducedPressure = pressure;
        for (std::size_t i=0; i<reducedPressure.size(); ++i) {
            const double t = d.initTemperature.empty() ? d.ambientTempK : d.initTemperature[i];
            const double gh = -9.81 * (double(i/d.nx)+0.5) * d.dxMeters;
            reducedPressure[i] -= densityRatio(t)*gh;
        }
        writeFoamFile("0/p_rgh", "volScalarField",
                      "dimensions [0 2 -2 0 0 0 0];\n" + scalarInit(reducedPressure,0) +
                      "boundaryField { hotWall { type fixedFluxPressure; value uniform 0; } coldWall { type fixedFluxPressure; value uniform 0; } topBottom { type fixedFluxPressure; value uniform 0; } ends { type empty; } }\n");
        {
            std::ostringstream tss;
            tss << std::setprecision(16)
                << "dimensions [0 0 0 1 0 0 0];\n" << scalarInit(d.initTemperature,d.ambientTempK)
                << "boundaryField {\n"
                << " hotWall { type fixedValue; value uniform " << d.hotWallTempK << "; }\n"
                << " coldWall { type fixedValue; value uniform " << d.coldWallTempK << "; }\n"
                << " topBottom { type zeroGradient; }\n"
                << " ends { type empty; }\n"
                << "}\n";
            writeFoamFile("0/T", "volScalarField", tss.str());
        }
        writeFoamFile("0/alphat", "volScalarField",
                      "dimensions [0 2 -1 0 0 0 0];\ninternalField uniform 0;\n"
                      "boundaryField { hotWall { type calculated; value uniform 0; } coldWall { type calculated; value uniform 0; } topBottom { type calculated; value uniform 0; } ends { type empty; } }\n");
    } else {
        writeFoamFile("system/fvSchemes", "dictionary",
                      "ddtSchemes { default Euler; }\n"
                      "gradSchemes { default Gauss linear; }\n"
                      "divSchemes { default none; div(phi,U) Gauss linear; div((nuEff*dev2(T(grad(U))))) Gauss linear; div(phi,k) Gauss upwind; div(phi,epsilon) Gauss upwind; }\n"
                      "laplacianSchemes { default Gauss linear orthogonal; }\n"
                      "interpolationSchemes { default linear; }\n"
                      "snGradSchemes { default orthogonal; }\n");
        writeFoamFile("system/fvSolution", "dictionary",
                      "solvers {\n"
                      "  p { solver PCG; preconditioner DIC; tolerance 1e-10; relTol 0; }\n"
                      "  pFinal { $p; }\n"
                      "  U { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-12; relTol 0; }\n"
                      "  UFinal { $U; }\n"
                      "  \"(k|epsilon)\" { solver smoothSolver; smoother symGaussSeidel; tolerance 1e-8; relTol 0; }\n"
                      "  \"(k|epsilon)Final\" { $U; }\n"
                      "}\n"
                      "PISO { nCorrectors 2; nNonOrthogonalCorrectors 0; pRefCell 0; pRefValue 0; }\n"
                      "PIMPLE { nOuterCorrectors 1; nCorrectors 2; nNonOrthogonalCorrectors 0; pRefCell 0; pRefValue 0; }\n");
        {
            std::ostringstream ss;
            ss << std::setprecision(16) << "transportModel Newtonian;\nnu [0 2 -1 0 0 0 0] " << d.viscosityM2ps << ";";
            writeFoamFile("constant/transportProperties", "dictionary", ss.str());
        }
        if (d.solverKind == FoamSolverKind::PimpleFoam) {
            if (d.turbulenceModel == FoamTurbulenceModel::SmagorinskyLES) {
                writeFoamFile("constant/turbulenceProperties", "dictionary",
                              "simulationType LES;\nLES { LESModel Smagorinsky; turbulence on; printCoeffs off; delta cubeRootVol; cubeRootVolCoeffs { deltaCoeff 1; } }\n");
            } else if (d.turbulenceModel == FoamTurbulenceModel::KEpsilon) {
                writeFoamFile("constant/turbulenceProperties", "dictionary",
                              "simulationType RAS;\nRAS { RASModel kEpsilon; turbulence on; printCoeffs off; }\n");
            } else {
                writeFoamFile("constant/turbulenceProperties", "dictionary", "simulationType laminar;\n");
            }
        }
        std::string uBc;
        std::string pBc;
        if (isClosedBox) {
            uBc = "boundaryField { hotWall { type noSlip; } coldWall { type noSlip; } topBottom { type noSlip; } ends { type empty; } }";
            pBc = "boundaryField { hotWall { type zeroGradient; } coldWall { type zeroGradient; } topBottom { type zeroGradient; } ends { type empty; } }";
        } else if (isCavity) {
            std::ostringstream ubs;
            ubs << std::setprecision(16)
                << "boundaryField {\n"
                << " movingWall { type fixedValue; value uniform (" << d.lidVelocityMps << " 0 0); }\n"
                << " fixedWalls { type noSlip; }\n"
                << " ends { type empty; }\n"
                << "}";
            uBc = ubs.str();
            pBc = "boundaryField {\n"
                  " movingWall { type zeroGradient; }\n"
                  " fixedWalls { type zeroGradient; }\n"
                  " ends { type empty; }\n"
                  "}";
        } else {
            uBc = "boundaryField {\n"
                  " left { type cyclic; } right { type cyclic; }\n"
                  " low { type cyclic; } high { type cyclic; } ends { type empty; }\n"
                  "}";
            pBc = uBc;
        }
        writeVelocity(uBc);
        writeFoamFile("0/p","volScalarField","dimensions [0 2 -2 0 0 0 0];\n" + scalarInit(pressure,0) + pBc);
        if (d.solverKind == FoamSolverKind::PimpleFoam && d.turbulenceModel != FoamTurbulenceModel::Laminar) {
            std::string nutBc;
            if (isClosedBox) {
                nutBc = "boundaryField { hotWall { type nutkWallFunction; value uniform 0; } coldWall { type nutkWallFunction; value uniform 0; } topBottom { type nutkWallFunction; value uniform 0; } ends { type empty; } }";
            } else if (isCavity) {
                nutBc = "boundaryField { movingWall { type nutkWallFunction; value uniform 0; } fixedWalls { type nutkWallFunction; value uniform 0; } ends { type empty; } }";
            } else {
                nutBc = "boundaryField { left { type cyclic; } right { type cyclic; } low { type cyclic; } high { type cyclic; } ends { type empty; } }";
            }
            writeFoamFile("0/nut", "volScalarField",
                          "dimensions [0 2 -1 0 0 0 0];\ninternalField uniform 0;\n" + nutBc);
            if (d.turbulenceModel == FoamTurbulenceModel::KEpsilon) {
                // Start from 5% turbulence intensity and an integral length
                // of 7% of the smaller in-plane dimension.
                double speed = isCavity ? std::abs(d.lidVelocityMps) : 0.0;
                for (std::size_t i=0; i<cells; ++i) speed=std::max(speed,std::hypot(inUx[i],inUy[i]));
                const double k = std::max(1e-12,1.5*std::pow(0.05*speed,2));
                const double length = 0.07*d.dxMeters*std::min(d.nx,d.ny);
                const double epsilon = std::pow(0.09,0.75)*std::pow(k,1.5)/length;
                auto wallField = [&](std::string_view type, double initial) {
                    std::ostringstream ss;
                    ss << scalarInit({},initial);
                    if (!isClosedBox && !isCavity) ss << pBc;
                    else {
                        ss << "boundaryField {\n";
                        auto patch = [&](const char* name) {
                            ss << std::setprecision(16) << name << " { type " << type << "; value uniform " << initial << "; }\n";
                        };
                        if (isClosedBox) { patch("hotWall"); patch("coldWall"); patch("topBottom"); }
                        else { patch("movingWall"); patch("fixedWalls"); }
                        ss << "ends { type empty; }\n}";
                    }
                    return ss.str();
                };
                writeFoamFile("0/k","volScalarField","dimensions [0 2 -2 0 0 0 0];\n"+wallField("kqRWallFunction",k));
                writeFoamFile("0/epsilon","volScalarField","dimensions [0 2 -3 0 0 0 0];\n"+wallField("epsilonWallFunction",epsilon));
            }
        }
    }

    std::string foamErr;
    if (runFoamChild(foamPrefix / "bin" / "blockMesh", caseDir, foamPrefix, &foamErr) != 0) {
        throw std::runtime_error("OpenFoamScene2D::simulate: blockMesh failed: " + foamErr);
    }
    if (iterations > 0 && runFoamChild(foamPrefix / "bin" / solverApp, caseDir, foamPrefix, &foamErr) != 0) {
        throw std::runtime_error(std::string("OpenFoamScene2D::simulate: ") + solverApp + " failed: " + foamErr);
    }

    // Find the latest numeric time directory, including the initial state
    double bestTime = -1.0;
    std::filesystem::path bestTimeDir;
    for (const auto& entry : std::filesystem::directory_iterator(caseDir)) {
        if (!entry.is_directory()) continue;
        const std::string name = entry.path().filename().string();
        char* endPtr = nullptr;
        const double tVal = std::strtod(name.c_str(), &endPtr);
        if (endPtr != name.c_str() && *endPtr == '\0' && tVal > bestTime) {
            if (std::filesystem::is_regular_file(entry.path() / "U")) {
                bestTime = tVal;
                bestTimeDir = entry.path();
            }
        }
    }
    if (bestTimeDir.empty()) {
        throw std::runtime_error("OpenFoamScene2D::simulate: missing output velocity field U");
    }

    if (std::abs(bestTime/d.dtSeconds - iterations)>1e-5)
        throw std::runtime_error("OpenFOAM 2D: final time was not reached");
    VelocityField2D out{};
    out.nx=d.nx;
    out.ny=d.ny;
    out.dxMeters=d.dxMeters;
    out.pressureDatumPa=datum;
    out.cacheFilePath=cachePath.string();
    std::vector<std::array<double,3>> velocity;
    if (!parseFoamField(bestTimeDir/"U",cells,velocity))
        throw std::runtime_error("OpenFOAM 2D: missing or malformed U field");
    out.uxMps.reserve(cells);
    out.uyMps.reserve(cells);
    for (const auto& v : velocity) {
        out.uxMps.push_back(v[0]);
        out.uyMps.push_back(v[1]);
    }
    if (!sonic && !buoyant) out.temperatureK = d.initTemperature;
    if ((sonic || buoyant) && !parseFoamField(bestTimeDir/"T",cells,out.temperatureK))
        throw std::runtime_error("OpenFOAM 2D: missing or malformed T field");
    const bool reduced = buoyant && !std::filesystem::is_regular_file(bestTimeDir/"p");
    if (!parseFoamField(bestTimeDir/(reduced ? "p_rgh" : "p"),cells,out.pressurePa))
        throw std::runtime_error("OpenFOAM 2D: missing or malformed pressure field");
    if (reduced) {
        for (std::size_t i=0; i<cells; ++i) {
            const double gh = -9.81 * (double(i/d.nx)+0.5)*d.dxMeters;
            out.pressurePa[i] += densityRatio(out.temperatureK[i])*gh;
        }
    }
    const bool periodic = d.boundaryMode == FoamBoundaryMode::PeriodicShear;
    updateCurl(out,periodic,periodic);
    if (!validFlowValues(out) || !validOutput(out))
        throw std::runtime_error("OpenFOAM: invalid computed flow field or thermodynamic state");

    if (d.cachePolicy.enabled) {
        MpWriter w;
        serializeVelocityField2D(out, w);
        writeMpBlob(cachePath, kBackendFoam2D, hash, w.data(), d.cachePolicy);
    }
    return out;
}

} // namespace stucanvas::storm
