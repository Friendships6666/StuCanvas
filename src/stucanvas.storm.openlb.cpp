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
#include <sys/wait.h>
#include <unistd.h>
#include <unordered_map>
#include <vector>

module stucanvas.storm;


#include "storm_multiphysics_internal.h"

namespace stucanvas::storm {
// ============================================================================
// VelocityField2D
// ============================================================================

std::array<double, 2> VelocityField2D::at(std::uint32_t x, std::uint32_t y) const noexcept {
    if (nx == 0U || ny == 0U) return {0.0, 0.0};
    const std::uint32_t cx = std::min(x, nx - 1U);
    const std::uint32_t cy = std::min(y, ny - 1U);
    const std::size_t idx = static_cast<std::size_t>(cy) * nx + cx;
    const double ux = (idx < uxMps.size()) ? uxMps[idx] : 0.0;
    const double uy = (idx < uyMps.size()) ? uyMps[idx] : 0.0;
    return {ux, uy};
}

std::array<double, 2> VelocityField2D::sampleMps(double xMeters, double yMeters) const noexcept {
    if (nx == 0U || ny == 0U || !(dxMeters > 0) || !std::isfinite(xMeters) || !std::isfinite(yMeters)) return {0.0, 0.0};
    const double fx = std::clamp(xMeters / dxMeters - 0.5, 0.0, static_cast<double>(nx - 1U));
    const double fy = std::clamp(yMeters / dxMeters - 0.5, 0.0, static_cast<double>(ny - 1U));
    const std::uint32_t x0 = static_cast<std::uint32_t>(std::floor(fx));
    const std::uint32_t y0 = static_cast<std::uint32_t>(std::floor(fy));
    const std::uint32_t x1 = std::min(x0 + 1U, nx - 1U);
    const std::uint32_t y1 = std::min(y0 + 1U, ny - 1U);
    const double tx = fx - static_cast<double>(x0);
    const double ty = fy - static_cast<double>(y0);
    const auto v00 = at(x0, y0);
    const auto v10 = at(x1, y0);
    const auto v01 = at(x0, y1);
    const auto v11 = at(x1, y1);
    const double ux = (v00[0] * (1.0 - tx) + v10[0] * tx) * (1.0 - ty) +
                      (v01[0] * (1.0 - tx) + v11[0] * tx) * ty;
    const double uy = (v00[1] * (1.0 - tx) + v10[1] * tx) * (1.0 - ty) +
                      (v01[1] * (1.0 - tx) + v11[1] * tx) * ty;
    return {ux, uy};
}

double VelocityField2D::peakSpeedMps() const noexcept {
    double best = 0.0;
    const std::size_t n = std::max(uxMps.size(), uyMps.size());
    for (std::size_t i = 0; i < n; ++i) {
        const double speed=std::hypot(i<uxMps.size()?uxMps[i]:0, i<uyMps.size()?uyMps[i]:0);
        if (!std::isfinite(speed)) return speed;
        best=std::max(best,speed);
    }
    return best;
}

double VelocityField2D::peakVorticityPerSec() const noexcept {
    double best = 0.0;
    for (double w : vorticityPerSec) {
        best = std::max(best, std::abs(w));
    }
    return best;
}

double VelocityField2D::peakTemperatureK() const noexcept {
    if (temperatureK.empty()) return 0.0;
    double best = temperatureK[0];
    for (double t : temperatureK) best = std::max(best, t);
    return best;
}

double VelocityField2D::minTemperatureK() const noexcept {
    if (temperatureK.empty()) return 0.0;
    double best = temperatureK[0];
    for (double t : temperatureK) best = std::min(best, t);
    return best;
}

void VelocityField2D::computeVorticity() {
    updateCurl(*this, false, false);
}

double VelocityField2D::relativeL2ErrorAgainst(const VelocityField2D& reference) const noexcept {
    const auto n=cellCount();
    constexpr auto invalid=std::numeric_limits<double>::infinity();
    if (!n || (uxMps.empty() && uyMps.empty()) || (reference.uxMps.empty() && reference.uyMps.empty()) ||
        nx!=reference.nx || ny!=reference.ny || dxMeters!=reference.dxMeters ||
        !(dxMeters>0) || !std::isfinite(dxMeters)) return invalid;
    // Accumulate in extended precision so even tiny nonzero reference fields
    // retain a relative error. Widen before subtraction to avoid double overflow.
    long double errSq=0, refSq=0;
    for (const auto& [actual,ref] : {std::pair{&uxMps,&reference.uxMps},
                                    std::pair{&uyMps,&reference.uyMps}}) {
        if ((!actual->empty() && actual->size()!=n) || (!ref->empty() && ref->size()!=n)) return invalid;
        if (actual->empty() && ref->empty()) continue;
        for (std::size_t i=0;i<n;++i) {
            const long double r=ref->empty()?0:(*ref)[i];
            const long double delta=(actual->empty()?0:(*actual)[i])-r;
            refSq+=r*r;
            errSq+=delta*delta;
        }
    }
    if (!std::isfinite(errSq) || !std::isfinite(refSq)) return invalid;
    if (refSq==0) return errSq==0 ? 0.0 : invalid;
    return static_cast<double>(std::sqrt(errSq/refSq));
}


// ============================================================================
// LatticeBoltzmann2D (OpenLB D2Q9 FBIP + RTLD_LOCAL Plugin + Zstd Cache)
// ============================================================================

bool openLbBackendAvailable() noexcept {
    return loadOlbPlugin() != nullptr;
}

struct LatticeBoltzmann2D::Data {
    std::uint32_t nx{8U};
    std::uint32_t ny{16U};
    double dxMeters{0.01};
    double dtSeconds{0.0005};
    double viscosityM2ps{0.02};
    bool periodicX{true};
    bool periodicY{true};
    LbmBoundaryMode boundaryMode{LbmBoundaryMode::Periodic};
    double inletVelocityMps{1.0};
    LbmTurbulenceModel turbulenceModel{LbmTurbulenceModel::Laminar};
    double smagorinskyConstant{0.14};
    bool enableThermal{false};
    double ambientTempK{300.0};
    double thermalDiffusivityM2ps{0.0015};
    double thermalExpansionPerK{3.3e-3};
    double gravityMps2{9.81};
    struct Obstacle {
        std::uint8_t kind{0}; // 0=Circle, 1=Box
        std::array<double, 4> a{};
    };
    struct HeatSource {
        double cx{0.0};
        double cy{0.0};
        double radius{0.05};
        double temperatureK{800.0};
    };
    struct Blast {
        std::uint32_t stepIndex{0};
        double cx{0.0};
        double cy{0.0};
        double radius{0.08};
        double radialSpeedMps{6.0};
        double peakTemperatureK{2000.0};
        double densityJump{0.15};
    };
    std::vector<Obstacle> obstacles{};
    std::vector<HeatSource> heatSources{};
    std::vector<Blast> blasts{};
    bool importedVelocity{};
    std::vector<double> initUxMps{};
    std::vector<double> initUyMps{}, initPressure{}, initTemperature{};
    std::vector<std::uint8_t> initSolid{};
    PhysicsCachePolicy cachePolicy{};

    [[nodiscard]] MpHash128 computeHash(std::uint32_t iterations) const {
        stucanvas::reflect::ReflectHasher h;
        h.add(kMpVersion);
        h.add(kBackendLbm2D);
        h.add(2U); // symmetric inlet and masked boundary conditions
        h.add(*this);
        h.add(iterations);
        return h.finish128();
    }
};

LatticeBoltzmann2D::LatticeBoltzmann2D() : data_(std::make_shared<Data>()) {}

LatticeBoltzmann2D LatticeBoltzmann2D::karmanVortexStreet(std::uint32_t nx,
                                                           std::uint32_t ny,
                                                           double dxMeters,
                                                           double inletVelocityMps,
                                                           double reynoldsNumber) {
    const double H = static_cast<double>(ny) * dxMeters;
    const double cylRad = H * 0.11;
    const double cylD = 2.0 * cylRad;
    if (!(inletVelocityMps > 0 && reynoldsNumber > 0 && dxMeters > 0 && ny >= 4 && nx >= 4) ||
        !std::isfinite(inletVelocityMps + reynoldsNumber + dxMeters))
        throw std::invalid_argument("karmanVortexStreet: expected a positive inlet speed, Reynolds number and spacing, grid >= 4x4");
    const double nu = inletVelocityMps * cylD / reynoldsNumber;
    if (!(nu > 0) || !std::isfinite(nu)) throw std::invalid_argument("karmanVortexStreet: unrepresentable viscosity");
    // Require BOTH omega <= 1.953 (dt >= dtMinOmega) AND lattice inlet speed <= 0.18 (dt <= dtMaxU)
    // so the requested Reynolds number is faithfully represented without silently clamping velocity.
    const double dtMinOmega = 0.004 * dxMeters * dxMeters / nu;
    const double dtMaxU = 0.18 * dxMeters / inletVelocityMps;
    if (dtMinOmega > dtMaxU) {
        throw std::invalid_argument(
            "LatticeBoltzmann2D::karmanVortexStreet: requested Reynolds number exceeds single-relaxation BGK grid stability "
            "without clamping inlet velocity; increase ny at fixed physical height to resolve Re=" +
            std::to_string(reynoldsNumber));
    }
    const double dtPref = std::min(0.08 * dxMeters / inletVelocityMps,
                                   0.12 * dxMeters * dxMeters / nu);
    const double dt = std::clamp(dtPref, dtMinOmega, dtMaxU);
    return LatticeBoltzmann2D{}
        .withGrid(nx, ny, dxMeters)
        .withTimeStep(dt)
        .withViscosity(nu)
        .withBoundaryMode(LbmBoundaryMode::WindTunnel)
        .withInletVelocity(inletVelocityMps)
        .addCylinderObstacle(static_cast<double>(nx) * dxMeters * 0.22, H * 0.485, cylRad);
}

LatticeBoltzmann2D LatticeBoltzmann2D::thermalPlume(std::uint32_t nx,
                                                    std::uint32_t ny,
                                                    double dxMeters,
                                                    double heatTempK,
                                                    double ambientTempK) {
    const double W = static_cast<double>(nx) * dxMeters;
    const double H = static_cast<double>(ny) * dxMeters;
    const double nu = 0.002;
    const double dtMinOmega = 0.004 * dxMeters * dxMeters / nu;
    const double dtMaxNu = 0.10 * dxMeters * dxMeters / nu;
    if (!(nx>=4 && ny>=4 && dxMeters>0 && heatTempK>0 && ambientTempK>0) ||
        !std::isfinite(W+H+heatTempK+ambientTempK+dtMaxNu))
        throw std::invalid_argument("thermalPlume: invalid grid or temperatures");
    // Estimate a parcel's free-fall speed over the available height.
    // Leave headroom for local acceleration rather than clipping the force.
    constexpr double gravity = 9.81, beta = 3.3e-3;
    const double speed = std::sqrt(2*gravity*beta*std::abs(heatTempK-ambientTempK)*H);
    const double dtMax = speed>0 ? std::min(dtMaxNu,0.18*dxMeters/speed) : dtMaxNu;
    if (!(dtMinOmega>0 && dtMax>=dtMinOmega))
        throw std::invalid_argument("thermalPlume: refine grid to resolve buoyancy at stable lattice speed");
    const double dt = std::clamp(0.0008, dtMinOmega, dtMax);
    return LatticeBoltzmann2D{}
        .withGrid(nx, ny, dxMeters)
        .withTimeStep(dt)
        .withViscosity(nu)
        .withBoundaryMode(LbmBoundaryMode::ClosedBox)
        .withTurbulence(LbmTurbulenceModel::SmagorinskyLES, 0.14)
        .withThermalBuoyancy(ambientTempK, 0.0018, beta, gravity)
        .addHeatSource(W * 0.50, H * 0.10, W * 0.11, heatTempK);
}

LatticeBoltzmann2D LatticeBoltzmann2D::blastWave2D(std::uint32_t nx,
                                                   std::uint32_t ny,
                                                   double dxMeters,
                                                   double radialSpeedMps,
                                                   double peakTempK) {
    const double W = static_cast<double>(nx) * dxMeters;
    const double H = static_cast<double>(ny) * dxMeters;
    if (!(radialSpeedMps >= 0 && dxMeters > 0 && peakTempK > 0) || !std::isfinite(radialSpeedMps + dxMeters + peakTempK))
        throw std::invalid_argument("blastWave2D: invalid speed, cell spacing or temperature");
    const double nu = 0.003;
    const double dtMinOmega = 0.004 * dxMeters * dxMeters / nu;
    const double dtMaxNu = 0.10 * dxMeters * dxMeters / nu;
    const double dtMaxU = 0.20 * dxMeters / std::max(1.0, std::abs(radialSpeedMps));
    if (dtMinOmega > dtMaxU) {
        throw std::invalid_argument(
            "LatticeBoltzmann2D::blastWave2D: requested radialSpeedMps exceeds BGK stability on this dx; refine dx");
    }
    const double dt = std::clamp(0.08 * dxMeters / std::max(1.0, std::abs(radialSpeedMps)), dtMinOmega, std::min(dtMaxU, dtMaxNu));
    return LatticeBoltzmann2D{}
        .withGrid(nx, ny, dxMeters)
        .withTimeStep(dt)
        .withViscosity(nu)
        .withBoundaryMode(LbmBoundaryMode::ClosedBox)
        .withTurbulence(LbmTurbulenceModel::SmagorinskyLES, 0.16)
        .withThermalBuoyancy(300.0, 0.0025, 3.0e-3, 9.81)
        .addBlastImpulse(0U, W * 0.50, H * 0.38, std::min(W, H) * 0.10, radialSpeedMps, peakTempK, 0.22);
}

LatticeBoltzmann2D::Data& LatticeBoltzmann2D::ensureUnique() {
    if (!data_) data_ = std::make_shared<Data>();
    else if (data_.use_count() > 1L) data_ = std::make_shared<Data>(*data_);
    return *const_cast<Data*>(data_.get());
}

LatticeBoltzmann2D LatticeBoltzmann2D::withGrid(this LatticeBoltzmann2D self,
                                                std::uint32_t nx,
                                                std::uint32_t ny,
                                                double dxMeters) {
    auto& d = self.ensureUnique();
    checkImportedGrid(d.importedVelocity || !d.initPressure.empty() || !d.initTemperature.empty() || !d.initSolid.empty(),
                      d.nx,d.ny,d.dxMeters,nx,ny,dxMeters);
    d.nx = nx;
    d.ny = ny;
    d.dxMeters = dxMeters;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withTimeStep(this LatticeBoltzmann2D self, double dtSeconds) {
    self.ensureUnique().dtSeconds = dtSeconds;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withViscosity(this LatticeBoltzmann2D self, double kinematicViscosityM2ps) {
    self.ensureUnique().viscosityM2ps = kinematicViscosityM2ps;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withPeriodicity(this LatticeBoltzmann2D self, bool periodicX, bool periodicY) {
    auto& d = self.ensureUnique();
    d.periodicX = periodicX;
    d.periodicY = periodicY;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withBoundaryMode(this LatticeBoltzmann2D self, LbmBoundaryMode mode) {
    self.ensureUnique().boundaryMode = mode;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withInletVelocity(this LatticeBoltzmann2D self, double inletVelocityMps) {
    self.ensureUnique().inletVelocityMps = inletVelocityMps;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withTurbulence(this LatticeBoltzmann2D self,
                                                      LbmTurbulenceModel model,
                                                      double smagorinskyConstant) {
    auto& d = self.ensureUnique();
    d.turbulenceModel = model;
    d.smagorinskyConstant = smagorinskyConstant;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withThermalBuoyancy(this LatticeBoltzmann2D self,
                                                           double ambientTempK,
                                                           double thermalDiffusivityM2ps,
                                                           double thermalExpansionPerK,
                                                           double gravityMps2) {
    auto& d = self.ensureUnique();
    d.enableThermal = true;
    d.ambientTempK = ambientTempK;
    d.thermalDiffusivityM2ps = thermalDiffusivityM2ps;
    d.thermalExpansionPerK = thermalExpansionPerK;
    d.gravityMps2 = gravityMps2;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::addHeatSource(this LatticeBoltzmann2D self,
                                                     double centerXMeters,
                                                     double centerYMeters,
                                                     double radiusMeters,
                                                     double temperatureK) {
    auto& d = self.ensureUnique();
    d.enableThermal = true;
    d.heatSources.push_back({.cx = centerXMeters, .cy = centerYMeters, .radius = radiusMeters, .temperatureK = temperatureK});
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::addBlastImpulse(this LatticeBoltzmann2D self,
                                                       std::uint32_t stepIndex,
                                                       double centerXMeters,
                                                       double centerYMeters,
                                                       double radiusMeters,
                                                       double radialSpeedMps,
                                                       double peakTemperatureK,
                                                       double densityJump) {
    auto& d = self.ensureUnique();
    d.enableThermal = true;
    d.blasts.push_back({
        .stepIndex = stepIndex,
        .cx = centerXMeters,
        .cy = centerYMeters,
        .radius = radiusMeters,
        .radialSpeedMps = radialSpeedMps,
        .peakTemperatureK = peakTemperatureK,
        .densityJump = densityJump,
    });
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::addCylinderObstacle(this LatticeBoltzmann2D self,
                                                           double centerXMeters,
                                                           double centerYMeters,
                                                           double radiusMeters) {
    self.ensureUnique().obstacles.push_back({.kind = 0U, .a = {centerXMeters, centerYMeters, radiusMeters, 0.0}});
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::addBoxObstacle(this LatticeBoltzmann2D self,
                                                      double minXMeters,
                                                      double minYMeters,
                                                      double maxXMeters,
                                                      double maxYMeters) {
    self.ensureUnique().obstacles.push_back({.kind = 1U, .a = {minXMeters, minYMeters, maxXMeters, maxYMeters}});
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withInitialVelocity(this LatticeBoltzmann2D self,
                                                           std::vector<double> uxMps,
                                                           std::vector<double> uyMps) {
    auto& d = self.ensureUnique();
    d.importedVelocity = false;
    d.initUxMps = std::move(uxMps);
    d.initUyMps = std::move(uyMps);
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withInitialField(this LatticeBoltzmann2D self, const VelocityField2D& field) {
    auto& d = self.ensureUnique();
    d.importedVelocity = !field.uxMps.empty() || !field.uyMps.empty();
    d.nx = field.nx;
    d.ny = field.ny;
    d.dxMeters = field.dxMeters;
    d.initUxMps = field.uxMps;
    d.initUyMps = field.uyMps;
    d.initPressure = field.pressurePa;
    rebasePressure(d.initPressure,field.pressureDatumPa,kGaugeDatumPa);
    d.initTemperature = field.temperatureK;
    d.initSolid = field.solidMask;
    return self;
}

LatticeBoltzmann2D LatticeBoltzmann2D::withCache(this LatticeBoltzmann2D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

std::string LatticeBoltzmann2D::contentHashHex(std::uint32_t iterations) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    return d.computeHash(iterations).toHex();
}

VelocityField2D LatticeBoltzmann2D::simulate(std::uint32_t iterations) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    if (d.nx < 4 || d.ny < 4 || d.nx > 2147483647U / d.ny ||
        !(d.dxMeters > 0 && d.dtSeconds > 0 && d.viscosityM2ps > 0 && d.thermalDiffusivityM2ps >= 0 && d.ambientTempK > 0) ||
        !std::isfinite(d.dxMeters + d.dtSeconds + d.viscosityM2ps + d.thermalDiffusivityM2ps + d.ambientTempK) ||
        !std::isfinite(d.inletVelocityMps) || !std::isfinite(d.gravityMps2) || !std::isfinite(d.thermalExpansionPerK))
        throw std::invalid_argument("OpenLB: invalid grid, time step, transport or forcing parameters");
    const auto count = static_cast<std::size_t>(d.nx) * d.ny;
    validateInitialComponents(count,d.initUxMps,d.initUyMps,d.initPressure,d.initTemperature);
    const double scale = d.dtSeconds/d.dxMeters;
    const double omega = 1.0/(0.5 + 3*d.viscosityM2ps*scale/d.dxMeters);
    if (!(omega>0.05 && omega<1.98) || !std::isfinite(d.nx*d.dxMeters+d.ny*d.dxMeters))
        throw std::invalid_argument("OpenLB: unstable relaxation or unrepresentable domain");
    if (d.boundaryMode > LbmBoundaryMode::ClosedBox || d.turbulenceModel > LbmTurbulenceModel::SmagorinskyLES ||
        (d.turbulenceModel == LbmTurbulenceModel::SmagorinskyLES &&
         (!(d.smagorinskyConstant >= 0) || !std::isfinite(d.smagorinskyConstant))))
        throw std::invalid_argument("OpenLB: invalid boundary, turbulence model or Smagorinsky constant");
    if ((d.boundaryMode == LbmBoundaryMode::WindTunnel || d.boundaryMode == LbmBoundaryMode::LidDrivenCavity) &&
        std::abs(d.inletVelocityMps)*scale > 0.22)
        throw std::invalid_argument("OpenLB: inlet or lid lattice speed exceeds 0.22");
    if (!d.initSolid.empty() && d.initSolid.size()!=count)
        throw std::invalid_argument("OpenLB: initial solid mask does not match grid");
    for (std::size_t i=0; i<std::max(d.initUxMps.size(),d.initUyMps.size()); ++i)
        if (std::hypot(d.initUxMps.empty()?0:d.initUxMps[i],d.initUyMps.empty()?0:d.initUyMps[i])*scale > 0.25)
            throw std::invalid_argument("OpenLB: initial lattice speed exceeds 0.25");
    for (const auto pressure : d.initPressure)
        if (!(1+3*pressure*scale*scale > 0) || !std::isfinite(pressure*scale*scale))
            throw std::invalid_argument("OpenLB: gauge pressure implies invalid density");
    for (const auto& o : d.obstacles)
        if (!std::ranges::all_of(o.a, [](double v){return std::isfinite(v);}) ||
            (o.kind == 0 ? o.a[2]<=0 : o.a[0]>=o.a[2] || o.a[1]>=o.a[3]))
            throw std::invalid_argument("OpenLB: invalid obstacle");
    for (const auto& b : d.blasts)
        if (!(b.radius>0 && b.radialSpeedMps>=0 && b.radialSpeedMps*scale<=0.22 &&
              b.peakTemperatureK>0 && b.densityJump>=0 && b.densityJump<=0.30) ||
            !std::isfinite(b.cx) || !std::isfinite(b.cy) || !std::isfinite(b.radius+b.peakTemperatureK))
            throw std::invalid_argument("OpenLB: invalid impulse or lattice speed above 0.22 or density jump above 0.30");
    for (const auto& h : d.heatSources)
        if (!(h.radius > 0 && h.temperatureK > 0) || !std::isfinite(h.radius + h.temperatureK) ||
            !std::isfinite(h.cx) || !std::isfinite(h.cy))
            throw std::invalid_argument("OpenLB: invalid heat source");
    const MpHash128 hash = d.computeHash(iterations);
    const auto cachePath = resolveMpCacheRoot(d.cachePolicy.cacheDirectory) / "lbm2d" / (hash.toHex() + ".scpc");

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readMpBlob(cachePath, kBackendLbm2D, hash, raw)) {
            VelocityField2D cached{};
            if (deserializeVelocityField2D(raw, cached) && cached.nx==d.nx && cached.ny==d.ny &&
                cached.dxMeters==d.dxMeters) {
                cached.pressureDatumPa=kGaugeDatumPa;
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    ScOlbSimulate2dV2Fn simFn = loadOlbPlugin();
    if (simFn == nullptr) {
        throw std::runtime_error("LatticeBoltzmann2D::simulate: libstucanvas_olb_plugin.so not available (run scripts/bootstrap_multiphysics.sh)");
    }

    const std::size_t cells = static_cast<std::size_t>(d.nx) * d.ny;
    std::vector<double> inUx = d.initUxMps;
    std::vector<double> inUy = d.initUyMps;
    inUx.resize(cells, 0.0);
    inUy.resize(cells, 0.0);

    VelocityField2D out{};
    out.nx = d.nx;
    out.ny = d.ny;
    out.dxMeters = d.dxMeters;
    out.pressureDatumPa=kGaugeDatumPa;
    out.uxMps.resize(cells, 0.0);
    out.uyMps.resize(cells, 0.0);
    out.pressurePa.resize(cells, 0.0);
    out.temperatureK.resize(cells, d.ambientTempK);
    out.solidMask.resize(cells, 0U);
    out.cacheFilePath = cachePath.string();

    std::vector<ScOlbObstacle2dC> cObs;
    cObs.reserve(d.obstacles.size());
    for (const auto& o : d.obstacles) {
        ScOlbObstacle2dC co{};
        co.kind = o.kind;
        std::memcpy(co.a, o.a.data(), sizeof(co.a));
        cObs.push_back(co);
    }

    std::vector<ScOlbHeatSource2dC> cHeat;
    cHeat.reserve(d.heatSources.size());
    for (const auto& hs : d.heatSources) {
        cHeat.push_back({.centerXMeters = hs.cx, .centerYMeters = hs.cy,
                         .radiusMeters = hs.radius, .temperatureK = hs.temperatureK});
    }

    std::vector<ScOlbBlast2dC> cBlasts;
    cBlasts.reserve(d.blasts.size());
    for (const auto& bl : d.blasts) {
        cBlasts.push_back({
            .stepIndex = bl.stepIndex,
            .pad0 = 0U,
            .centerXMeters = bl.cx,
            .centerYMeters = bl.cy,
            .radiusMeters = bl.radius,
            .radialSpeedMps = bl.radialSpeedMps,
            .peakTemperatureK = bl.peakTemperatureK,
            .densityJump = bl.densityJump,
        });
    }

    ScOlb2dParamsC p{};
    p.nx = d.nx;
    p.ny = d.ny;
    p.iterations = iterations;
    p.boundaryMode = static_cast<std::uint8_t>(d.boundaryMode);
    p.periodicX = d.periodicX ? 1U : 0U;
    p.periodicY = d.periodicY ? 1U : 0U;
    p.turbulenceModel = static_cast<std::uint8_t>(d.turbulenceModel);
    p.dxMeters = d.dxMeters;
    p.dtSeconds = d.dtSeconds;
    p.viscosityM2ps = d.viscosityM2ps;
    p.inletVelocityMps = d.inletVelocityMps;
    p.smagorinskyConstant = d.smagorinskyConstant;
    p.enableThermal = d.enableThermal ? 1U : 0U;
    p.obstacleCount = static_cast<std::uint32_t>(cObs.size());
    p.heatSourceCount = static_cast<std::uint32_t>(cHeat.size());
    p.blastCount = static_cast<std::uint32_t>(cBlasts.size());
    p.ambientTempK = d.ambientTempK;
    p.thermalDiffusivityM2ps = d.thermalDiffusivityM2ps;
    p.thermalExpansionPerK = d.thermalExpansionPerK;
    p.gravityMps2 = d.gravityMps2;

    const ScOlbInitial2dC initial{
        d.initPressure.empty() ? nullptr : d.initPressure.data(),
        d.initTemperature.empty() ? nullptr : d.initTemperature.data(),
        d.initSolid.empty() ? nullptr : d.initSolid.data()};
    const int rc = simFn(&p,
                         cObs.empty() ? nullptr : cObs.data(),
                         cHeat.empty() ? nullptr : cHeat.data(),
                         cBlasts.empty() ? nullptr : cBlasts.data(),
                         inUx.data(), inUy.data(),
                         out.uxMps.data(), out.uyMps.data(),
                         out.pressurePa.data(), out.temperatureK.data(),
                         out.solidMask.data(), &initial);
    if (rc == 8)
        throw std::runtime_error("OpenLB: unstable forced state, decrease time step or forcing");
    if (rc != 0) {
        throw std::runtime_error("LatticeBoltzmann2D::simulate: OpenLB plugin returned error code " + std::to_string(rc));
    }
    const bool periodic = d.boundaryMode == LbmBoundaryMode::Periodic;
    updateCurl(out, periodic && d.periodicX, periodic && d.periodicY);
    if (!validFlowValues(out)) throw std::runtime_error("OpenLB: invalid computed flow field");

    if (d.cachePolicy.enabled) {
        MpWriter w;
        serializeVelocityField2D(out, w);
        writeMpBlob(cachePath, kBackendLbm2D, hash, w.data(), d.cachePolicy);
    }
    return out;
}


} // namespace stucanvas::storm
