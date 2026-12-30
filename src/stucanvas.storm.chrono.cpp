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
// ChronoScene3D (FBIP + RTLD_LOCAL Plugin + Zstd Cross-Process Cache)
// ============================================================================

bool chronoBackendAvailable() noexcept {
    return loadChronoPlugin() != nullptr;
}

const ChronoFrame3D& ChronoTrajectory3D::frame(std::size_t index) const {
    if (index >= frames.size()) throw std::out_of_range("ChronoTrajectory3D::frame: out of range");
    return frames[index];
}

const ChronoFrame3D& ChronoTrajectory3D::finalFrame() const {
    if (frames.empty()) throw std::out_of_range("ChronoTrajectory3D::finalFrame: empty");
    return frames.back();
}

const ChronoBodyState3D* ChronoTrajectory3D::findBody(std::size_t frameIndex, std::string_view name) const noexcept {
    if (frameIndex >= frames.size()) return nullptr;
    for (std::size_t i = 0; i < bodyNames.size(); ++i) {
        if (bodyNames[i] == name && i < frames[frameIndex].bodies.size()) {
            return &frames[frameIndex].bodies[i];
        }
    }
    return nullptr;
}

struct ChronoScene3D::Data {
    std::array<double, 3> gravityMps2{0.0, -9.81, 0.0};
    double timeStepSeconds{0.001};
    bool smoothContact{false};
    PhysicsCachePolicy cachePolicy{};

    struct NamedBody {
        std::string name{};
        ChronoBody3DDesc desc{};
    };
    struct NamedLink {
        std::uint8_t kind{0};
        std::string bodyAName{};
        std::string bodyBName{};
        std::array<double, 3> anchorA{0.0, 0.0, 0.0};
        std::array<double, 3> anchorB{0.0, 0.0, 0.0};
        std::array<double, 3> axis{0.0, 0.0, 1.0};
        std::array<double, 3> axisB{0.0, 0.0, 1.0};
        double stiffnessNpm{0.0};
        double dampingNsPm{0.0};
        double restLengthMeters{-1.0};
        double ratioOrPitch{1.0};
        double motorSpeedOrTarget{0.0};
        double motorAmplitude{0.0};
        double motorFrequencyHz{0.0};
    };
    std::vector<NamedBody> bodies{};
    std::vector<NamedLink> links{};

    [[nodiscard]] MpHash128 computeHash(std::uint32_t iterations) const {
        stucanvas::reflect::ReflectHasher h;
        h.add(kMpVersion);
        h.add(kBackendChrono3D);
        h.add(*this);
        h.add(iterations);
        return h.finish128();
    }
};

ChronoScene3D::ChronoScene3D() : data_(std::make_shared<Data>()) {}

ChronoScene3D ChronoScene3D::crankSliderMechanism(double crankRadiusMeters,
                                                  double rodLengthMeters,
                                                  double crankOmegaRadPerSec) {
    const double r = crankRadiusMeters, L = rodLengthMeters;
    if (!(r > 0 && L > r) || !std::isfinite(r + L) || !std::isfinite(crankOmegaRadPerSec))
        throw std::invalid_argument("Chrono: crank-slider requires 0 < crank radius < rod length");
    return ChronoScene3D{}
        .withGravity({0.0, -9.81, 0.0})
        .withTimeStep(0.002)
        .addBody("crank", {.massKg = 1.5, .positionMeters = {0.5 * r, 0.0, 0.0}, .inertiaDiagKgM2 = {0.02, 0.02, 0.05}})
        .addBody("piston", {.massKg = 2.0, .positionMeters = {r + L, 0.0, 0.0}, .inertiaDiagKgM2 = {0.04, 0.04, 0.04}})
        .addRotaryMotorSpeed("", "crank", {0.0, 0.0, 0.0}, crankOmegaRadPerSec, {0.0, 0.0, 1.0})
        .addPrismaticJoint("", "piston", {r + L, 0.0, 0.0}, {1.0, 0.0, 0.0})
        .addDistanceRod("crank", "piston", {r, 0.0, 0.0}, {r + L, 0.0, 0.0});
}

ChronoScene3D ChronoScene3D::gearTrainMechanism(double gearRatio, double inputOmegaRadPerSec) {
    return ChronoScene3D{}
        .withGravity({0.0, 0.0, 0.0})
        .withTimeStep(0.002)
        .addBody("gearIn", {.massKg = 1.2, .positionMeters = {0.0, 0.0, 0.0}, .inertiaDiagKgM2 = {0.04, 0.04, 0.08}})
        .addBody("gearOut", {.massKg = 2.4, .positionMeters = {0.45, 0.0, 0.0}, .inertiaDiagKgM2 = {0.08, 0.08, 0.16}})
        .addRotaryMotorSpeed("", "gearIn", {0.0, 0.0, 0.0}, inputOmegaRadPerSec, {0.0, 0.0, 1.0})
        .addRevoluteJoint("", "gearOut", {0.45, 0.0, 0.0}, {0.0, 0.0, 1.0})
        .addGearTransmission("gearIn", "gearOut", {0.0, 0.0, 0.0}, {0.45, 0.0, 0.0}, gearRatio, {0.0, 0.0, 1.0}, {0.0, 0.0, 1.0});
}

ChronoScene3D ChronoScene3D::fourBarLinkage(double crankRadiusMeters,
                                            double couplerLengthMeters,
                                            double rockerLengthMeters,
                                            double groundSpanMeters,
                                            double crankOmegaRadPerSec) {
    const double r = crankRadiusMeters, g = groundSpanMeters;
    const double L = couplerLengthMeters, rk = rockerLengthMeters;
    // Crank pin at (0,r). Close the triangle to the fixed rocker pivot (g,0)
    // on the open assembly branch. Use relative lengths to avoid squared-unit overflow.
    const double d = std::hypot(g, r);
    if (!(r > 0 && g > 0 && rk > 0 && L > 0 && std::abs(L-rk) < d && d < L+rk) ||
        !std::isfinite(L+rk) || !std::isfinite(crankOmegaRadPerSec))
        throw std::invalid_argument("Chrono: four-bar cannot close at the initial crank angle");
    const double x = 0.5 * (1 + ((L-rk)/d) * ((L+rk)/d));
    const double h = std::sqrt((L/d-x)*(L/d+x));
    const double pinX = x*g + h*r, pinY = (1-x)*r + h*g;
    if (!(h > 0) || !std::isfinite(pinX) || !std::isfinite(pinY))
        throw std::invalid_argument("Chrono: singular four-bar assembly");
    return ChronoScene3D{}
        .withGravity({0.0, -9.81, 0.0})
        .withTimeStep(0.002)
        .addBody("crank", {.massKg = 1.0, .positionMeters = {0.0, 0.5 * r, 0.0}, .inertiaDiagKgM2 = {0.02, 0.02, 0.04}})
        .addBody("rocker", {.massKg = 1.5, .positionMeters = {0.5*g + 0.5*pinX, 0.5*pinY, 0.0}, .inertiaDiagKgM2 = {0.03, 0.03, 0.06}})
        .addRotaryMotorSpeed("", "crank", {0.0, 0.0, 0.0}, crankOmegaRadPerSec, {0.0, 0.0, 1.0})
        .addRevoluteJoint("", "rocker", {g, 0.0, 0.0}, {0.0, 0.0, 1.0})
        .addDistanceRod("crank", "rocker", {0.0, r, 0.0}, {pinX, pinY, 0.0});
}

ChronoScene3D ChronoScene3D::universalJointDriveshaft(double inputOmegaRadPerSec) {
    return ChronoScene3D{}
        .withGravity({0.0, 0.0, 0.0})
        .withTimeStep(0.002)
        .addBody("shaftIn", {.massKg = 2.0, .positionMeters = {-0.3, 0.0, 0.0}, .inertiaDiagKgM2 = {0.05, 0.08, 0.08}})
        .addBody("shaftOut", {.massKg = 2.0, .positionMeters = {0.3, 0.0, 0.0}, .inertiaDiagKgM2 = {0.05, 0.08, 0.08}})
        .addRotaryMotorSpeed("", "shaftIn", {-0.3, 0.0, 0.0}, inputOmegaRadPerSec, {1.0, 0.0, 0.0})
        .addRevoluteJoint("", "shaftOut", {0.3, 0.0, 0.0}, {1.0, 0.0, 0.0})
        .addUniversalJoint("shaftIn", "shaftOut", {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0});
}

ChronoScene3D::Data& ChronoScene3D::ensureUnique() {
    if (!data_) data_ = std::make_shared<Data>();
    else if (data_.use_count() > 1L) data_ = std::make_shared<Data>(*data_);
    return *const_cast<Data*>(data_.get());
}

ChronoScene3D ChronoScene3D::withGravity(this ChronoScene3D self, std::array<double, 3> gravityMps2) {
    self.ensureUnique().gravityMps2 = gravityMps2;
    return self;
}

ChronoScene3D ChronoScene3D::withTimeStep(this ChronoScene3D self, double timeStepSeconds) {
    if (!std::isfinite(timeStepSeconds) || timeStepSeconds <= 0)
        throw std::invalid_argument("Chrono: time step must be finite and positive");
    self.ensureUnique().timeStepSeconds = timeStepSeconds;
    return self;
}

ChronoScene3D ChronoScene3D::withSmoothContact(this ChronoScene3D self, bool enabled) {
    self.ensureUnique().smoothContact = enabled;
    return self;
}

ChronoScene3D ChronoScene3D::withCache(this ChronoScene3D self, PhysicsCachePolicy policy) {
    self.ensureUnique().cachePolicy = std::move(policy);
    return self;
}

ChronoScene3D ChronoScene3D::addBody(this ChronoScene3D self, std::string name, ChronoBody3DDesc desc) {
    self.ensureUnique().bodies.push_back({.name = std::move(name), .desc = desc});
    return self;
}

ChronoScene3D ChronoScene3D::addRevoluteJoint(this ChronoScene3D self,
                                              std::string bodyAName,
                                              std::string bodyBName,
                                              std::array<double, 3> anchorMeters,
                                              std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 0U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addSphericalJoint(this ChronoScene3D self,
                                               std::string bodyAName,
                                               std::string bodyBName,
                                               std::array<double, 3> anchorMeters) {
    self.ensureUnique().links.push_back({
        .kind = 1U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addPrismaticJoint(this ChronoScene3D self,
                                               std::string bodyAName,
                                               std::string bodyBName,
                                               std::array<double, 3> anchorMeters,
                                               std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 2U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addSpringDamper(this ChronoScene3D self,
                                             std::string bodyAName,
                                             std::string bodyBName,
                                             std::array<double, 3> anchorAMeters,
                                             std::array<double, 3> anchorBMeters,
                                             double stiffnessNpm,
                                             double dampingNsPm,
                                             double restLengthMeters) {
    self.ensureUnique().links.push_back({
        .kind = 3U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorAMeters,
        .anchorB = anchorBMeters,
        .stiffnessNpm = stiffnessNpm,
        .dampingNsPm = dampingNsPm,
        .restLengthMeters = restLengthMeters,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addUniversalJoint(this ChronoScene3D self,
                                               std::string bodyAName,
                                               std::string bodyBName,
                                               std::array<double, 3> anchorMeters,
                                               std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 4U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addCylindricalJoint(this ChronoScene3D self,
                                                 std::string bodyAName,
                                                 std::string bodyBName,
                                                 std::array<double, 3> anchorMeters,
                                                 std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 5U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addPlanarJoint(this ChronoScene3D self,
                                            std::string bodyAName,
                                            std::string bodyBName,
                                            std::array<double, 3> anchorMeters,
                                            std::array<double, 3> normalAxis) {
    self.ensureUnique().links.push_back({
        .kind = 6U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = normalAxis,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addFixedLock(this ChronoScene3D self,
                                          std::string bodyAName,
                                          std::string bodyBName,
                                          std::array<double, 3> anchorMeters) {
    self.ensureUnique().links.push_back({
        .kind = 7U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addDistanceRod(this ChronoScene3D self,
                                            std::string bodyAName,
                                            std::string bodyBName,
                                            std::array<double, 3> anchorAMeters,
                                            std::array<double, 3> anchorBMeters) {
    self.ensureUnique().links.push_back({
        .kind = 8U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorAMeters,
        .anchorB = anchorBMeters,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addGearTransmission(this ChronoScene3D self,
                                                 std::string bodyAName,
                                                 std::string bodyBName,
                                                 std::array<double, 3> anchorAMeters,
                                                 std::array<double, 3> anchorBMeters,
                                                 double gearRatio,
                                                 std::array<double, 3> axisA,
                                                 std::array<double, 3> axisB) {
    self.ensureUnique().links.push_back({
        .kind = 9U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorAMeters,
        .anchorB = anchorBMeters,
        .axis = axisA,
        .axisB = axisB,
        .ratioOrPitch = gearRatio,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addScrewJoint(this ChronoScene3D self,
                                           std::string bodyAName,
                                           std::string bodyBName,
                                           std::array<double, 3> anchorMeters,
                                           double pitchMetersPerRad,
                                           std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 10U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
        .ratioOrPitch = pitchMetersPerRad,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addRotaryMotorSpeed(this ChronoScene3D self,
                                                 std::string bodyAName,
                                                 std::string bodyBName,
                                                 std::array<double, 3> anchorMeters,
                                                 double angularSpeedRadPerSec,
                                                 std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 11U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
        .motorSpeedOrTarget = angularSpeedRadPerSec,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addRotaryMotorAngle(this ChronoScene3D self,
                                                 std::string bodyAName,
                                                 std::string bodyBName,
                                                 std::array<double, 3> anchorMeters,
                                                 double targetAngleOrAmpRad,
                                                 double sineFrequencyHz,
                                                 std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 12U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
        .motorSpeedOrTarget = targetAngleOrAmpRad,
        .motorAmplitude = (sineFrequencyHz > 0.0) ? targetAngleOrAmpRad : 0.0,
        .motorFrequencyHz = sineFrequencyHz,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addLinearMotorSpeed(this ChronoScene3D self,
                                                 std::string bodyAName,
                                                 std::string bodyBName,
                                                 std::array<double, 3> anchorMeters,
                                                 double speedMps,
                                                 std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 13U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
        .motorSpeedOrTarget = speedMps,
    });
    return self;
}

ChronoScene3D ChronoScene3D::addRotationalSpringDamper(this ChronoScene3D self,
                                                       std::string bodyAName,
                                                       std::string bodyBName,
                                                       std::array<double, 3> anchorMeters,
                                                       double stiffnessNmPerRad,
                                                       double dampingNmsPerRad,
                                                       double restAngleRad,
                                                       std::array<double, 3> axis) {
    self.ensureUnique().links.push_back({
        .kind = 14U,
        .bodyAName = std::move(bodyAName),
        .bodyBName = std::move(bodyBName),
        .anchorA = anchorMeters,
        .axis = axis,
        .stiffnessNpm = stiffnessNmPerRad,
        .dampingNsPm = dampingNmsPerRad,
        .restLengthMeters = restAngleRad,
    });
    return self;
}

std::uint32_t ChronoScene3D::bodyCount() const noexcept {
    return data_ ? static_cast<std::uint32_t>(data_->bodies.size()) : 0U;
}

std::string ChronoScene3D::contentHashHex(std::uint32_t iterations) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    return d.computeHash(iterations).toHex();
}

ChronoTrajectory3D ChronoScene3D::simulate(std::uint32_t iterations) const {
    const Data empty{};
    const Data& d = data_ ? *data_ : empty;
    auto finite3 = [](const auto& v) {
        return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
    };
    if (!finite3(d.gravityMps2) || !std::isfinite(d.timeStepSeconds * iterations))
        throw std::invalid_argument("Chrono: non-finite gravity or duration");
    std::unordered_map<std::string, std::int32_t> nameToIdx;
    for (std::size_t i = 0; i < d.bodies.size(); ++i) {
        const auto& [name, b] = d.bodies[i];
        if (!name.empty() && !nameToIdx.emplace(name, static_cast<std::int32_t>(i)).second)
            throw std::invalid_argument("Chrono: duplicate body " + name);
        if (!finite3(b.positionMeters) || !finite3(b.velocityMps) || !std::isfinite(b.massKg) ||
            b.massKg <= 0 || !finite3(b.inertiaDiagKgM2) || std::ranges::min(b.inertiaDiagKgM2) <= 0)
            throw std::invalid_argument("Chrono: invalid state, mass or inertia for " + name);
    }
    auto resolve = [&](const std::string& name) -> std::int32_t {
        if (name.empty()) return -1;
        if (!nameToIdx.contains(name)) throw std::invalid_argument("Chrono: unknown body " + name);
        return nameToIdx.at(name);
    };
    for (const auto& l : d.links) {
        if (resolve(l.bodyAName) == resolve(l.bodyBName))
            throw std::invalid_argument("Chrono: link endpoints must be distinct");
        auto validAxis = [&](const auto& a) { const auto n = std::hypot(a[0], a[1], a[2]); return n > 0 && std::isfinite(n); };
        if (!finite3(l.anchorA) || !finite3(l.anchorB) || !validAxis(l.axis) || !validAxis(l.axisB) ||
            !std::isfinite(l.motorFrequencyHz) || l.motorFrequencyHz < 0 || !std::isfinite(l.motorSpeedOrTarget) ||
            !std::isfinite(l.motorAmplitude) || l.stiffnessNpm < 0 || l.dampingNsPm < 0 ||
            !std::isfinite(l.stiffnessNpm) || !std::isfinite(l.dampingNsPm) || !std::isfinite(l.restLengthMeters) ||
            !std::isfinite(l.ratioOrPitch) || l.ratioOrPitch == 0)
            throw std::invalid_argument("Chrono: invalid link parameter");
    }
    if (iterations == 0 || d.bodies.empty()) {
        ChronoTrajectory3D emptyResult{};
        for (const auto& b : d.bodies) emptyResult.bodyNames.push_back(b.name);
        return emptyResult;
    }
    const MpHash128 hash = d.computeHash(iterations);
    const auto cachePath = resolveMpCacheRoot(d.cachePolicy.cacheDirectory) / "chrono3d" / (hash.toHex() + ".scpc");

    if (d.cachePolicy.enabled) {
        std::vector<std::uint8_t> raw;
        if (readMpBlob(cachePath, kBackendChrono3D, hash, raw)) {
            MpReader r(raw);
            ChronoTrajectory3D cached{};
            std::uint64_t bn = 0, fn = 0;
            bool ok = r.pod(bn) && bn == d.bodies.size();
            if (ok) {
                cached.bodyNames.resize(static_cast<std::size_t>(bn));
                for (auto& n : cached.bodyNames) ok = ok && r.str(n);
            }
            ok = ok && r.pod(fn) && fn == iterations;
            if (ok) {
                cached.frames.resize(static_cast<std::size_t>(fn));
                for (auto& f : cached.frames) {
                    ok = ok && r.pod(f.stepIndex) && r.pod(f.timeSeconds) && r.vec(f.bodies) && f.bodies.size() == bn;
                }
            }
            if (ok) {
                cached.fromDiskCache = true;
                cached.cacheFilePath = cachePath.string();
                return cached;
            }
        }
    }

    ScChronoSimulateFn simFn = loadChronoPlugin();
    if (simFn == nullptr) {
        throw std::runtime_error("ChronoScene3D::simulate: libstucanvas_chrono_plugin.so not available (run scripts/bootstrap_multiphysics.sh)");
    }

    std::vector<ScChronoBodyC> cBodies;
    cBodies.reserve(d.bodies.size());
    ChronoTrajectory3D result{};
    result.cacheFilePath = cachePath.string();
    result.bodyNames.reserve(d.bodies.size());
    for (std::size_t i = 0; i < d.bodies.size(); ++i) {
        const auto& b = d.bodies[i];
        ScChronoBodyC cb{};
        cb.massKg = b.desc.massKg;
        std::memcpy(cb.position, b.desc.positionMeters.data(), sizeof(cb.position));
        std::memcpy(cb.velocity, b.desc.velocityMps.data(), sizeof(cb.velocity));
        std::memcpy(cb.inertiaDiag, b.desc.inertiaDiagKgM2.data(), sizeof(cb.inertiaDiag));
        cb.fixed = b.desc.fixed ? 1U : 0U;
        cBodies.push_back(cb);
        result.bodyNames.push_back(b.name);
    }

    std::vector<ScChronoLinkC> cLinks;
    cLinks.reserve(d.links.size());
    for (const auto& l : d.links) {
        ScChronoLinkC cl{};
        cl.kind = l.kind;
        cl.bodyA = resolve(l.bodyAName);
        cl.bodyB = resolve(l.bodyBName);
        std::memcpy(cl.anchorA, l.anchorA.data(), sizeof(cl.anchorA));
        std::memcpy(cl.anchorB, l.anchorB.data(), sizeof(cl.anchorB));
        std::memcpy(cl.axis, l.axis.data(), sizeof(cl.axis));
        std::memcpy(cl.axisB, l.axisB.data(), sizeof(cl.axisB));
        cl.stiffnessNpm = l.stiffnessNpm;
        cl.dampingNsPm = l.dampingNsPm;
        cl.restLengthMeters = l.restLengthMeters;
        cl.ratioOrPitch = l.ratioOrPitch;
        cl.motorSpeedOrTarget = l.motorSpeedOrTarget;
        cl.motorAmplitude = l.motorAmplitude;
        cl.motorFrequencyHz = l.motorFrequencyHz;
        cLinks.push_back(cl);
    }

    ScChronoSimParamsC params{};
    std::memcpy(params.gravityMps2, d.gravityMps2.data(), sizeof(params.gravityMps2));
    params.timeStepSeconds = d.timeStepSeconds;
    params.iterations = iterations;
    params.bodyCount = static_cast<std::uint32_t>(cBodies.size());
    params.linkCount = static_cast<std::uint32_t>(cLinks.size());
    params.smoothContact = d.smoothContact ? 1U : 0U;

    std::vector<ScChronoBodyStateC> flat(static_cast<std::size_t>(iterations) * cBodies.size());
    const int rc = simFn(&params, cBodies.data(), cLinks.empty() ? nullptr : cLinks.data(), flat.data());
    if (rc != 0) {
        throw std::runtime_error("ChronoScene3D::simulate: plugin returned error code " + std::to_string(rc));
    }

    result.frames.resize(iterations);
    for (std::uint32_t s = 0; s < iterations; ++s) {
        ChronoFrame3D& f = result.frames[s];
        f.stepIndex = s + 1U;
        f.timeSeconds = static_cast<double>(s + 1U) * d.timeStepSeconds;
        f.bodies.resize(cBodies.size());
        for (std::size_t i = 0; i < cBodies.size(); ++i) {
            const auto& src = flat[static_cast<std::size_t>(s) * cBodies.size() + i];
            auto& dst = f.bodies[i];
            std::memcpy(dst.positionMeters.data(), src.position, sizeof(src.position));
            std::memcpy(dst.rotationQuat.data(), src.rotationQuat, sizeof(src.rotationQuat));
            std::memcpy(dst.velocityMps.data(), src.velocity, sizeof(src.velocity));
            std::memcpy(dst.angularVelocityRadPerSec.data(), src.angularVelocity, sizeof(src.angularVelocity));
        }
    }

    if (d.cachePolicy.enabled) {
        MpWriter w;
        const std::uint64_t bn = static_cast<std::uint64_t>(result.bodyNames.size());
        w.pod(bn);
        for (const auto& n : result.bodyNames) w.str(n);
        const std::uint64_t fn = static_cast<std::uint64_t>(result.frames.size());
        w.pod(fn);
        for (const auto& f : result.frames) {
            w.pod(f.stepIndex);
            w.pod(f.timeSeconds);
            w.vec(f.bodies);
        }
        writeMpBlob(cachePath, kBackendChrono3D, hash, w.data(), d.cachePolicy);
    }
    return result;
}


} // namespace stucanvas::storm
