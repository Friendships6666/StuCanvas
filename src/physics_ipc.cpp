#include "physics_ipc.h"
#include <Eigen/Geometry>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <cmath>
#include <ipc/collisions/normal/normal_collisions.hpp>
#include <ipc/collisions/tangential/tangential_collisions.hpp>
#include <ipc/ipc.hpp>
#include <ipc/potentials/barrier_potential.hpp>
#include <ipc/potentials/friction_potential.hpp>
#include <limits>
#include <stdexcept>
#include <utility>

namespace stucanvas::storm::detail {
namespace {
using Eigen::MatrixXd;
using Eigen::VectorXd;
using Rows = Eigen::Matrix<double, Eigen::Dynamic, 3, Eigen::RowMajor>;

ipc::CollisionMesh surface(const MatrixXd &x, const std::uint32_t *indices, std::size_t count, double gap) {
    Eigen::MatrixXi faces(static_cast<Eigen::Index>(count), 3);
    std::vector<std::pair<int, int>> edges;
    edges.reserve(3 * count);
    if (!x.allFinite() || !(gap >= 0) || !std::isfinite(gap))
        throw std::invalid_argument("IPC: invalid vertices or gap");
    for (Eigen::Index i = 0; i < faces.rows(); ++i) {
        for (int j = 0; j < 3; ++j) {
            const auto v = indices[3 * i + j];
            if (v >= x.rows())
                throw std::invalid_argument("IPC: index out of bounds");
            faces(i, j) = static_cast<int>(v);
        }
        const Eigen::Vector3d a = x.row(faces(i, 1)) - x.row(faces(i, 0));
        const Eigen::Vector3d b = x.row(faces(i, 2)) - x.row(faces(i, 0));
        if (!(a.cross(b).squaredNorm() > 0))
            throw std::invalid_argument("IPC: degenerate triangle");
        for (int j = 0; j < 3; ++j)
            edges.emplace_back(std::minmax(faces(i, j), faces(i, (j + 1) % 3)));
    }
    std::sort(edges.begin(), edges.end());
    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
    Eigen::MatrixXi e(static_cast<Eigen::Index>(edges.size()), 2);
    Eigen::Index row = 0;
    for (auto [a, b] : edges)
        e.row(row++) << a, b;
    ipc::CollisionMesh mesh(x, e, faces);
    if (gap > 0)
        mesh.set_vertex_thickness(VectorXd::Constant(x.rows(), gap * .5));
    return mesh;
}
} // namespace

bool scIpcIsStepCollisionFree(const double *a, const double *b, std::size_t num, const std::uint32_t *tri,
                              std::size_t count, double gap) {
    if (!a || !b || !tri || num < 3 || !count)
        return true;
    const auto n = static_cast<Eigen::Index>(num);
    const MatrixXd x = Eigen::Map<const Rows>(a, n, 3), y = Eigen::Map<const Rows>(b, n, 3);
    if (!y.allFinite())
        throw std::invalid_argument("IPC: invalid end positions");
    return ipc::is_step_collision_free(surface(x, tri, count, gap), x, y);
}

struct ClothContact::Data {
    ScWorld3DConfig cfg;
    ipc::CollisionMesh mesh;
    ipc::BarrierPotential barrier;
    VectorXd mass;
    Data(const ScWorld3DConfig &c, const MatrixXd &x, const std::vector<std::uint32_t> &tri,
         const std::vector<double> &inv)
        : cfg(c), mesh(surface(x, tri.data(), tri.size() / 3, c.minimumGap)),
          barrier(c.activationDistance, c.stiffness), mass(x.size()) {
        for (Eigen::Index i = 0; i < x.rows(); i++) {
            const double w = inv[static_cast<std::size_t>(i)];
            mass.segment<3>(i * 3).setConstant(w > 0 ? 1. / w : 0.);
        }
        ipc::NormalCollisions initial;
        initial.build(mesh, x, c.activationDistance);
        if (ipc::has_intersections(mesh, x) ||
            initial.compute_minimum_distance(mesh, x) <= c.minimumGap * c.minimumGap)
            throw std::invalid_argument("IPC: initial triangles intersect or violate minimumGapMeters");
    }
};

ClothContact::ClothContact(const ScWorld3DConfig &c, const std::vector<double> &p,
                           const std::vector<std::uint32_t> &tri, const std::vector<double> &inv)
    : data_(std::make_unique<Data>(
          c, Eigen::Map<const Rows>(p.data(), static_cast<Eigen::Index>(inv.size()), 3), tri, inv)) {}
ClothContact::~ClothContact() = default;

void ClothContact::project(const std::vector<double> &before, std::vector<double> &predicted, double dt) {
    auto &[cfg, mesh, barrier, mass] = *data_;
    const Eigen::Index n = mass.size() / 3;
    const MatrixXd x0 = Eigen::Map<const Rows>(before.data(), n, 3);
    const MatrixXd target = Eigen::Map<const Rows>(predicted.data(), n, 3);
    if (!target.allFinite())
        throw std::runtime_error("IPC: nonfinite prediction");
    const auto limit = [&](const MatrixXd &a, const MatrixXd &b) {
        const double t = ipc::compute_collision_free_stepsize(mesh, a, b);
        return t < 1. ? 0.99 * t : 1.;
    };
    const double alpha = limit(x0, target);
    MatrixXd x = x0 + alpha * (target - x0);
    ipc::NormalCollisions contacts;
    contacts.build(mesh, x, cfg.activationDistance);
    if (alpha == 1. && contacts.empty())
        return;
    // Split implicit contact solve: minimize 1/2 ||x - x_Jolt||_M² + dt² B(x).
    // Eliminate pinned DOFs, project the barrier Hessian and bound every
    // Newton update by CCD before Armijo backtracking.
    auto energy = [&](const MatrixXd &p, const ipc::NormalCollisions &set) {
        const Rows delta = p - target;
        return .5 * mass.dot(Eigen::Map<const VectorXd>(delta.data(), delta.size()).cwiseAbs2()) +
               (set.empty() ? 0. : dt * dt * barrier(set, mesh, p));
    };
    for (std::uint32_t iter = 0; iter < cfg.contactIterations; iter++) {
        const Rows delta = x - target;
        VectorXd g = mass.cwiseProduct(Eigen::Map<const VectorXd>(delta.data(), delta.size()));
        Eigen::SparseMatrix<double> h(mass.size(), mass.size());
        if (!contacts.empty()) {
            g += dt * dt * barrier.gradient(contacts, mesh, x);
            h = barrier.hessian(contacts, mesh, x, ipc::PSDProjectionMethod::CLAMP);
            h *= dt * dt;
        }
        for (int j = 0; j < h.outerSize(); j++)
            for (Eigen::SparseMatrix<double>::InnerIterator it(h, j); it; ++it)
                if (mass[it.row()] == 0 || mass[it.col()] == 0)
                    it.valueRef() = 0.;
        for (Eigen::Index j = 0; j < mass.size(); ++j) {
            if (mass[j] == 0)
                g[j] = 0;
            h.coeffRef(j, j) += mass[j] > 0 ? mass[j] : 1.;
        }
        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver(h);
        if (solver.info() != Eigen::Success)
            throw std::runtime_error("IPC: contact factorization failed");
        const VectorXd step = solver.solve(-g);
        if (!step.allFinite())
            throw std::runtime_error("IPC: invalid Newton step");
        if (step.lpNorm<Eigen::Infinity>() < 1e-9)
            break;
        const MatrixXd dx = Eigen::Map<const Rows>(step.data(), n, 3);
        const double e = energy(x, contacts), slope = g.dot(step);
        bool accepted = false;
        for (double t = limit(x, x + dx); t > 1e-8; t *= .5) {
            MatrixXd trial = x + t * dx;
            ipc::NormalCollisions next;
            next.build(mesh, trial, cfg.activationDistance);
            if (energy(trial, next) <= e + 1e-4 * t * slope) {
                x.swap(trial);
                contacts = std::move(next);
                accepted = true;
                break;
            }
        }
        if (!accepted)
            break;
    }
    // The exported step interpolates start to end, not along the Newton path.
    const double t = limit(x0, x);
    Eigen::Map<Rows>(predicted.data(), n, 3) = x0 + t * (x - x0);
}

// ============================================================================
// CodimensionalContact (Unified IPC 1D Hair Strands + 2D Skinned Body + Friction)
// ============================================================================

struct CodimensionalContact::Data {
    ipc::CollisionMesh mesh;
    ipc::BarrierPotential barrier;
    ipc::FrictionPotential friction;
    VectorXd mass;
    double activationDist{0.006};
    double minimumGap{0.001};
    double frictionCoeff{0.25};
    std::uint32_t maxIters{12U};

    static ipc::CollisionMesh buildCodimensionalMesh(const MatrixXd &x,
                                                     const std::vector<std::uint32_t> &hairEdges,
                                                     const std::vector<std::uint32_t> &bodyTris,
                                                     double gap) {
        const std::size_t triCount = bodyTris.size() / 3U;
        Eigen::MatrixXi faces(static_cast<Eigen::Index>(triCount), 3);
        std::vector<std::pair<int, int>> edges;
        edges.reserve(triCount * 3U + hairEdges.size() / 2U);

        for (std::size_t i = 0; i < triCount; ++i) {
            const int v0 = static_cast<int>(bodyTris[i * 3U + 0U]);
            const int v1 = static_cast<int>(bodyTris[i * 3U + 1U]);
            const int v2 = static_cast<int>(bodyTris[i * 3U + 2U]);
            faces.row(static_cast<Eigen::Index>(i)) << v0, v1, v2;
            edges.emplace_back(std::minmax(v0, v1));
            edges.emplace_back(std::minmax(v1, v2));
            edges.emplace_back(std::minmax(v2, v0));
        }
        const std::size_t hairEdgeCount = hairEdges.size() / 2U;
        for (std::size_t i = 0; i < hairEdgeCount; ++i) {
            const int v0 = static_cast<int>(hairEdges[i * 2U + 0U]);
            const int v1 = static_cast<int>(hairEdges[i * 2U + 1U]);
            if (v0 != v1) {
                edges.emplace_back(std::minmax(v0, v1));
            }
        }
        std::sort(edges.begin(), edges.end());
        edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
        Eigen::MatrixXi eMat(static_cast<Eigen::Index>(edges.size()), 2);
        Eigen::Index row = 0;
        for (auto [a, b] : edges) {
            eMat.row(row++) << a, b;
        }
        ipc::CollisionMesh cm(x, eMat, faces);
        if (gap > 0.0) {
            cm.set_vertex_thickness(VectorXd::Constant(x.rows(), gap * 0.5));
        }
        return cm;
    }

    Data(const MatrixXd &x,
         const std::vector<std::uint32_t> &hairEdges,
         const std::vector<std::uint32_t> &bodyTris,
         const std::vector<double> &invMass,
         double actDist,
         double minGap,
         double stiffness,
         double mu,
         std::uint32_t iters)
        : mesh(buildCodimensionalMesh(x, hairEdges, bodyTris, minGap)),
          barrier(actDist, stiffness),
          friction(1e-3),
          mass(x.size()),
          activationDist(actDist),
          minimumGap(minGap),
          frictionCoeff(mu),
          maxIters(iters) {
        for (Eigen::Index i = 0; i < x.rows(); ++i) {
            const double w = invMass[static_cast<std::size_t>(i)];
            mass.segment<3>(i * 3).setConstant(w > 0.0 ? (1.0 / w) : 0.0);
        }
    }
};

CodimensionalContact::CodimensionalContact(const std::vector<double> &restPositionsXyz,
                                           const std::vector<std::uint32_t> &hairEdges,
                                           const std::vector<std::uint32_t> &bodyTriangles,
                                           const std::vector<double> &inverseMass,
                                           double activationDistanceMeters,
                                           double minimumGapMeters,
                                           double stiffness,
                                           double frictionCoeff,
                                           std::uint32_t maxNewtonIterations)
    : data_(std::make_unique<Data>(
          Eigen::Map<const Rows>(restPositionsXyz.data(), static_cast<Eigen::Index>(inverseMass.size()), 3),
          hairEdges, bodyTriangles, inverseMass,
          activationDistanceMeters, minimumGapMeters, stiffness, frictionCoeff, maxNewtonIterations)) {}

CodimensionalContact::~CodimensionalContact() = default;

CodimensionalContactResult CodimensionalContact::project(const std::vector<double> &beforeXyz,
                                                         std::vector<double> &predictedXyz,
                                                         double dt) {
    auto &d = *data_;
    const Eigen::Index n = d.mass.size() / 3;
    const MatrixXd x0 = Eigen::Map<const Rows>(beforeXyz.data(), n, 3);
    const MatrixXd target = Eigen::Map<const Rows>(predictedXyz.data(), n, 3);
    if (!target.allFinite()) {
        for (Eigen::Index i = 0; i < target.rows(); ++i) {
            if (!target.row(i).allFinite()) {
                throw std::runtime_error("IPC Codimensional: nonfinite prediction at vertex " + std::to_string(i) +
                                         " / " + std::to_string(target.rows()));
            }
        }
        throw std::runtime_error("IPC Codimensional: nonfinite prediction");
    }

    const auto limit = [&](const MatrixXd &a, const MatrixXd &b) {
        const double t = ipc::compute_collision_free_stepsize(d.mesh, a, b);
        return (t < 1.0) ? (0.88 * t) : 1.0;
    };

    const double alpha = limit(x0, target);
    MatrixXd x = x0 + alpha * (target - x0);

    ipc::NormalCollisions contacts;
    contacts.build(d.mesh, x, d.activationDist);

    ipc::TangentialCollisions fricContacts;
    const bool useFriction = (d.frictionCoeff > 0.0 && !contacts.empty() && dt > 1e-9);
    if (useFriction) {
        fricContacts.build(d.mesh, x0, contacts, d.barrier, d.frictionCoeff);
    }

    if (alpha < 1.0 || !contacts.empty()) {
        const double minDistSqLimit = d.minimumGap * d.minimumGap * 1.02 + 1e-12;
        const bool safeForBarrier = contacts.empty() ||
            (contacts.compute_minimum_distance(d.mesh, x) > minDistSqLimit);
        auto energy = [&](const MatrixXd &p, const ipc::NormalCollisions &set) {
            const Rows delta = p - target;
            double e = 0.5 * d.mass.dot(Eigen::Map<const VectorXd>(delta.data(), delta.size()).cwiseAbs2());
            if (!set.empty()) {
                e += dt * dt * d.barrier(set, d.mesh, p);
            }
            if (useFriction && !fricContacts.empty()) {
                const MatrixXd vel = (p - x0) / dt;
                e += dt * dt * d.friction(fricContacts, d.mesh, vel);
            }
            return e;
        };

        for (std::uint32_t iter = 0; safeForBarrier && iter < d.maxIters; ++iter) {
            if (!contacts.empty() && contacts.compute_minimum_distance(d.mesh, x) <= minDistSqLimit) {
                break;
            }
            const Rows delta = x - target;
            VectorXd g = d.mass.cwiseProduct(Eigen::Map<const VectorXd>(delta.data(), delta.size()));
            Eigen::SparseMatrix<double> h(d.mass.size(), d.mass.size());
            if (!contacts.empty()) {
                g += dt * dt * d.barrier.gradient(contacts, d.mesh, x);
                h = d.barrier.hessian(contacts, d.mesh, x, ipc::PSDProjectionMethod::CLAMP);
                h *= dt * dt;
            }
            if (useFriction && !fricContacts.empty()) {
                const MatrixXd vel = (x - x0) / dt;
                g += dt * d.friction.gradient(fricContacts, d.mesh, vel);
                h += d.friction.hessian(fricContacts, d.mesh, vel, ipc::PSDProjectionMethod::CLAMP);
            }
            for (int j = 0; j < h.outerSize(); ++j) {
                for (Eigen::SparseMatrix<double>::InnerIterator it(h, j); it; ++it) {
                    if (d.mass[it.row()] == 0.0 || d.mass[it.col()] == 0.0) {
                        it.valueRef() = 0.0;
                    }
                }
            }
            for (Eigen::Index j = 0; j < d.mass.size(); ++j) {
                if (d.mass[j] == 0.0) g[j] = 0.0;
                h.coeffRef(j, j) += (d.mass[j] > 0.0) ? d.mass[j] : 1.0;
            }
            Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver(h);
            if (solver.info() != Eigen::Success) break;
            const VectorXd step = solver.solve(-g);
            if (!step.allFinite() || step.lpNorm<Eigen::Infinity>() < 1e-8) break;

            const MatrixXd dx = Eigen::Map<const Rows>(step.data(), n, 3);
            const double e0 = energy(x, contacts);
            const double slope = g.dot(step);
            bool accepted = false;
            for (double t = limit(x, x + dx); t > 1e-7; t *= 0.5) {
                MatrixXd trial = x + t * dx;
                ipc::NormalCollisions next;
                next.build(d.mesh, trial, d.activationDist);
                if (energy(trial, next) <= e0 + 1e-4 * t * slope) {
                    x.swap(trial);
                    contacts = std::move(next);
                    accepted = true;
                    break;
                }
            }
            if (!accepted) break;
        }
    }

    const double tSafe = limit(x0, x);
    const MatrixXd xFinal = x0 + tSafe * (x - x0);
    Eigen::Map<Rows>(predictedXyz.data(), n, 3) = xFinal;

    CodimensionalContactResult res{};
    res.collisionFree = ipc::is_step_collision_free(d.mesh, x0, xFinal);
    ipc::NormalCollisions finalContacts;
    finalContacts.build(d.mesh, xFinal, d.activationDist);
    res.minDistanceMeters = finalContacts.empty()
                                ? d.activationDist
                                : std::sqrt(std::max(0.0, finalContacts.compute_minimum_distance(d.mesh, xFinal)));
    return res;
}
} // namespace stucanvas::storm::detail
