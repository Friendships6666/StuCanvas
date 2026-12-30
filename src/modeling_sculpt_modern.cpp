#include "modeling_sculpt_modern.h"

#include <CGAL/AABB_face_graph_triangle_primitive.h>
#include <CGAL/AABB_traits_3.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Heat_method_3/Surface_mesh_geodesic_distances_3.h>
#include <CGAL/Polygon_mesh_processing/angle_and_area_smoothing.h>
#include <CGAL/Polygon_mesh_processing/compute_normal.h>
#include <CGAL/Polygon_mesh_processing/fair.h>
#include <CGAL/Polygon_mesh_processing/remesh.h>
#include <CGAL/Polygon_mesh_processing/repair.h>
#include <CGAL/Polygon_mesh_processing/smooth_shape.h>
#include <CGAL/Polygon_mesh_processing/tangential_relaxation.h>
#include <CGAL/Polygon_mesh_processing/triangulate_faces.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Surface_mesh_deformation.h>

#include <manifold/manifold.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace {

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point3 = K::Point_3;
using Vector3 = K::Vector_3;
using CgalMesh = CGAL::Surface_mesh<Point3>;
namespace PMP = CGAL::Polygon_mesh_processing;

constexpr double kPi = 3.14159265358979323846;

bool validateMeshInput(const double* pos, std::uint64_t vCount,
                       const std::uint32_t* idx, std::uint64_t tCount) noexcept {
    if ((vCount > 0U && !pos) || (tCount > 0U && !idx)) return false;
    for (std::uint64_t i = 0; i < vCount * 3U; ++i) {
        if (!std::isfinite(pos[i])) return false;
    }
    for (std::uint64_t i = 0; i < tCount * 3U; ++i) {
        if (idx[i] >= vCount) return false;
    }
    return true;
}

int allocOutMesh(const std::vector<double>& pos,
                 const std::vector<std::uint32_t>& idx,
                 ScMeshBuffer* out) noexcept {
    if (!out || pos.size() % 3U != 0U || idx.size() % 3U != 0U) return 1;
    const std::uint64_t vCount = pos.size() / 3U;
    const std::uint64_t tCount = idx.size() / 3U;
    ScMeshBuffer res{};
    res.vertex_count = vCount;
    res.triangle_count = tCount;
    if (vCount > 0U) {
        res.positions_xyz = new (std::nothrow) double[pos.size()];
        if (!res.positions_xyz) return 3;
        std::copy(pos.begin(), pos.end(), res.positions_xyz);
    }
    if (tCount > 0U) {
        res.triangle_indices = new (std::nothrow) std::uint32_t[idx.size()];
        if (!res.triangle_indices) {
            delete[] res.positions_xyz;
            return 3;
        }
        std::copy(idx.begin(), idx.end(), res.triangle_indices);
    }
    *out = res;
    return 0;
}

bool buildCgalMesh(const double* pos, std::uint64_t vCount,
                   const std::uint32_t* idx, std::uint64_t tCount,
                   CgalMesh& sm,
                   std::vector<CgalMesh::Vertex_index>& outVerts,
                   std::vector<CgalMesh::Face_index>& outFaces) {
    if (!validateMeshInput(pos, vCount, idx, tCount)) return false;
    sm.clear();
    outVerts.resize(static_cast<std::size_t>(vCount));
    for (std::uint64_t i = 0; i < vCount; ++i) {
        outVerts[static_cast<std::size_t>(i)] =
            sm.add_vertex(Point3(pos[i * 3U + 0U], pos[i * 3U + 1U], pos[i * 3U + 2U]));
    }
    outFaces.assign(static_cast<std::size_t>(tCount), CgalMesh::null_face());
    for (std::uint64_t t = 0; t < tCount; ++t) {
        const auto a = idx[t * 3U + 0U];
        const auto b = idx[t * 3U + 1U];
        const auto c = idx[t * 3U + 2U];
        if (a == b || b == c || c == a) return false;
        const auto f = sm.add_face(outVerts[a], outVerts[b], outVerts[c]);
        if (f == CgalMesh::null_face()) return false;
        outFaces[static_cast<std::size_t>(t)] = f;
    }
    return sm.number_of_faces() > 0U;
}

int exportCgalMesh(CgalMesh& sm, ScMeshBuffer* out) {
    if (sm.number_of_faces() == 0U) return 2;
    if (!CGAL::is_triangle_mesh(sm) && !PMP::triangulate_faces(sm)) return 2;
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve(sm.number_of_vertices() * 3U);
    idx.reserve(sm.number_of_faces() * 3U);
    std::unordered_map<CgalMesh::Vertex_index, std::uint32_t> vmap;
    vmap.reserve(sm.number_of_vertices());
    for (auto v : sm.vertices()) {
        if (sm.is_removed(v)) continue;
        const auto& p = sm.point(v);
        vmap[v] = static_cast<std::uint32_t>(pos.size() / 3U);
        pos.push_back(p.x());
        pos.push_back(p.y());
        pos.push_back(p.z());
    }
    for (auto f : sm.faces()) {
        if (sm.is_removed(f)) continue;
        std::array<std::uint32_t, 3> tri{};
        int k = 0;
        for (auto v : CGAL::vertices_around_face(sm.halfedge(f), sm)) {
            if (k>=3) return 2;
            tri[static_cast<std::size_t>(k++)] = vmap.at(v);
        }
        if (k!=3) return 2;
        idx.insert(idx.end(),tri.begin(),tri.end());
    }
    return allocOutMesh(pos, idx, out);
}

manifold::Manifold toManifold(const double* pos, std::uint64_t vCount,
                              const std::uint32_t* idx, std::uint64_t tCount) {
    manifold::MeshGL64 gl;
    gl.numProp = 3;
    gl.vertProperties.assign(pos, pos + vCount * 3U);
    gl.triVerts.assign(idx, idx + tCount * 3U);
    gl.Merge();
    return manifold::Manifold(gl);
}

int exportManifold(const manifold::Manifold& m, ScMeshBuffer* out) {
    const manifold::MeshGL64 gl = m.GetMeshGL64();
    if (gl.triVerts.empty() || gl.vertProperties.empty()) return 2;
    const std::size_t vCount = gl.vertProperties.size() / static_cast<std::size_t>(gl.numProp);
    std::vector<double> pos(vCount * 3U);
    for (std::size_t i = 0; i < vCount; ++i) {
        pos[i * 3U + 0U] = gl.vertProperties[i * static_cast<std::size_t>(gl.numProp) + 0U];
        pos[i * 3U + 1U] = gl.vertProperties[i * static_cast<std::size_t>(gl.numProp) + 1U];
        pos[i * 3U + 2U] = gl.vertProperties[i * static_cast<std::size_t>(gl.numProp) + 2U];
    }
    std::vector<std::uint32_t> idx(gl.triVerts.size());
    for (std::size_t i = 0; i < gl.triVerts.size(); ++i) {
        idx[i] = static_cast<std::uint32_t>(gl.triVerts[i]);
    }
    return allocOutMesh(pos, idx, out);
}

double evalFalloff(double distNorm, std::uint8_t kind) noexcept {
    if (distNorm >= 1.0) return 0.0;
    const double t = std::clamp(1.0 - distNorm, 0.0, 1.0);
    switch (kind) {
        case 0: return t * t * (3.0 - 2.0 * t);                     // Smooth
        case 1: return t * t * t * (t * (t * 6.0 - 15.0) + 10.0);   // Smoother
        case 2: return std::sqrt(std::max(0.0, 1.0 - distNorm * distNorm)); // Sphere
        case 3: return t * t;                                       // Sharp
        case 4: return t;                                           // Linear
        case 5: return 1.0;                                         // Constant
        default: return t * t * (3.0 - 2.0 * t);
    }
}

Vector3 normalizeSafe(const Vector3& v) noexcept {
    const double len = std::sqrt(v.squared_length());
    return (len > 1e-12) ? (v / len) : Vector3(0.0, 1.0, 0.0);
}

struct SymmetryTransform {
    double sx{1.0};
    double sy{1.0};
    double sz{1.0};
    double rotYCos{1.0};
    double rotYSin{0.0};

    [[nodiscard]] Point3 applyPoint(const Point3& p) const noexcept {
        const double mx = p.x() * sx;
        const double my = p.y() * sy;
        const double mz = p.z() * sz;
        return Point3(mx * rotYCos - mz * rotYSin, my, mx * rotYSin + mz * rotYCos);
    }

    [[nodiscard]] Vector3 applyVec(const Vector3& v) const noexcept {
        const double mx = v.x() * sx;
        const double my = v.y() * sy;
        const double mz = v.z() * sz;
        return Vector3(mx * rotYCos - mz * rotYSin, my, mx * rotYSin + mz * rotYCos);
    }
};

std::vector<SymmetryTransform> buildSymmetryTransforms(std::uint8_t flags, std::uint32_t radialCount) {
    std::vector<SymmetryTransform> base;
    base.push_back(SymmetryTransform{});
    auto addMirror = [&](double mx, double my, double mz) {
        const std::size_t n = base.size();
        for (std::size_t i = 0; i < n; ++i) {
            SymmetryTransform t = base[i];
            t.sx *= mx;
            t.sy *= my;
            t.sz *= mz;
            base.push_back(t);
        }
    };
    if ((flags & 1U) != 0U) addMirror(-1.0, 1.0, 1.0);
    if ((flags & 2U) != 0U) addMirror(1.0, -1.0, 1.0);
    if ((flags & 4U) != 0U) addMirror(1.0, 1.0, -1.0);

    if ((flags & 8U) != 0U && radialCount > 1U) {
        std::vector<SymmetryTransform> out;
        out.reserve(base.size() * radialCount);
        for (std::uint32_t k = 0; k < radialCount; ++k) {
            const double ang = (2.0 * kPi * static_cast<double>(k)) / static_cast<double>(radialCount);
            const double c = std::cos(ang);
            const double s = std::sin(ang);
            for (const auto& b : base) {
                SymmetryTransform t = b;
                t.rotYCos = c;
                t.rotYSin = s;
                out.push_back(t);
            }
        }
        return out;
    }
    return base;
}

// Compute per-vertex normal map via CGAL PMP
void computeCgalVertexNormals(const CgalMesh& sm,
                              CgalMesh::Property_map<CgalMesh::Vertex_index, Vector3>& vnormals) {
    PMP::compute_vertex_normals(sm, vnormals);
}

// Apply a single weighted brush operation over a CGAL Surface_mesh.
// `weights` maps each vertex to its effective weight in [0, 1].
void applyBrushWeighted(CgalMesh& sm,
                        const std::unordered_map<CgalMesh::Vertex_index, double>& weights,
                        const Point3& center,
                        const Vector3& moveDir,
                        const ScSculptBrushParams& params) {
    if (weights.empty()) return;

    auto [vnormals, created] = sm.add_property_map<CgalMesh::Vertex_index, Vector3>("v:sc_nrm", Vector3(0, 1, 0));
    computeCgalVertexNormals(sm, vnormals);

    // Compute weighted average centroid & normal for plane/draw brushes
    double sumW = 0.0;
    Vector3 avgPos(0.0, 0.0, 0.0);
    Vector3 avgNrm(0.0, 0.0, 0.0);
    for (const auto& [v, w] : weights) {
        if (w <= 1e-9 || sm.is_removed(v)) continue;
        const Point3& p = sm.point(v);
        avgPos = avgPos + Vector3(p.x(), p.y(), p.z()) * w;
        avgNrm = avgNrm + vnormals[v] * w;
        sumW += w;
    }
    if (sumW <= 1e-12) {
        sm.remove_property_map(vnormals);
        return;
    }
    const Point3 planeOrigin(avgPos.x() / sumW, avgPos.y() / sumW, avgPos.z() / sumW);
    const Vector3 planeNormal = normalizeSafe(avgNrm);
    const Point3 shiftedOrigin = planeOrigin + planeNormal * params.plane_offset;

    const std::uint8_t kind = params.kind;
    const double strength = params.strength;

    if (kind == 8U) { // Smooth brush via CGAL local Laplacian / mean-curvature smoothing
        const std::uint32_t iters = std::max<std::uint32_t>(1U, params.smooth_iterations);
        const double blend = std::clamp(std::abs(strength), 0.0, 1.0);
        for (std::uint32_t it = 0; it < iters; ++it) {
            std::vector<std::pair<CgalMesh::Vertex_index, Point3>> nextPos;
            nextPos.reserve(weights.size());
            for (const auto& [v, w] : weights) {
                if (w <= 1e-9 || sm.is_removed(v)) continue;
                Vector3 acc(0.0, 0.0, 0.0);
                int deg = 0;
                for (auto h : CGAL::halfedges_around_target(v, sm)) {
                    const Point3& np = sm.point(sm.source(h));
                    acc = acc + Vector3(np.x(), np.y(), np.z());
                    ++deg;
                }
                if (deg > 0) {
                    const Point3 avg(acc.x() / deg, acc.y() / deg, acc.z() / deg);
                    const Point3& cur = sm.point(v);
                    const double f = std::clamp(w * blend, 0.0, 1.0);
                    nextPos.emplace_back(v, cur + (avg - cur) * f);
                }
            }
            for (const auto& [v, p] : nextPos) {
                sm.point(v) = p;
            }
        }
        sm.remove_property_map(vnormals);
        return;
    }

    std::vector<std::pair<CgalMesh::Vertex_index, Point3>> updates;
    updates.reserve(weights.size());

    for (const auto& [v, w] : weights) {
        if (w <= 1e-9 || sm.is_removed(v)) continue;
        const Point3& p = sm.point(v);
        const Vector3& vn = vnormals[v];
        Point3 np = p;

        switch (kind) {
            case 0: // Draw: push along smoothed brush normal
                np = p + planeNormal * (strength * w);
                break;
            case 1: { // Clay: build toward shifted local plane + add height
                const Point3 clayPlane = planeOrigin + planeNormal * (params.plane_offset + strength);
                const double dist = (p - clayPlane) * planeNormal;
                const double factor = std::clamp(w * 0.65, 0.0, 1.0);
                if (strength >= 0.0) {
                    if (dist < 0.0) np = p - planeNormal * (dist * factor);
                } else {
                    if (dist > 0.0) np = p - planeNormal * (dist * factor);
                }
                break;
            }
            case 2: // Inflate / Deflate: push along each vertex normal
                np = p + vn * (strength * w);
                break;
            case 3: { // Crease: carve/ridge along normal + pinch tangentially toward center
                const Vector3 toCenter = center - p;
                const Vector3 tang = toCenter - planeNormal * (toCenter * planeNormal);
                const double pinch = std::clamp(params.pinch_factor, 0.0, 1.0) * w * 0.45;
                np = p + tang * pinch + planeNormal * (strength * w);
                break;
            }
            case 4: { // Flatten: pull toward local average plane
                const double dist = (p - shiftedOrigin) * planeNormal;
                const double factor = std::clamp(w * std::abs(strength), 0.0, 1.0);
                np = p - planeNormal * (dist * factor);
                break;
            }
            case 5: { // Scrape: shave only peaks above plane
                const double dist = (p - shiftedOrigin) * planeNormal;
                if (dist > 0.0) {
                    const double factor = std::clamp(w * std::abs(strength), 0.0, 1.0);
                    np = p - planeNormal * (dist * factor);
                }
                break;
            }
            case 6: { // Fill: raise only valleys below plane
                const double dist = (p - shiftedOrigin) * planeNormal;
                if (dist < 0.0) {
                    const double factor = std::clamp(w * std::abs(strength), 0.0, 1.0);
                    np = p - planeNormal * (dist * factor);
                }
                break;
            }
            case 7: { // Pinch / Magnify
                const Vector3 toCenter = center - p;
                const double factor = std::clamp(strength * w, -0.95, 0.95);
                np = p + toCenter * factor;
                break;
            }
            case 9:   // Grab
            case 10:  // SnakeHook
                np = p + moveDir * w;
                break;
            case 11: { // Twist around stroke normal (strength in degrees)
                const Vector3 rel = p - center;
                const double angle = strength * (kPi / 180.0) * w;
                const double c = std::cos(angle);
                const double s = std::sin(angle);
                const Vector3 k = planeNormal;
                // Rodrigues rotation around k
                const Vector3 rot = rel * c + CGAL::cross_product(k, rel) * s + k * ((k * rel) * (1.0 - c));
                np = center + rot;
                break;
            }
            default:
                np = p + planeNormal * (strength * w);
                break;
        }
        updates.emplace_back(v, np);
    }

    for (const auto& [v, np] : updates) {
        sm.point(v) = np;
    }
    sm.remove_property_map(vnormals);
}

// Optional CGAL local Dyntopo isotropic remeshing of faces inside a brush sphere
void localDyntopoRemesh(CgalMesh& sm, const Point3& center, double radius, double targetEdge) {
    if (!(radius > 1e-9) || !(targetEdge > 1e-9)) return;
    const double r2 = radius * radius;
    std::vector<CgalMesh::Face_index> patch;
    for (auto f : sm.faces()) {
        if (sm.is_removed(f)) continue;
        bool inside = false;
        for (auto v : CGAL::vertices_around_face(sm.halfedge(f), sm)) {
            if (CGAL::squared_distance(sm.point(v), center) <= r2) {
                inside = true;
                break;
            }
        }
        if (inside) patch.push_back(f);
    }
    if (patch.empty()) return;
    PMP::isotropic_remeshing(
        patch,
        targetEdge,
        sm,
        CGAL::parameters::number_of_iterations(2).protect_constraints(true));
}

} // namespace

extern "C" {

int sc_sculpt_brush_stroke_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const double* path_points_xyz, std::uint64_t path_point_count,
    const double* vertex_mask,
    const ScSculptBrushParams* params,
    ScMeshBuffer* out_mesh) {
    if (!params || !out_mesh || !path_points_xyz || path_point_count == 0U) return 1;
    if (!(params->radius > 1e-9) || !std::isfinite(params->radius) || !std::isfinite(params->strength) ||
        !std::isfinite(params->plane_offset) || !std::isfinite(params->pinch_factor) ||
        !std::isfinite(params->dyntopo_edge_length) ||
        !std::isfinite(params->direction_xyz[0]) || !std::isfinite(params->direction_xyz[1]) ||
        !std::isfinite(params->direction_xyz[2])) {
        return 1;
    }
    for (std::uint64_t i = 0; i < path_point_count * 3U; ++i) {
        if (!std::isfinite(path_points_xyz[i])) return 1;
    }

    CgalMesh sm;
    std::vector<CgalMesh::Vertex_index> verts;
    std::vector<CgalMesh::Face_index> faces;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm, verts, faces)) {
        return 2;
    }

    // Store initial lambda mask in a CGAL vertex property map; default -1.0 marks newly created Dyntopo vertices
    auto [maskMap, _] = sm.add_property_map<CgalMesh::Vertex_index, double>("v:sc_mask", -1.0);
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        maskMap[verts[static_cast<std::size_t>(i)]] =
            (vertex_mask != nullptr) ? std::clamp(vertex_mask[i], 0.0, 1.0) : 1.0;
    }

    auto propagateNewMasks = [&]() {
        bool changed = true;
        for (int pass = 0; pass < 8 && changed; ++pass) {
            changed = false;
            std::vector<std::pair<CgalMesh::Vertex_index, double>> filled;
            for (auto v : sm.vertices()) {
                if (sm.is_removed(v) || maskMap[v] >= 0.0) continue;
                double sum = 0.0;
                int cnt = 0;
                for (auto h : CGAL::halfedges_around_target(v, sm)) {
                    const double nm = maskMap[sm.source(h)];
                    if (nm >= 0.0) {
                        sum += nm;
                        ++cnt;
                    }
                }
                if (cnt > 0) {
                    filled.emplace_back(v, sum / static_cast<double>(cnt));
                    changed = true;
                }
            }
            for (const auto& [v, m] : filled) maskMap[v] = m;
        }
        for (auto v : sm.vertices()) {
            if (!sm.is_removed(v) && maskMap[v] < 0.0) {
                maskMap[v] = 0.0; // Conservative: never penetrate protected mask
            }
        }
    };

    // Build stroke dabs (resample polyline so spacing <= 0.35 * radius)
    struct Dab {
        Point3 pos{};
        Vector3 dir{};
    };
    std::vector<Dab> dabs;
    const Vector3 userDir(params->direction_xyz[0], params->direction_xyz[1], params->direction_xyz[2]);
    if (path_point_count == 1U) {
        const Point3 p(path_points_xyz[0], path_points_xyz[1], path_points_xyz[2]);
        dabs.push_back(Dab{.pos = p, .dir = userDir});
    } else if (params->kind == 9U) {
        // Grab: pull vertices around start point by total path displacement without multi-dab overshoot
        const Point3 first(path_points_xyz[0], path_points_xyz[1], path_points_xyz[2]);
        const Point3 last(path_points_xyz[(path_point_count - 1U) * 3U + 0U],
                          path_points_xyz[(path_point_count - 1U) * 3U + 1U],
                          path_points_xyz[(path_point_count - 1U) * 3U + 2U]);
        dabs.push_back(Dab{.pos = first, .dir = last - first});
    } else {
        const double spacing = std::max(1e-9, params->radius * 0.35);
        for (std::uint64_t i = 0; i + 1U < path_point_count; ++i) {
            const Point3 a(path_points_xyz[i * 3U + 0U], path_points_xyz[i * 3U + 1U], path_points_xyz[i * 3U + 2U]);
            const Point3 b(path_points_xyz[(i + 1U) * 3U + 0U], path_points_xyz[(i + 1U) * 3U + 1U], path_points_xyz[(i + 1U) * 3U + 2U]);
            const Vector3 seg = b - a;
            const double len = std::sqrt(seg.squared_length());
            const int steps = std::max(1, static_cast<int>(std::ceil(len / spacing)));
            const Vector3 stepVec = seg / static_cast<double>(steps);
            for (int s = 0; s < steps; ++s) {
                const double t = static_cast<double>(s) / static_cast<double>(steps);
                dabs.push_back(Dab{.pos = a + seg * t, .dir = (params->kind == 10U) ? stepVec : userDir});
            }
        }
        if (params->kind != 10U) {
            const Point3 last(path_points_xyz[(path_point_count - 1U) * 3U + 0U],
                              path_points_xyz[(path_point_count - 1U) * 3U + 1U],
                              path_points_xyz[(path_point_count - 1U) * 3U + 2U]);
            dabs.push_back(Dab{.pos = last, .dir = userDir});
        }
    }

    const auto syms = buildSymmetryTransforms(params->symmetry_flags, params->radial_count);
    const double edgeLen = (params->dyntopo_edge_length > 1e-9)
                               ? params->dyntopo_edge_length
                               : (params->radius * 0.18);

    // For multi-dab strokes on cumulative brushes, scale strength per dab for smooth stroke density
    ScSculptBrushParams dabParams = *params;
    if (dabs.size() > 1U && params->kind != 4U && params->kind != 5U && params->kind != 6U &&
        params->kind != 9U && params->kind != 10U) {
        dabParams.strength = params->strength * 0.45;
    }

    for (const auto& dab : dabs) {
        for (const auto& sym : syms) {
            const Point3 c = sym.applyPoint(dab.pos);
            const Vector3 dir = sym.applyVec(dab.dir);

            if (params->dyntopo_remesh != 0U) {
                localDyntopoRemesh(sm, c, params->radius * 1.15, edgeLen);
                propagateNewMasks();
            }

            std::unordered_map<CgalMesh::Vertex_index, double> weights;
            if (params->geodesic_falloff != 0U) {
                // Find closest vertex to brush center, then compute CGAL Heat-Method geodesic distances
                CgalMesh::Vertex_index seedV = CgalMesh::null_vertex();
                double bestD2 = std::numeric_limits<double>::max();
                for (auto v : sm.vertices()) {
                    if (sm.is_removed(v)) continue;
                    const double d2 = CGAL::squared_distance(sm.point(v), c);
                    if (d2 < bestD2) {
                        bestD2 = d2;
                        seedV = v;
                    }
                }
                if (seedV != CgalMesh::null_vertex() && bestD2 <= params->radius * params->radius * 4.0) {
                    auto [distMap, __] = sm.add_property_map<CgalMesh::Vertex_index, double>("v:sc_geo", 0.0);
                    CGAL::Heat_method_3::estimate_geodesic_distances(sm, distMap, seedV);
                    for (auto v : sm.vertices()) {
                        if (sm.is_removed(v)) continue;
                        const double gd = distMap[v];
                        if (std::isfinite(gd) && gd < params->radius) {
                            const double mw = maskMap[v];
                            const double fw = evalFalloff(gd / params->radius, params->falloff) * mw;
                            if (fw > 1e-9) weights.emplace(v, fw);
                        }
                    }
                    sm.remove_property_map(distMap);
                }
            } else {
                const double r2 = params->radius * params->radius;
                for (auto v : sm.vertices()) {
                    if (sm.is_removed(v)) continue;
                    const double d2 = CGAL::squared_distance(sm.point(v), c);
                    if (d2 < r2) {
                        const double mw = maskMap[v];
                        const double fw = evalFalloff(std::sqrt(d2) / params->radius, params->falloff) * mw;
                        if (fw > 1e-9) weights.emplace(v, fw);
                    }
                }
            }

            applyBrushWeighted(sm, weights, c, dir, dabParams);
        }
    }

    sm.remove_property_map(maskMap);
    return exportCgalMesh(sm, out_mesh);
}

int sc_sculpt_region_brush_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const double* vertex_weights,
    const ScSculptBrushParams* params,
    ScMeshBuffer* out_mesh) {
    if (!params || !out_mesh || !vertex_weights) return 1;
    if (!std::isfinite(params->strength) || !std::isfinite(params->plane_offset) ||
        !std::isfinite(params->pinch_factor) ||
        !std::isfinite(params->direction_xyz[0]) || !std::isfinite(params->direction_xyz[1]) ||
        !std::isfinite(params->direction_xyz[2])) {
        return 1;
    }
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        if (!std::isfinite(vertex_weights[i])) return 1;
    }

    CgalMesh sm;
    std::vector<CgalMesh::Vertex_index> verts;
    std::vector<CgalMesh::Face_index> faces;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm, verts, faces)) {
        return 2;
    }

    std::unordered_map<CgalMesh::Vertex_index, double> weights;
    Vector3 centroidAcc(0.0, 0.0, 0.0);
    double sumW = 0.0;
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double w = std::clamp(vertex_weights[i], 0.0, 1.0);
        if (w > 1e-9) {
            const auto v = verts[static_cast<std::size_t>(i)];
            weights.emplace(v, w);
            const Point3& p = sm.point(v);
            centroidAcc = centroidAcc + Vector3(p.x(), p.y(), p.z()) * w;
            sumW += w;
        }
    }
    if (weights.empty() || sumW <= 1e-12) {
        return exportCgalMesh(sm, out_mesh);
    }

    const Point3 center(centroidAcc.x() / sumW, centroidAcc.y() / sumW, centroidAcc.z() / sumW);
    const Vector3 dir(params->direction_xyz[0], params->direction_xyz[1], params->direction_xyz[2]);
    applyBrushWeighted(sm, weights, center, dir, *params);
    return exportCgalMesh(sm, out_mesh);
}

int sc_sculpt_arap_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const std::uint8_t* roi_mask,
    const std::uint8_t* handle_mask,
    const double* handle_targets_xyz,
    std::uint8_t energy_kind,
    std::uint32_t max_iterations,
    double tolerance,
    double sre_alpha,
    ScMeshBuffer* out_mesh) {
    if (!out_mesh || !handle_mask || !handle_targets_xyz || energy_kind > 2U ||
        !std::isfinite(tolerance) || tolerance < 0.0 || !std::isfinite(sre_alpha)) {
        return 1;
    }
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        if (handle_mask[i] != 0U) {
            if (!std::isfinite(handle_targets_xyz[i * 3U + 0U]) ||
                !std::isfinite(handle_targets_xyz[i * 3U + 1U]) ||
                !std::isfinite(handle_targets_xyz[i * 3U + 2U])) {
                return 1;
            }
        }
    }

    CgalMesh sm;
    std::vector<CgalMesh::Vertex_index> verts;
    std::vector<CgalMesh::Face_index> faces;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm, verts, faces)) {
        return 2;
    }

    auto runDeform = [&]<CGAL::Deformation_algorithm_tag Tag>() -> int {
        using Deform = CGAL::Surface_mesh_deformation<
            CgalMesh,
            CGAL::Default,
            CGAL::Default,
            Tag>;
        Deform deform(sm);
        if constexpr (Tag == CGAL::SRE_ARAP) {
            deform.set_sre_arap_alpha(sre_alpha);
        }

        std::size_t roiCount = 0;
        std::size_t handleCount = 0;
        for (std::uint64_t i = 0; i < vertex_count; ++i) {
            const auto v = verts[static_cast<std::size_t>(i)];
            const bool inRoi = (roi_mask == nullptr) || (roi_mask[i] != 0U);
            const bool isHandle = (handle_mask[i] != 0U);
            if (inRoi || isHandle) {
                deform.insert_roi_vertex(v);
                ++roiCount;
            }
            if (isHandle) {
                deform.insert_control_vertex(v);
                ++handleCount;
            }
        }
        if (roiCount == 0U || handleCount == 0U) {
            return exportCgalMesh(sm, out_mesh);
        }
        if (!deform.preprocess()) {
            return 4;
        }
        for (std::uint64_t i = 0; i < vertex_count; ++i) {
            if (handle_mask[i] != 0U) {
                const Point3 target(handle_targets_xyz[i * 3U + 0U],
                                    handle_targets_xyz[i * 3U + 1U],
                                    handle_targets_xyz[i * 3U + 2U]);
                deform.set_target_position(verts[static_cast<std::size_t>(i)], target);
            }
        }
        deform.deform(std::max<std::uint32_t>(1U, max_iterations), std::max(0.0, tolerance));
        return exportCgalMesh(sm, out_mesh);
    };

    switch (energy_kind) {
        case 1U: return runDeform.template operator()<CGAL::SRE_ARAP>();
        case 2U: return runDeform.template operator()<CGAL::ORIGINAL_ARAP>();
        case 0U:
        default: return runDeform.template operator()<CGAL::SPOKES_AND_RIMS>();
    }
}

int sc_sculpt_remesh_region_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const std::uint8_t* face_mask,
    double target_edge_length,
    std::uint32_t iterations,
    std::uint8_t protect_boundary,
    ScMeshBuffer* out_mesh) {
    if (!out_mesh || !(target_edge_length > 1e-9) || !std::isfinite(target_edge_length)) return 1;

    CgalMesh sm;
    std::vector<CgalMesh::Vertex_index> verts;
    std::vector<CgalMesh::Face_index> faces;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm, verts, faces)) {
        return 2;
    }

    std::vector<CgalMesh::Face_index> selectedFaces;
    for (std::uint64_t f = 0; f < triangle_count; ++f) {
        const auto fi = faces[static_cast<std::size_t>(f)];
        if (fi == CgalMesh::null_face()) continue;
        if (face_mask == nullptr || face_mask[f] != 0U) {
            selectedFaces.push_back(fi);
        }
    }
    if (!selectedFaces.empty()) {
        PMP::isotropic_remeshing(
            selectedFaces,
            target_edge_length,
            sm,
            CGAL::parameters::number_of_iterations(std::max<std::uint32_t>(1U, iterations))
                .protect_constraints(protect_boundary != 0U));
    }
    return exportCgalMesh(sm, out_mesh);
}

int sc_sculpt_fair_region_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const std::uint8_t* vertex_mask,
    std::uint32_t continuity,
    ScMeshBuffer* out_mesh) {
    if (!out_mesh || !vertex_mask) return 1;

    CgalMesh sm;
    std::vector<CgalMesh::Vertex_index> verts;
    std::vector<CgalMesh::Face_index> faces;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm, verts, faces)) {
        return 2;
    }

    std::vector<CgalMesh::Vertex_index> selectedVerts;
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        if (vertex_mask[i] != 0U) {
            selectedVerts.push_back(verts[static_cast<std::size_t>(i)]);
        }
    }
    if (!selectedVerts.empty() && selectedVerts.size() < sm.number_of_vertices()) {
        const unsigned int cont = std::min<unsigned int>(2U, static_cast<unsigned int>(continuity));
        (void)PMP::fair(sm, selectedVerts, CGAL::parameters::fairing_continuity(cont));
    }
    return exportCgalMesh(sm, out_mesh);
}

int sc_sculpt_relax_region_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const std::uint8_t* vertex_mask,
    std::uint32_t iterations,
    std::uint8_t preserve_shape,
    ScMeshBuffer* out_mesh) {
    if (!out_mesh) return 1;

    CgalMesh sm;
    std::vector<CgalMesh::Vertex_index> verts;
    std::vector<CgalMesh::Face_index> faces;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm, verts, faces)) {
        return 2;
    }

    std::vector<CgalMesh::Vertex_index> selectedVerts;
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        if (vertex_mask == nullptr || vertex_mask[i] != 0U) {
            selectedVerts.push_back(verts[static_cast<std::size_t>(i)]);
        }
    }
    const unsigned int iters = std::max<unsigned int>(1U, static_cast<unsigned int>(iterations));
    if (!selectedVerts.empty()) {
        if (preserve_shape != 0U) {
            PMP::tangential_relaxation(
                selectedVerts,
                sm,
                CGAL::parameters::number_of_iterations(iters).protect_constraints(true));
        } else {
            // Collect incident faces of selected vertices for angle+area smoothing
            std::unordered_set<CgalMesh::Face_index> faceSet;
            for (auto v : selectedVerts) {
                for (auto f : CGAL::faces_around_target(sm.halfedge(v), sm)) {
                    if (f != CgalMesh::null_face()) faceSet.insert(f);
                }
            }
            std::vector<CgalMesh::Face_index> patch(faceSet.begin(), faceSet.end());
            PMP::angle_and_area_smoothing(
                patch,
                sm,
                CGAL::parameters::number_of_iterations(iters)
                    .use_angle_smoothing(true)
                    .use_area_smoothing(false)
                    .use_safety_constraints(true));
        }
    }
    return exportCgalMesh(sm, out_mesh);
}

int sc_sculpt_manifold_smooth_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double min_sharp_angle_deg,
    double min_smoothness,
    double target_edge_length,
    ScMeshBuffer* out_mesh) {
    if (!out_mesh || !std::isfinite(min_sharp_angle_deg) || !std::isfinite(min_smoothness) ||
        !validateMeshInput(positions_xyz, vertex_count, triangle_indices, triangle_count)) return 1;
    manifold::Manifold m = toManifold(positions_xyz, vertex_count, triangle_indices, triangle_count);
    if (m.Status() != manifold::Manifold::Error::NoError || m.NumTri() == 0U) return 2;

    manifold::Manifold smoothed = m.SmoothOut(min_sharp_angle_deg, min_smoothness);
    if (target_edge_length > 1e-9 && std::isfinite(target_edge_length)) {
        smoothed = smoothed.RefineToLength(target_edge_length);
    } else {
        smoothed = smoothed.Refine(2);
    }
    return exportManifold(smoothed, out_mesh);
}

int sc_sculpt_trim_manifold_mesh3(
    const double* a_positions_xyz, std::uint64_t a_vertex_count,
    const std::uint32_t* a_triangle_indices, std::uint64_t a_triangle_count,
    const double* b_positions_xyz, std::uint64_t b_vertex_count,
    const std::uint32_t* b_triangle_indices, std::uint64_t b_triangle_count,
    std::uint8_t op,
    double bevel_smooth_radius,
    ScMeshBuffer* out_mesh) {
    if (!out_mesh || op > 2U || !std::isfinite(bevel_smooth_radius) || bevel_smooth_radius < 0.0 ||
        !validateMeshInput(a_positions_xyz, a_vertex_count, a_triangle_indices, a_triangle_count) ||
        !validateMeshInput(b_positions_xyz, b_vertex_count, b_triangle_indices, b_triangle_count)) {
        return 1;
    }
    const manifold::Manifold ma = toManifold(a_positions_xyz, a_vertex_count, a_triangle_indices, a_triangle_count);
    const manifold::Manifold mb = toManifold(b_positions_xyz, b_vertex_count, b_triangle_indices, b_triangle_count);
    if (ma.Status() != manifold::Manifold::Error::NoError || mb.Status() != manifold::Manifold::Error::NoError) {
        return 2;
    }

    manifold::Manifold res;
    switch (op) {
        case 0U: res = ma + mb; break; // Clay-Add (Union)
        case 1U: res = ma - mb; break; // Trim / Carve (Difference)
        case 2U: res = ma ^ mb; break; // Intersect
        default: res = ma - mb; break;
    }
    if (res.Status() != manifold::Manifold::Error::NoError) return 2;
    if (res.IsEmpty()) { *out_mesh=ScMeshBuffer{}; return 0; }

    if (bevel_smooth_radius > 1e-9 && std::isfinite(bevel_smooth_radius)) {
        // Select ONLY vertices near the intersection rim (within bevel_smooth_radius of BOTH A and B)
        // and apply CGAL local tangential/Laplacian smoothing so the cut bowl stays carved while the rim softens.
        ScMeshBuffer rawBuf{};
        const int rc = exportManifold(res, &rawBuf);
        if (rc != 0) return rc;

        CgalMesh smRes, smA, smB;
        std::vector<CgalMesh::Vertex_index> vRes, vA, vB;
        std::vector<CgalMesh::Face_index> fRes, fA, fB;
        const bool okRes = buildCgalMesh(rawBuf.positions_xyz, rawBuf.vertex_count, rawBuf.triangle_indices, rawBuf.triangle_count, smRes, vRes, fRes);
        const bool okA = buildCgalMesh(a_positions_xyz, a_vertex_count, a_triangle_indices, a_triangle_count, smA, vA, fA);
        const bool okB = buildCgalMesh(b_positions_xyz, b_vertex_count, b_triangle_indices, b_triangle_count, smB, vB, fB);
        delete[] rawBuf.positions_xyz;
        delete[] rawBuf.triangle_indices;
        if (!okRes || !okA || !okB) return 2;

        using Prim = CGAL::AABB_face_graph_triangle_primitive<CgalMesh>;
        using Traits = CGAL::AABB_traits_3<K, Prim>;
        using Tree = CGAL::AABB_tree<Traits>;
        Tree treeA(faces(smA).first, faces(smA).second, smA);
        Tree treeB(faces(smB).first, faces(smB).second, smB);
        treeA.accelerate_distance_queries();
        treeB.accelerate_distance_queries();

        const double r2 = bevel_smooth_radius * bevel_smooth_radius;
        std::unordered_map<CgalMesh::Vertex_index, double> rimWeights;
        for (auto v : smRes.vertices()) {
            const Point3& p = smRes.point(v);
            const double dA2 = treeA.squared_distance(p);
            const double dB2 = treeB.squared_distance(p);
            if (dA2 <= r2 && dB2 <= r2) {
                const double d = std::sqrt(std::max(dA2, dB2));
                const double w = evalFalloff(d / bevel_smooth_radius, 0U);
                if (w > 1e-6) rimWeights.emplace(v, w);
            }
        }
        if (!rimWeights.empty()) {
            ScSculptBrushParams sp{};
            sp.kind = 8U; // Smooth
            sp.strength = 0.45;
            sp.smooth_iterations = 2U;
            applyBrushWeighted(smRes, rimWeights, Point3(0, 0, 0), Vector3(0, 1, 0), sp);
        }
        return exportCgalMesh(smRes, out_mesh);
    }

    return exportManifold(res, out_mesh);
}

int sc_sculpt_shrinkwrap_region_mesh3(
    const double* src_positions_xyz, std::uint64_t src_vertex_count,
    const std::uint32_t* src_triangle_indices, std::uint64_t src_triangle_count,
    const double* tgt_positions_xyz, std::uint64_t tgt_vertex_count,
    const std::uint32_t* tgt_triangle_indices, std::uint64_t tgt_triangle_count,
    const double* vertex_weights,
    double offset_meters,
    double blend_factor,
    ScMeshBuffer* out_mesh) {
    if (!out_mesh || !std::isfinite(offset_meters) || !std::isfinite(blend_factor)) return 1;

    CgalMesh smSrc, smTgt;
    std::vector<CgalMesh::Vertex_index> vSrc, vTgt;
    std::vector<CgalMesh::Face_index> fSrc, fTgt;
    if (!buildCgalMesh(src_positions_xyz, src_vertex_count, src_triangle_indices, src_triangle_count, smSrc, vSrc, fSrc) ||
        !buildCgalMesh(tgt_positions_xyz, tgt_vertex_count, tgt_triangle_indices, tgt_triangle_count, smTgt, vTgt, fTgt)) {
        return 2;
    }

    auto [tgtFNormals, _] = smTgt.add_property_map<CgalMesh::Face_index, Vector3>("f:sc_nrm", Vector3(0, 1, 0));
    PMP::compute_face_normals(smTgt, tgtFNormals);

    using Prim = CGAL::AABB_face_graph_triangle_primitive<CgalMesh>;
    using Traits = CGAL::AABB_traits_3<K, Prim>;
    using Tree = CGAL::AABB_tree<Traits>;
    Tree tree(faces(smTgt).first, faces(smTgt).second, smTgt);
    tree.accelerate_distance_queries();

    const double baseBlend = std::clamp(blend_factor, 0.0, 1.0);
    for (std::uint64_t i = 0; i < src_vertex_count; ++i) {
        const double w = (vertex_weights != nullptr) ? std::clamp(vertex_weights[i], 0.0, 1.0) : 1.0;
        const double eff = w * baseBlend;
        if (eff <= 1e-9) continue;

        const auto v = vSrc[static_cast<std::size_t>(i)];
        const Point3& p = smSrc.point(v);
        const auto [cp, f] = tree.closest_point_and_primitive(p);
        const Vector3 n = normalizeSafe(tgtFNormals[f]);
        const Point3 target = cp + n * offset_meters;
        smSrc.point(v) = p + (target - p) * eff;
    }

    return exportCgalMesh(smSrc, out_mesh);
}

} // extern "C"
