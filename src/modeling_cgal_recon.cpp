#include "modeling_cgal_recon.h"

#include <CGAL/Alpha_shape_3.h>
#include <CGAL/Alpha_shape_cell_base_3.h>
#include <CGAL/Alpha_shape_vertex_base_3.h>
#include <CGAL/Delaunay_triangulation_2.h>
#include <CGAL/Delaunay_triangulation_3.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_mesh_processing/orient_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/orientation.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/repair_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/triangulate_faces.h>
#include <CGAL/Projection_traits_xy_3.h>
#include <CGAL/Random.h>
#include <CGAL/Scale_space_surface_reconstruction_3.h>
#include <CGAL/Scale_space_reconstruction_3/Advancing_front_mesher.h>
#include <CGAL/Scale_space_reconstruction_3/Alpha_shape_mesher.h>
#include <CGAL/Scale_space_reconstruction_3/Jet_smoother.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/compute_average_spacing.h>
#include <CGAL/convex_hull_3.h>
#include "modeling_cgal_normals.h"
#include <CGAL/Polygon_mesh_processing/self_intersections.h>
#include <CGAL/pca_estimate_normals.h>
#include <CGAL/poisson_surface_reconstruction.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point3 = K::Point_3;
using Vector3 = K::Vector_3;
using Mesh = CGAL::Surface_mesh<Point3>;
namespace PMP = CGAL::Polygon_mesh_processing;

void clearOut(ScMeshBuffer* out) noexcept {
    if (!out) return;
    delete[] out->positions_xyz;
    delete[] out->triangle_indices;
    *out = ScMeshBuffer{};
}

int allocOut(const std::vector<double>& pos,
             const std::vector<std::uint32_t>& idx,
             ScMeshBuffer* out) noexcept {
    if (!out || (pos.size() % 3U) != 0U || (idx.size() % 3U) != 0U) return 1;
    const std::uint64_t vCount = pos.size() / 3U;
    const std::uint64_t tCount = idx.size() / 3U;
    if (vCount == 0U || tCount == 0U) return 3;
    ScMeshBuffer res{};
    res.vertex_count = vCount;
    res.triangle_count = tCount;
    res.positions_xyz = new (std::nothrow) double[pos.size()];
    if (!res.positions_xyz) return 3;
    res.triangle_indices = new (std::nothrow) std::uint32_t[idx.size()];
    if (!res.triangle_indices) {
        delete[] res.positions_xyz;
        return 3;
    }
    std::copy(pos.begin(), pos.end(), res.positions_xyz);
    std::copy(idx.begin(), idx.end(), res.triangle_indices);
    *out = res;
    return 0;
}

int exportSurfaceMesh(Mesh& sm, ScMeshBuffer* out) {
    if (sm.is_empty() || sm.number_of_faces() == 0U) return 3;
    if (!CGAL::is_triangle_mesh(sm) && !PMP::triangulate_faces(sm)) return 3;
    if (CGAL::is_closed(sm)) PMP::orient_to_bound_a_volume(sm);
    sm.collect_garbage();

    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve(sm.number_of_vertices() * 3U);
    idx.reserve(sm.number_of_faces() * 3U);
    // collect_garbage() compacts Surface_mesh indices. No per-vertex hash
    // allocation or per-corner lookup is needed for the triangle buffer.
    for (auto v : sm.vertices()) {
        if (sm.is_removed(v)) continue;
        const auto& p = sm.point(v);
        pos.push_back(p.x());
        pos.push_back(p.y());
        pos.push_back(p.z());
    }
    for (auto f : sm.faces()) {
        if (sm.is_removed(f)) continue;
        for (auto v : CGAL::vertices_around_face(sm.halfedge(f), sm)) {
            idx.push_back(static_cast<std::uint32_t>(v.idx()));
        }
    }
    return allocOut(pos, idx, out);
}

bool readFinitePoints(const double* xyz, std::uint64_t count, std::vector<Point3>& pts) {
    if (!xyz || count == 0U) return false;
    pts.clear();
    pts.reserve(static_cast<std::size_t>(count));
    for (std::uint64_t i = 0; i < count; ++i) {
        const double x = xyz[i * 3U + 0U];
        const double y = xyz[i * 3U + 1U];
        const double z = xyz[i * 3U + 2U];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return false;
        pts.emplace_back(x, y, z);
    }
    return true;
}

int exportSoup(std::vector<Point3>& pts,
               std::vector<std::array<std::size_t, 3>>& faces,
               ScMeshBuffer* out) {
    if (faces.empty()) return 3;
    PMP::repair_polygon_soup(pts, faces);
    PMP::orient_polygon_soup(pts, faces);
    Mesh sm;
    PMP::polygon_soup_to_polygon_mesh(pts, faces, sm);
    if (sm.number_of_faces() != faces.size()) return 3;
    return exportSurfaceMesh(sm, out);
}

} // namespace

extern "C" {

int sc_cgal_convex_hull_points3(
    const double* points_xyz, std::uint64_t point_count,
    ScMeshBuffer* out_mesh) {
    clearOut(out_mesh);
    if (!out_mesh || !points_xyz || point_count < 4U) return 1;
    try {
        std::vector<Point3> pts;
        if (!readFinitePoints(points_xyz, point_count, pts)) return 1;
        Mesh sm;
        CGAL::convex_hull_3(pts.begin(), pts.end(), sm);
        return exportSurfaceMesh(sm, out_mesh);
    } catch (...) {
        clearOut(out_mesh);
        return 3;
    }
}

int sc_cgal_alpha_shape_points3(
    const double* points_xyz, std::uint64_t point_count,
    double alpha, std::uint8_t solid_only,
    ScMeshBuffer* out_mesh) {
    clearOut(out_mesh);
    if (!out_mesh || !points_xyz || point_count < 4U || !std::isfinite(alpha)) return 1;
    try {
        std::vector<Point3> pts;
        if (!readFinitePoints(points_xyz, point_count, pts)) return 1;

        using Vb = CGAL::Alpha_shape_vertex_base_3<K>;
        using Fb = CGAL::Alpha_shape_cell_base_3<K>;
        using Tds = CGAL::Triangulation_data_structure_3<Vb, Fb>;
        using Delaunay = CGAL::Delaunay_triangulation_3<K, Tds, CGAL::Fast_location>;
        using AlphaShape3 = CGAL::Alpha_shape_3<Delaunay>;

        const auto mode = (solid_only != 0U) ? AlphaShape3::REGULARIZED : AlphaShape3::GENERAL;
        AlphaShape3 as(pts.begin(), pts.end(), 0.0, mode);
        if (as.dimension() != 3) return 3;
        if (alpha < 0.0) {
            auto opt = as.find_optimal_alpha(1);
            if (opt == as.alpha_end()) return 3;
            as.set_alpha(*opt);
        } else {
            as.set_alpha(alpha);
        }

        std::vector<AlphaShape3::Facet> facets;
        as.get_alpha_shape_facets(std::back_inserter(facets), AlphaShape3::REGULAR);
        if (solid_only == 0U) {
            as.get_alpha_shape_facets(std::back_inserter(facets), AlphaShape3::SINGULAR);
        }
        if (facets.empty()) return 3;

        std::vector<Point3> soupPts;
        std::vector<std::array<std::size_t, 3>> soupFaces;
        std::unordered_map<AlphaShape3::Vertex_handle, std::size_t> vmap;
        auto getVert = [&](AlphaShape3::Vertex_handle vh) -> std::size_t {
            auto [it, inserted] = vmap.emplace(vh, soupPts.size());
            if (inserted) soupPts.push_back(vh->point());
            return it->second;
        };

        soupFaces.reserve(facets.size());
        for (const auto& f : facets) {
            auto cell = f.first;
            const int oppIdx = f.second;
            // Orient facet so its normal points away from the interior cell
            const bool cellInterior = (as.classify(cell) == AlphaShape3::INTERIOR);
            const std::size_t i0 = getVert(cell->vertex((oppIdx + 1) & 3));
            const std::size_t i1 = getVert(cell->vertex((oppIdx + 2) & 3));
            const std::size_t i2 = getVert(cell->vertex((oppIdx + 3) & 3));
            // CGAL cell orientation: even oppIdx has outward normal (v1,v2,v3), odd has (v1,v3,v2)
            const bool even = (oppIdx % 2) == 0;
            const bool outward = cellInterior ? even : !even;
            if (outward) {
                soupFaces.push_back({i0, i1, i2});
            } else {
                soupFaces.push_back({i0, i2, i1});
            }
        }
        return exportSoup(soupPts, soupFaces, out_mesh);
    } catch (...) {
        clearOut(out_mesh);
        return 3;
    }
}

int sc_cgal_poisson_points3(
    const double* points_xyz, const double* normals_xyz, std::uint64_t point_count,
    double sm_angle_deg, double sm_radius_factor, double sm_distance_factor,
    std::uint32_t normal_neighbors,
    ScMeshBuffer* out_mesh) {
    clearOut(out_mesh);
    if (!out_mesh || !points_xyz || point_count < 6U ||
        !std::isfinite(sm_angle_deg) || !(sm_angle_deg > 0.0 && sm_angle_deg <= 30.0) ||
        !std::isfinite(sm_radius_factor) || !(sm_radius_factor > 0.0) ||
        !std::isfinite(sm_distance_factor) || !(sm_distance_factor > 0.0) ||
        normal_neighbors < 3U) {
        return 1;
    }
    try {
        using PointNormal = std::pair<Point3, Vector3>;
        std::vector<PointNormal> pwn;
        pwn.reserve(static_cast<std::size_t>(point_count));
        for (std::uint64_t i = 0; i < point_count; ++i) {
            const double x = points_xyz[i * 3U + 0U];
            const double y = points_xyz[i * 3U + 1U];
            const double z = points_xyz[i * 3U + 2U];
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return 1;
            Vector3 n(0.0, 0.0, 0.0);
            if (normals_xyz != nullptr) {
                const double nx = normals_xyz[i * 3U + 0U];
                const double ny = normals_xyz[i * 3U + 1U];
                const double nz = normals_xyz[i * 3U + 2U];
                if (!std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz)) return 1;
                const double nLen = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (!(nLen > 1e-12)) return 1;
                n = Vector3(nx / nLen, ny / nLen, nz / nLen);
            }
            pwn.emplace_back(Point3(x, y, z), n);
        }

        const unsigned int nb = static_cast<unsigned int>(
            std::min<std::uint64_t>(normal_neighbors, point_count - 1U));
        if (normals_xyz == nullptr) {
            CGAL::pca_estimate_normals<CGAL::Sequential_tag>(
                pwn,
                nb,
                CGAL::parameters::point_map(CGAL::First_of_pair_property_map<PointNormal>())
                    .normal_map(CGAL::Second_of_pair_property_map<PointNormal>()));
        }

        Mesh sm;
        auto reconstruct = [&](const std::vector<PointNormal>& cloud) {
            if (cloud.size() < 6) return false;
            const double spacing = CGAL::compute_average_spacing<CGAL::Sequential_tag>(
                cloud, static_cast<unsigned>(std::min<std::size_t>(6, cloud.size()-1)),
                CGAL::parameters::point_map(CGAL::First_of_pair_property_map<PointNormal>()));
            if (!std::isfinite(spacing) || !(spacing > 1e-12)) return false;
            Mesh part;
            const auto solve = [&](const std::vector<PointNormal>& samples) {
                return CGAL::poisson_surface_reconstruction_delaunay(
                    samples.begin(), samples.end(),
                    CGAL::First_of_pair_property_map<PointNormal>(),
                    CGAL::Second_of_pair_property_map<PointNormal>(),
                    part, spacing, sm_angle_deg, sm_radius_factor, sm_distance_factor)
                    && part.number_of_faces() != 0 && CGAL::is_closed(part)
                    && !PMP::does_self_intersect(part);
            };
            if (!solve(cloud)) {
                // Nearly cospherical Delaunay cells can make the Poisson solve
                // singular. Retry once on a scratch copy with normal displacement
                // bounded by 1% of spacing and 5% of the requested fit tolerance.
                part.clear();
                auto retry = cloud;
                CGAL::Random rng(42);
                const double amplitude = spacing * std::min(0.01, 0.05 * sm_distance_factor);
                for (auto& [p,n] : retry) p = p + n * rng.get_double(-amplitude, amplitude);
                if (!solve(retry)) return false;
            }
            if (sm.is_empty()) sm = std::move(part);
            else if (!sm.join(part)) return false;
            return true;
        };
        // Keep explicitly oriented samples together: their relative signs can
        // describe cavities. Automatic orientation has one seed per k-NN component.
        if (normals_xyz != nullptr) {
            if (!reconstruct(pwn)) return 3;
        } else {
            const auto parts = sc_cgal_detail::orientComponents(pwn, nb);
            if (parts.size() == 1) {
                if (!reconstruct(pwn)) return 3;
            } else {
                std::vector<PointNormal> cloud;
                for (const auto& ids : parts) {
                    cloud.clear();
                    cloud.reserve(ids.size());
                    for (auto id : ids) cloud.push_back(pwn[id]);
                    if (!reconstruct(cloud)) return 3;
                }
                // Independently fitted surfaces can overlap even when the
                // sampling neighborhoods were disconnected.
                if (PMP::does_self_intersect(sm)) return 3;
            }
        }
        return exportSurfaceMesh(sm, out_mesh);
    } catch (...) {
        clearOut(out_mesh);
        return 3;
    }
}

int sc_cgal_scale_space_points3(
    const double* points_xyz, std::uint64_t point_count,
    std::uint32_t smoothing_iterations, std::uint32_t neighbors,
    std::uint8_t use_advancing_front,
    ScMeshBuffer* out_mesh) {
    clearOut(out_mesh);
    if (!out_mesh || !points_xyz || point_count < 4U || neighbors < 3U) return 1;
    try {
        std::vector<Point3> pts;
        if (!readFinitePoints(points_xyz, point_count, pts)) return 1;

        using Recon = CGAL::Scale_space_surface_reconstruction_3<K>;
        using Smoother = CGAL::Scale_space_reconstruction_3::Jet_smoother<K>;

        Recon recon(pts.begin(), pts.end());
        if (smoothing_iterations > 0U) {
            const unsigned int nb = static_cast<unsigned int>(
                std::min<std::uint64_t>(neighbors, point_count - 1U));
            // A quadratic jet needs six coefficients, including the sample itself.
            if (nb < 5) return 3;
            Smoother smoother(nb);
            recon.increase_scale(smoothing_iterations, smoother);
        }

        if (use_advancing_front != 0U) {
            CGAL::Scale_space_reconstruction_3::Advancing_front_mesher<K> mesher;
            recon.reconstruct_surface(mesher);
        } else {
            std::vector<Point3> smoothedPts(recon.points_begin(), recon.points_end());
            const double avgSpacing = CGAL::compute_average_spacing<CGAL::Sequential_tag>(
                smoothedPts, std::min<unsigned int>(6U, static_cast<unsigned int>(smoothedPts.size() - 1U)));
            // Alpha_shape_mesher takes a squared ball radius, not a length.
            const double radius = avgSpacing * 4.0;
            CGAL::Scale_space_reconstruction_3::Alpha_shape_mesher<K> mesher(radius * radius);
            recon.reconstruct_surface(mesher);
        }

        std::vector<Point3> reconPts(recon.points_begin(), recon.points_end());
        std::vector<std::array<std::size_t, 3>> faces;
        faces.reserve(recon.number_of_facets());
        for (auto it = recon.facets_begin(); it != recon.facets_end(); ++it) {
            faces.push_back({(*it)[0], (*it)[1], (*it)[2]});
        }
        return exportSoup(reconPts, faces, out_mesh);
    } catch (...) {
        clearOut(out_mesh);
        return 3;
    }
}

int sc_cgal_delaunay_xy_points3(
    const double* points_xyz, std::uint64_t point_count,
    ScMeshBuffer* out_mesh) {
    clearOut(out_mesh);
    if (!out_mesh || !points_xyz || point_count < 3U) return 1;
    try {
        std::vector<Point3> pts;
        if (!readFinitePoints(points_xyz, point_count, pts)) return 1;

        using Gt = CGAL::Projection_traits_xy_3<K>;
        using Delaunay2 = CGAL::Delaunay_triangulation_2<Gt>;
        Delaunay2 dt(pts.begin(), pts.end());
        if (dt.number_of_faces() == 0U) return 3;
        if (dt.number_of_vertices() != pts.size()) {
            // Projection traits identify vertices by XY only. Never silently
            // select an arbitrary elevation when two samples disagree.
            std::sort(pts.begin(), pts.end(), K().less_xyz_3_object());
            for (std::size_t i = 1; i < pts.size(); ++i) {
                const auto& a = pts[i-1];
                const auto& b = pts[i];
                if (a.x() == b.x() && a.y() == b.y() && a.z() != b.z()) return 3;
            }
        }

        std::vector<double> pos;
        std::vector<std::uint32_t> idx;
        std::unordered_map<Delaunay2::Vertex_handle, std::uint32_t> vmap;
        pos.reserve(dt.number_of_vertices() * 3U);
        idx.reserve(dt.number_of_faces() * 3U);
        for (auto vit = dt.finite_vertices_begin(); vit != dt.finite_vertices_end(); ++vit) {
            const auto& p = vit->point();
            vmap[vit] = static_cast<std::uint32_t>(pos.size() / 3U);
            pos.push_back(p.x());
            pos.push_back(p.y());
            pos.push_back(p.z());
        }
        for (auto fit = dt.finite_faces_begin(); fit != dt.finite_faces_end(); ++fit) {
            idx.push_back(vmap[fit->vertex(0)]);
            idx.push_back(vmap[fit->vertex(1)]);
            idx.push_back(vmap[fit->vertex(2)]);
        }
        return allocOut(pos, idx, out_mesh);
    } catch (...) {
        clearOut(out_mesh);
        return 3;
    }
}

} // extern "C"
