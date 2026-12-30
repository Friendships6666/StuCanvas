#include "modeling_kernels.h"

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Mesh_complex_3_in_triangulation_3.h>
#include <CGAL/Mesh_criteria_3.h>
#include <CGAL/Mesh_triangulation_3.h>
#include <CGAL/Polyhedral_mesh_domain_with_features_3.h>
#include <CGAL/Polygon_mesh_processing/orient_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/orientation.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/repair_polygon_soup.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/make_mesh_3.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <unordered_map>
#include <vector>

extern "C" {

void sc_cgal_release_tetmesh(ScTetMeshBuffer* tet) {
    if (tet == nullptr) return;
    std::free(tet->node_positions_xyz);
    std::free(tet->tet_indices);
    std::free(tet->surface_tri_indices);
    tet->node_positions_xyz = nullptr;
    tet->tet_indices = nullptr;
    tet->surface_tri_indices = nullptr;
    tet->node_count = 0U;
    tet->tet_count = 0U;
    tet->surface_tri_count = 0U;
}

int sc_cgal_tetmesh_from_surface(const double* positions_xyz,
                                 std::uint64_t vertex_count,
                                 const std::uint32_t* triangle_indices,
                                 std::uint64_t triangle_count,
                                 double cell_size_meters,
                                 double facet_size_meters,
                                 ScTetMeshBuffer* out_tet) {
    if (positions_xyz == nullptr || triangle_indices == nullptr || out_tet == nullptr ||
        vertex_count < 4U || triangle_count < 4U) {
        sc_geometry_set_last_error("cgal_tetmesh", "invalid surface mesh input");
        return 1;
    }
    *out_tet = ScTetMeshBuffer{};

    try {
        using K = CGAL::Exact_predicates_inexact_constructions_kernel;
        using SurfaceMesh = CGAL::Surface_mesh<K::Point_3>;
        using MeshDomain = CGAL::Polyhedral_mesh_domain_with_features_3<K, SurfaceMesh>;
        using Tr = CGAL::Mesh_triangulation_3<MeshDomain, CGAL::Default, CGAL::Sequential_tag>::type;
        using C3t3 = CGAL::Mesh_complex_3_in_triangulation_3<Tr, MeshDomain::Corner_index, MeshDomain::Curve_index>;
        using MeshCriteria = CGAL::Mesh_criteria_3<Tr>;
        namespace PMP = CGAL::Polygon_mesh_processing;

        // Snap 1e-16 floating-point drift from OCCT/transforms to 1e-6m so CGAL PMP::repair_polygon_soup merges all coincident face vertices.
        auto snap = [](double v) noexcept { return std::round(v * 1.0e6) * 1.0e-6; };
        std::vector<K::Point_3> soupPoints;
        soupPoints.reserve(static_cast<std::size_t>(vertex_count));
        for (std::uint64_t i = 0; i < vertex_count; ++i) {
            soupPoints.emplace_back(
                snap(positions_xyz[i * 3U + 0U]),
                snap(positions_xyz[i * 3U + 1U]),
                snap(positions_xyz[i * 3U + 2U]));
        }
        std::vector<std::array<std::size_t, 3>> soupPolygons;
        soupPolygons.reserve(static_cast<std::size_t>(triangle_count));
        for (std::uint64_t t = 0; t < triangle_count; ++t) {
            const std::uint32_t i0 = triangle_indices[t * 3U + 0U];
            const std::uint32_t i1 = triangle_indices[t * 3U + 1U];
            const std::uint32_t i2 = triangle_indices[t * 3U + 2U];
            if (i0 < vertex_count && i1 < vertex_count && i2 < vertex_count &&
                i0 != i1 && i1 != i2 && i2 != i0) {
                soupPolygons.push_back({i0, i1, i2});
            }
        }

        PMP::repair_polygon_soup(soupPoints, soupPolygons);
        PMP::orient_polygon_soup(soupPoints, soupPolygons);

        SurfaceMesh sm;
        PMP::polygon_soup_to_polygon_mesh(soupPoints, soupPolygons, sm);
        if (sm.number_of_faces() < 4U) {
            sc_geometry_set_last_error("cgal_tetmesh", "repaired CGAL surface mesh has fewer than 4 valid faces");
            return 2;
        }
        if (CGAL::is_closed(sm)) {
            PMP::orient_to_bound_a_volume(sm);
        }

        const double effCell = std::max(1e-4, cell_size_meters);
        const double effFacet = (facet_size_meters > 0.0) ? facet_size_meters : effCell;

        MeshDomain domain(sm);
        domain.detect_features(60.0);

        MeshCriteria criteria(
            CGAL::parameters::edge_size = effFacet,
            CGAL::parameters::facet_angle = 25.0,
            CGAL::parameters::facet_size = effFacet,
            CGAL::parameters::facet_distance = effFacet * 0.02,
            CGAL::parameters::cell_radius_edge_ratio = 2.0,
            CGAL::parameters::cell_size = effCell);

        C3t3 c3t3 = CGAL::make_mesh_3<C3t3>(
            domain, criteria,
            CGAL::parameters::perturb(CGAL::parameters::time_limit = 3.0),
            CGAL::parameters::exude(CGAL::parameters::time_limit = 3.0));

        const Tr& tr = c3t3.triangulation();
        std::unordered_map<Tr::Vertex_handle, std::uint32_t> vhToIdx;
        std::vector<double> nodePos;
        std::vector<std::uint32_t> tetIdx;
        std::vector<std::uint32_t> surfIdx;

        auto getNodeIdx = [&](Tr::Vertex_handle vh) -> std::uint32_t {
            const auto it = vhToIdx.find(vh);
            if (it != vhToIdx.end()) return it->second;
            const std::uint32_t id = static_cast<std::uint32_t>(nodePos.size() / 3U);
            const auto& pt = tr.point(vh);
            nodePos.push_back(CGAL::to_double(pt.x()));
            nodePos.push_back(CGAL::to_double(pt.y()));
            nodePos.push_back(CGAL::to_double(pt.z()));
            vhToIdx.emplace(vh, id);
            return id;
        };

        for (auto cit = c3t3.cells_in_complex_begin(); cit != c3t3.cells_in_complex_end(); ++cit) {
            const K::Point_3 p0 = tr.point(cit->vertex(0)).point();
            const K::Point_3 p1 = tr.point(cit->vertex(1)).point();
            const K::Point_3 p2 = tr.point(cit->vertex(2)).point();
            const K::Point_3 p3 = tr.point(cit->vertex(3)).point();
            const double vol = CGAL::to_double(CGAL::volume(p0, p1, p2, p3));
            if (std::abs(vol) <= 1e-18) continue;

            std::uint32_t ids[4]{
                getNodeIdx(cit->vertex(0)),
                getNodeIdx(cit->vertex(1)),
                getNodeIdx(cit->vertex(2)),
                getNodeIdx(cit->vertex(3)),
            };
            if (vol < 0.0) {
                std::swap(ids[2], ids[3]);
            }
            tetIdx.insert(tetIdx.end(), {ids[0], ids[1], ids[2], ids[3]});
        }

        if (tetIdx.empty()) {
            sc_geometry_set_last_error("cgal_tetmesh", "CGAL::make_mesh_3 generated 0 tetrahedra");
            return 3;
        }

        // Exact watertight outward-oriented boundary faces directly from positive-volume tets
        struct FaceKey {
            std::uint32_t a, b, c;
            bool operator==(const FaceKey&) const = default;
        };
        struct FaceKeyHash {
            std::size_t operator()(const FaceKey& k) const noexcept {
                std::size_t h = static_cast<std::size_t>(k.a) * 73856093ULL;
                h ^= static_cast<std::size_t>(k.b) * 19349663ULL;
                h ^= static_cast<std::size_t>(k.c) * 83492791ULL;
                return h;
            }
        };
        struct BoundaryFace {
            std::uint32_t v0, v1, v2;
            std::uint32_t count;
        };
        std::unordered_map<FaceKey, BoundaryFace, FaceKeyHash> faceMap;
        faceMap.reserve(tetIdx.size());

        auto addTetFace = [&](std::uint32_t v0, std::uint32_t v1, std::uint32_t v2) {
            std::uint32_t s[3]{v0, v1, v2};
            std::sort(s, s + 3);
            const FaceKey key{s[0], s[1], s[2]};
            auto it = faceMap.find(key);
            if (it == faceMap.end()) {
                faceMap.emplace(key, BoundaryFace{v0, v1, v2, 1U});
            } else {
                ++it->second.count;
            }
        };

        for (std::size_t t = 0; t < tetIdx.size(); t += 4U) {
            const std::uint32_t a = tetIdx[t + 0U];
            const std::uint32_t b = tetIdx[t + 1U];
            const std::uint32_t c = tetIdx[t + 2U];
            const std::uint32_t d = tetIdx[t + 3U];
            addTetFace(a, c, b);
            addTetFace(a, b, d);
            addTetFace(b, c, d);
            addTetFace(c, a, d);
        }
        surfIdx.reserve(faceMap.size() * 3U);
        for (const auto& [k, f] : faceMap) {
            if (f.count == 1U) {
                surfIdx.insert(surfIdx.end(), {f.v0, f.v1, f.v2});
            }
        }

        out_tet->node_count = nodePos.size() / 3U;
        out_tet->tet_count = tetIdx.size() / 4U;
        out_tet->surface_tri_count = surfIdx.size() / 3U;
        out_tet->node_positions_xyz = static_cast<double*>(std::malloc(nodePos.size() * sizeof(double)));
        out_tet->tet_indices = static_cast<std::uint32_t*>(std::malloc(tetIdx.size() * sizeof(std::uint32_t)));
        out_tet->surface_tri_indices = static_cast<std::uint32_t*>(std::malloc(surfIdx.size() * sizeof(std::uint32_t)));
        if (out_tet->node_positions_xyz == nullptr || out_tet->tet_indices == nullptr ||
            (out_tet->surface_tri_count > 0U && out_tet->surface_tri_indices == nullptr)) {
            sc_cgal_release_tetmesh(out_tet);
            sc_geometry_set_last_error("cgal_tetmesh", "out of memory");
            return 4;
        }
        std::memcpy(out_tet->node_positions_xyz, nodePos.data(), nodePos.size() * sizeof(double));
        std::memcpy(out_tet->tet_indices, tetIdx.data(), tetIdx.size() * sizeof(std::uint32_t));
        if (!surfIdx.empty()) {
            std::memcpy(out_tet->surface_tri_indices, surfIdx.data(), surfIdx.size() * sizeof(std::uint32_t));
        }
        return 0;
    } catch (const std::exception& e) {
        sc_geometry_set_last_error("cgal_tetmesh", e.what());
        return 5;
    } catch (...) {
        sc_geometry_set_last_error("cgal_tetmesh", "unknown CGAL exception");
        return 6;
    }
}

} // extern "C"
