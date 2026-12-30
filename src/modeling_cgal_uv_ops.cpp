#include "modeling_cgal_uv_ops.h"

#include <CGAL/AABB_face_graph_triangle_primitive.h>
#include <CGAL/AABB_traits_3.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_mesh_processing/autorefinement.h>
#include <CGAL/boost/graph/border.h>
#include <CGAL/Polygon_mesh_processing/compute_normal.h>
#include <CGAL/Polygon_mesh_processing/connected_components.h>
#include <CGAL/Polygon_mesh_processing/extrude.h>
#include <CGAL/Polygon_mesh_processing/self_intersections.h>
#include <CGAL/Polygon_mesh_processing/shape_predicates.h>
#include <CGAL/Polygon_mesh_processing/interpolated_corrected_curvatures.h>
#include <CGAL/Polygon_mesh_processing/measure.h>
#include <CGAL/Polygon_mesh_processing/orient_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/orientation.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/remesh_planar_patches.h>
#include <CGAL/Polygon_mesh_processing/repair.h>
#include <CGAL/Polygon_mesh_processing/repair_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/repair_self_intersections.h>
#include <CGAL/Polygon_mesh_processing/triangulate_faces.h>
#include <CGAL/Polygon_mesh_slicer.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Surface_mesh_approximation/approximate_triangle_mesh.h>
#include <CGAL/Surface_mesh_parameterization/ARAP_parameterizer_3.h>
#include <CGAL/Surface_mesh_parameterization/Barycentric_mapping_parameterizer_3.h>
#include <CGAL/Surface_mesh_parameterization/Circular_border_parameterizer_3.h>
#include <CGAL/Surface_mesh_parameterization/Discrete_authalic_parameterizer_3.h>
#include <CGAL/Surface_mesh_parameterization/Discrete_conformal_map_parameterizer_3.h>
#include <CGAL/Surface_mesh_parameterization/LSCM_parameterizer_3.h>
#include <CGAL/Surface_mesh_parameterization/Mean_value_coordinates_parameterizer_3.h>
#include <CGAL/Surface_mesh_parameterization/parameterize.h>
#include <CGAL/Surface_mesh_shortest_path.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point3 = K::Point_3;
using Point2 = K::Point_2;
using Vector3 = K::Vector_3;
using Plane3 = K::Plane_3;
using Mesh = CGAL::Surface_mesh<Point3>;
namespace PMP = CGAL::Polygon_mesh_processing;
namespace SMP = CGAL::Surface_mesh_parameterization;
namespace VSA = CGAL::Surface_mesh_approximation;

constexpr double kPi = 3.14159265358979323846;

bool buildMeshFromRaw(const double* positions_xyz, std::uint64_t vertex_count,
                      const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
                      Mesh& out, bool preserveVertexOrder = false) {
    if (!positions_xyz || !triangle_indices || vertex_count < 3U || triangle_count == 0U) return false;
    std::vector<Point3> pts;
    pts.reserve(static_cast<std::size_t>(vertex_count));
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double x = positions_xyz[i * 3U + 0U];
        const double y = positions_xyz[i * 3U + 1U];
        const double z = positions_xyz[i * 3U + 2U];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return false;
        pts.emplace_back(x, y, z);
    }
    std::vector<std::array<std::size_t, 3>> faces;
    faces.reserve(static_cast<std::size_t>(triangle_count));
    for (std::uint64_t i = 0; i < triangle_count; ++i) {
        const std::uint32_t a = triangle_indices[i * 3U + 0U];
        const std::uint32_t b = triangle_indices[i * 3U + 1U];
        const std::uint32_t c = triangle_indices[i * 3U + 2U];
        if (a >= vertex_count || b >= vertex_count || c >= vertex_count) return false;
        if (a == b || b == c || c == a) continue;
        faces.push_back({a, b, c});
    }
    if (faces.empty()) return false;

    out.clear();
    if (preserveVertexOrder) {
        std::vector<Mesh::Vertex_index> vhs;
        vhs.reserve(pts.size());
        for (const auto& p : pts) vhs.push_back(out.add_vertex(p));
        for (const auto& f : faces) {
            if (out.add_face(vhs[f[0]], vhs[f[1]], vhs[f[2]]) == Mesh::null_face()) {
                return false;
            }
        }
        return out.number_of_faces() > 0U;
    }

    if (PMP::is_polygon_soup_a_polygon_mesh(faces)) {
        PMP::polygon_soup_to_polygon_mesh(pts, faces, out);
    } else {
        PMP::repair_polygon_soup(pts, faces);
        PMP::orient_polygon_soup(pts, faces);
        PMP::polygon_soup_to_polygon_mesh(pts, faces, out);
    }
    return !out.is_empty() && out.number_of_faces() > 0U;
}

int exportSurfaceMesh(Mesh& sm, ScMeshBuffer* out) {
    if (!out || sm.is_empty() || sm.number_of_faces() == 0U) return 3;
    if (!CGAL::is_triangle_mesh(sm) && !PMP::triangulate_faces(sm)) return 3;
    sm.collect_garbage();

    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve(sm.number_of_vertices() * 3U);
    idx.reserve(sm.number_of_faces() * 3U);
    std::unordered_map<Mesh::Vertex_index, std::uint32_t> vmap;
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
            if (k < 3) tri[static_cast<std::size_t>(k++)] = vmap[v];
        }
        if (k == 3) {
            idx.push_back(tri[0]);
            idx.push_back(tri[1]);
            idx.push_back(tri[2]);
        }
    }
    if (pos.empty() || idx.empty()) return 3;

    ScMeshBuffer res{};
    res.vertex_count = pos.size() / 3U;
    res.triangle_count = idx.size() / 3U;
    res.positions_xyz = new (std::nothrow) double[pos.size()];
    res.triangle_indices = new (std::nothrow) std::uint32_t[idx.size()];
    if (!res.positions_xyz || !res.triangle_indices) {
        delete[] res.positions_xyz;
        delete[] res.triangle_indices;
        return 3;
    }
    std::copy(pos.begin(), pos.end(), res.positions_xyz);
    std::copy(idx.begin(), idx.end(), res.triangle_indices);
    *out = res;
    return 0;
}

int exportPolylines(const std::vector<std::vector<Point3>>& polylines, ScCgalPolylineBuffer* out) {
    if (!out) return 1;
    std::uint64_t totalPts = 0;
    for (const auto& pl : polylines) totalPts += pl.size();
    ScCgalPolylineBuffer res{};
    res.polyline_count = polylines.size();
    res.total_point_count = totalPts;
    if (polylines.empty()) {
        *out = res;
        return 0;
    }
    res.polyline_sizes = new (std::nothrow) std::uint32_t[polylines.size()];
    res.points_xyz = (totalPts > 0U) ? new (std::nothrow) double[totalPts * 3U] : nullptr;
    if (!res.polyline_sizes || (totalPts > 0U && !res.points_xyz)) {
        delete[] res.polyline_sizes;
        delete[] res.points_xyz;
        return 3;
    }
    std::size_t pIdx = 0;
    for (std::size_t i = 0; i < polylines.size(); ++i) {
        res.polyline_sizes[i] = static_cast<std::uint32_t>(polylines[i].size());
        for (const auto& p : polylines[i]) {
            res.points_xyz[pIdx * 3U + 0U] = p.x();
            res.points_xyz[pIdx * 3U + 1U] = p.y();
            res.points_xyz[pIdx * 3U + 2U] = p.z();
            ++pIdx;
        }
    }
    *out = res;
    return 0;
}

// ============================================================================
// Smart Automatic UV Parameterization Helpers (CGAL-backed)
// ============================================================================

struct DiskCheck {
    bool isDisk = false;
    Mesh::Halfedge_index longestBorder = Mesh::null_halfedge();
    std::size_t borderLoops = 0;
};

DiskCheck inspectDiskTopology(const Mesh& sm) {
    DiskCheck dc{};
    if (sm.is_empty() || sm.number_of_faces() == 0U) return dc;

    // Count connected components
    std::unordered_map<Mesh::Face_index, std::size_t> ccStorage;
    auto ccMap = boost::make_assoc_property_map(ccStorage);
    const std::size_t ncc = PMP::connected_components(sm, ccMap);
    if (ncc != 1U) return dc;

    // Count border loops and find longest border
    std::vector<Mesh::Halfedge_index> borderCycles;
    CGAL::extract_boundary_cycles(sm, std::back_inserter(borderCycles));
    dc.borderLoops = borderCycles.size();
    if (dc.borderLoops != 1U) return dc;

    const auto lb = PMP::longest_border(sm);
    dc.longestBorder = lb.first;
    if (dc.longestBorder == Mesh::null_halfedge()) return dc;

    // Euler characteristic for topological disk: V - E + F == 1
    const std::int64_t chi =
        static_cast<std::int64_t>(sm.number_of_vertices()) -
        static_cast<std::int64_t>(sm.number_of_edges()) +
        static_cast<std::int64_t>(sm.number_of_faces());
    dc.isDisk = (chi == 1);
    return dc;
}

Mesh extractSubmesh(const Mesh& src, const std::vector<Mesh::Face_index>& faceList) {
    Mesh sub;
    std::unordered_map<Mesh::Vertex_index, Mesh::Vertex_index> vmap;
    vmap.reserve(faceList.size() * 2U);
    for (auto f : faceList) {
        std::array<Mesh::Vertex_index, 3> tv{};
        int k = 0;
        for (auto v : CGAL::vertices_around_face(src.halfedge(f), src)) {
            auto [it, ins] = vmap.emplace(v, Mesh::null_vertex());
            if (ins) it->second = sub.add_vertex(src.point(v));
            if (k < 3) tv[static_cast<std::size_t>(k++)] = it->second;
        }
        if (k == 3) {
            if (sub.add_face(tv[0], tv[1], tv[2]) == Mesh::null_face()) {
                // Non-manifold pinch vertex inside chart: duplicate vertices for this face
                std::array<Mesh::Vertex_index, 3> dup{};
                int d = 0;
                for (auto v : CGAL::vertices_around_face(src.halfedge(f), src)) {
                    if (d < 3) dup[static_cast<std::size_t>(d++)] = sub.add_vertex(src.point(v));
                }
                if (d == 3) sub.add_face(dup[0], dup[1], dup[2]);
            }
        }
    }
    return sub;
}

// Split a submesh into connected components as individual Meshes
std::vector<Mesh> splitConnectedComponents(const Mesh& sm) {
    std::unordered_map<Mesh::Face_index, std::size_t> ccStorage;
    auto ccMap = boost::make_assoc_property_map(ccStorage);
    const std::size_t ncc = PMP::connected_components(sm, ccMap);
    if (ncc <= 1U) return {sm};
    std::vector<std::vector<Mesh::Face_index>> buckets(ncc);
    for (auto f : sm.faces()) {
        buckets[ccStorage[f]].push_back(f);
    }
    std::vector<Mesh> out;
    out.reserve(ncc);
    for (const auto& b : buckets) {
        if (!b.empty()) {
            Mesh sub = extractSubmesh(sm, b);
            if (!sub.is_empty() && sub.number_of_faces() > 0U) out.push_back(std::move(sub));
        }
    }
    return out;
}

// Check if a chart is strictly planar (all face normals aligned within 2 deg and all vertices coplanar).
// Coplanar charts (including planar faces with circular/arbitrary holes) project isometrically with 0 seams!
bool isPlanarChart(const Mesh& chart) {
    if (chart.is_empty() || chart.number_of_faces() == 0U) return false;
    Vector3 avgN(0.0, 0.0, 0.0);
    double cx = 0.0, cy = 0.0, cz = 0.0;
    double minX = 1e30, minY = 1e30, minZ = 1e30;
    double maxX = -1e30, maxY = -1e30, maxZ = -1e30;
    std::size_t vCount = 0;
    for (auto v : chart.vertices()) {
        const Point3& p = chart.point(v);
        cx += p.x(); cy += p.y(); cz += p.z();
        minX = std::min(minX, p.x()); maxX = std::max(maxX, p.x());
        minY = std::min(minY, p.y()); maxY = std::max(maxY, p.y());
        minZ = std::min(minZ, p.z()); maxZ = std::max(maxZ, p.z());
        ++vCount;
    }
    if (vCount < 3U) return false;
    const Point3 centroid(cx / static_cast<double>(vCount),
                          cy / static_cast<double>(vCount),
                          cz / static_cast<double>(vCount));
    const double dx = maxX - minX, dy = maxY - minY, dz = maxZ - minZ;
    const double diag = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (diag <= 1e-12) return true;

    for (auto f : chart.faces()) {
        const auto h = chart.halfedge(f);
        const Point3& p0 = chart.point(chart.source(h));
        const Point3& p1 = chart.point(chart.target(h));
        const Point3& p2 = chart.point(chart.target(chart.next(h)));
        avgN = avgN + CGAL::cross_product(p1 - p0, p2 - p0);
    }
    const double nLen = std::sqrt(avgN.squared_length());
    if (nLen <= 1e-12) return false;
    const Vector3 n = avgN / nLen;

    constexpr double kCos2Deg = 0.9993908270190958; // cos(2 deg)
    for (auto f : chart.faces()) {
        const auto h = chart.halfedge(f);
        const Point3& p0 = chart.point(chart.source(h));
        const Point3& p1 = chart.point(chart.target(h));
        const Point3& p2 = chart.point(chart.target(chart.next(h)));
        const Vector3 fn = CGAL::cross_product(p1 - p0, p2 - p0);
        const double fLen = std::sqrt(fn.squared_length());
        if (fLen <= 1e-14) continue;
        if ((fn / fLen) * n < kCos2Deg) return false;
    }
    const double planeTol = std::max(1e-12, 5e-4 * diag);
    for (auto v : chart.vertices()) {
        const double dist = std::abs((chart.point(v) - centroid) * n);
        if (dist > planeTol) return false;
    }
    return true;
}

// Compute minimum dot product between face normals and area-weighted average normal
double chartMinNormalDot(const Mesh& chart) {
    Vector3 avgN(0.0, 0.0, 0.0);
    for (auto f : chart.faces()) {
        const auto h = chart.halfedge(f);
        const Point3& p0 = chart.point(chart.source(h));
        const Point3& p1 = chart.point(chart.target(h));
        const Point3& p2 = chart.point(chart.target(chart.next(h)));
        avgN = avgN + CGAL::cross_product(p1 - p0, p2 - p0);
    }
    const double nLen = std::sqrt(avgN.squared_length());
    if (nLen <= 1e-12) return 1.0;
    const Vector3 n = avgN / nLen;
    double minDot = 1.0;
    for (auto f : chart.faces()) {
        const auto h = chart.halfedge(f);
        const Point3& p0 = chart.point(chart.source(h));
        const Point3& p1 = chart.point(chart.target(h));
        const Point3& p2 = chart.point(chart.target(chart.next(h)));
        const Vector3 fn = CGAL::cross_product(p1 - p0, p2 - p0);
        const double fLen = std::sqrt(fn.squared_length());
        if (fLen <= 1e-14) continue;
        minDot = std::min(minDot, (fn / fLen) * n);
    }
    return minDot;
}

// Partition a non-disk or closed mesh into disk-like charts using CGAL VSA proxies + boundary smoothing
std::vector<Mesh> splitWithVsa(const Mesh& sm, std::size_t targetProxies) {
    const std::size_t nFaces = sm.number_of_faces();
    if (nFaces <= 2U) return {sm};
    const std::size_t kProxies = std::min<std::size_t>(std::max<std::size_t>(2U, targetProxies), nFaces);
    std::unordered_map<Mesh::Face_index, std::size_t> proxyStorage;
    auto proxyMap = boost::make_assoc_property_map(proxyStorage);
    VSA::approximate_triangle_mesh(
        sm,
        CGAL::parameters::max_number_of_proxies(kProxies)
            .number_of_iterations(30)
            .face_proxy_map(proxyMap));

    // Smooth jagged 1-triangle sawtooth teeth along chart boundaries via majority-vote neighbor pass
    for (int pass = 0; pass < 4; ++pass) {
        std::vector<std::pair<Mesh::Face_index, std::size_t>> updates;
        for (auto f : sm.faces()) {
            const std::size_t curId = proxyStorage[f];
            std::array<std::size_t, 3> nbIds{};
            int nbCount = 0;
            for (auto h : CGAL::halfedges_around_face(sm.halfedge(f), sm)) {
                auto opp = sm.opposite(h);
                if (sm.is_border(opp)) continue;
                auto nb = sm.face(opp);
                if (nb != Mesh::null_face() && nbCount < 3) {
                    nbIds[static_cast<std::size_t>(nbCount++)] = proxyStorage[nb];
                }
            }
            if (nbCount >= 2) {
                for (int i = 0; i < nbCount; ++i) {
                    if (nbIds[static_cast<std::size_t>(i)] == curId) continue;
                    int matches = 1;
                    for (int j = i + 1; j < nbCount; ++j) {
                        if (nbIds[static_cast<std::size_t>(j)] == nbIds[static_cast<std::size_t>(i)]) ++matches;
                    }
                    if (matches >= 2) {
                        updates.emplace_back(f, nbIds[static_cast<std::size_t>(i)]);
                        break;
                    }
                }
            }
        }
        if (updates.empty()) break;
        for (const auto& [f, newId] : updates) proxyStorage[f] = newId;
    }

    std::size_t maxId = 0;
    for (auto f : sm.faces()) {
        maxId = std::max(maxId, proxyStorage[f]);
    }
    std::vector<std::vector<Mesh::Face_index>> buckets(maxId + 1U);
    for (auto f : sm.faces()) {
        buckets[proxyStorage[f]].push_back(f);
    }
    std::vector<Mesh> charts;
    for (const auto& b : buckets) {
        if (b.empty()) continue;
        Mesh sub = extractSubmesh(sm, b);
        if (sub.is_empty() || sub.number_of_faces() == 0U) continue;
        auto comps = splitConnectedComponents(sub);
        for (auto& c : comps) charts.push_back(std::move(c));
    }
    if (charts.empty()) charts.push_back(sm);
    return charts;
}

// Crease-edge chart partitioning: splits ONLY along actual sharp dihedral edges (> chartAngleDeg).
// Preserves smooth organic surfaces intact for clean VSA partitioning instead of greedy BFS sawtooth cuts.
std::vector<Mesh> partitionByCreaseEdges(const Mesh& sm, double chartAngleDeg) {
    const double cosThresh = std::cos(std::clamp(chartAngleDeg, 1.0, 179.0) * (kPi / 180.0));
    std::unordered_map<Mesh::Face_index, Vector3> fNormals;
    auto fnMap = boost::make_assoc_property_map(fNormals);
    PMP::compute_face_normals(sm, fnMap);

    std::unordered_map<Mesh::Face_index, int> chartId;
    chartId.reserve(sm.number_of_faces());
    for (auto f : sm.faces()) chartId[f] = -1;

    std::vector<std::vector<Mesh::Face_index>> groups;
    for (auto seed : sm.faces()) {
        if (chartId[seed] != -1) continue;
        const int cid = static_cast<int>(groups.size());
        groups.emplace_back();
        std::queue<Mesh::Face_index> q;
        chartId[seed] = cid;
        q.push(seed);
        while (!q.empty()) {
            const auto cur = q.front();
            q.pop();
            groups[static_cast<std::size_t>(cid)].push_back(cur);
            const Vector3 curN = fNormals[cur];
            for (auto h : CGAL::halfedges_around_face(sm.halfedge(cur), sm)) {
                auto opp = sm.opposite(h);
                if (sm.is_border(opp)) continue;
                auto nb = sm.face(opp);
                if (nb == Mesh::null_face() || chartId[nb] != -1) continue;
                const Vector3 nbN = fNormals[nb];
                if (curN * nbN >= cosThresh) {
                    chartId[nb] = cid;
                    q.push(nb);
                }
            }
        }
    }

    std::vector<Mesh> charts;
    charts.reserve(groups.size());
    for (const auto& g : groups) {
        if (g.empty()) continue;
        Mesh sub = extractSubmesh(sm, g);
        if (!sub.is_empty() && sub.number_of_faces() > 0U) {
            auto comps = splitConnectedComponents(sub);
            for (auto& c : comps) charts.push_back(std::move(c));
        }
    }
    return charts;
}

// Fallback planar projection onto area-weighted average normal plane (used only for degenerate slivers)
void planarProjectUv(const Mesh& chart, std::unordered_map<Mesh::Vertex_index, Point2>& uvOut) {
    Vector3 avgN(0.0, 0.0, 0.0);
    for (auto f : chart.faces()) {
        const auto h = chart.halfedge(f);
        const Point3& p0 = chart.point(chart.source(h));
        const Point3& p1 = chart.point(chart.target(h));
        const Point3& p2 = chart.point(chart.target(chart.next(h)));
        avgN = avgN + CGAL::cross_product(p1 - p0, p2 - p0);
    }
    const double len = std::sqrt(avgN.squared_length());
    Vector3 n = (len > 1e-12) ? (avgN / len) : Vector3(0.0, 0.0, 1.0);
    Vector3 ref = (std::abs(n.z()) < 0.9) ? Vector3(0.0, 0.0, 1.0) : Vector3(1.0, 0.0, 0.0);
    Vector3 uAxis = CGAL::cross_product(ref, n);
    const double uLen = std::sqrt(uAxis.squared_length());
    uAxis = (uLen > 1e-12) ? (uAxis / uLen) : Vector3(1.0, 0.0, 0.0);
    Vector3 vAxis = CGAL::cross_product(n, uAxis);

    for (auto v : chart.vertices()) {
        const Point3& p = chart.point(v);
        const Vector3 pv(p.x(), p.y(), p.z());
        uvOut[v] = Point2(pv * uAxis, pv * vAxis);
    }
}

bool parameterizeSingleDiskChart(Mesh& chart, std::uint8_t method,
                                 std::unordered_map<Mesh::Vertex_index, Point2>& uvOut) {
    // Strictly planar charts (including planar faces with holes!) project isometrically with 0 distortion
    if (isPlanarChart(chart)) {
        planarProjectUv(chart, uvOut);
        return true;
    }

    const DiskCheck dc = inspectDiskTopology(chart);
    if (!dc.isDisk || dc.longestBorder == Mesh::null_halfedge()) {
        planarProjectUv(chart, uvOut);
        return false;
    }

    auto uvProp = chart.add_property_map<Mesh::Vertex_index, Point2>("v:uv", Point2(0.0, 0.0)).first;

    auto runMethod = [&](std::uint8_t m) -> SMP::Error_code {
        try {
            switch (m) {
                case 0: { // ARAP
                    SMP::ARAP_parameterizer_3<Mesh> param;
                    return SMP::parameterize(chart, param, dc.longestBorder, uvProp);
                }
                case 1: { // LSCM
                    SMP::LSCM_parameterizer_3<Mesh> param;
                    return SMP::parameterize(chart, param, dc.longestBorder, uvProp);
                }
                case 2: { // Discrete Conformal
                    using Border = SMP::Circular_border_arc_length_parameterizer_3<Mesh>;
                    SMP::Discrete_conformal_map_parameterizer_3<Mesh, Border> param;
                    return SMP::parameterize(chart, param, dc.longestBorder, uvProp);
                }
                case 3: { // Discrete Authalic
                    using Border = SMP::Circular_border_arc_length_parameterizer_3<Mesh>;
                    SMP::Discrete_authalic_parameterizer_3<Mesh, Border> param;
                    return SMP::parameterize(chart, param, dc.longestBorder, uvProp);
                }
                case 4: { // Barycentric (Tutte)
                    using Border = SMP::Circular_border_arc_length_parameterizer_3<Mesh>;
                    SMP::Barycentric_mapping_parameterizer_3<Mesh, Border> param;
                    return SMP::parameterize(chart, param, dc.longestBorder, uvProp);
                }
                case 5:
                default: { // Floater Mean Value Coordinates
                    SMP::Mean_value_coordinates_parameterizer_3<Mesh> param;
                    return SMP::parameterize(chart, param, dc.longestBorder, uvProp);
                }
            }
        } catch (...) {
            return SMP::ERROR_CANNOT_SOLVE_LINEAR_SYSTEM;
        }
    };

    auto tryAccept = [&](std::uint8_t m, bool strictBoxCheck) -> bool {
        if (runMethod(m) != SMP::OK) return false;
        double minU = std::numeric_limits<double>::infinity();
        double maxU = -std::numeric_limits<double>::infinity();
        double minV = std::numeric_limits<double>::infinity();
        double maxV = -std::numeric_limits<double>::infinity();
        for (auto v : chart.vertices()) {
            const Point2& uv = uvProp[v];
            if (!std::isfinite(uv.x()) || !std::isfinite(uv.y())) return false;
            minU = std::min(minU, uv.x());
            maxU = std::max(maxU, uv.x());
            minV = std::min(minV, uv.y());
            maxV = std::max(maxV, uv.y());
        }
        double posArea = 0.0, negArea = 0.0;
        for (auto f : chart.faces()) {
            const auto h = chart.halfedge(f);
            const Point2& a = uvProp[chart.source(h)];
            const Point2& b = uvProp[chart.target(h)];
            const Point2& c = uvProp[chart.target(chart.next(h))];
            const double sa = 0.5 * ((b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x()));
            if (!std::isfinite(sa)) return false;
            if (sa >= 0.0) posArea += sa;
            else negArea -= sa;
        }
        const double absArea = posArea + negArea;
        if (absArea <= 1e-12) return false;
        // Reject folded/self-overlapping free-border solutions or wild vertex spikes
        if (strictBoxCheck) {
            if (std::min(posArea, negArea) > 0.05 * absArea) return false;
            const double boxArea = (maxU - minU) * (maxV - minV);
            if (!std::isfinite(boxArea) || boxArea > 25.0 * absArea) return false;
        }
        uvOut.clear();
        for (auto v : chart.vertices()) uvOut[v] = uvProp[v];
        return true;
    };

    if (tryAccept(method, method != 5)) return true;
    if (method == 0 && tryAccept(1, true)) return true;
    if (method != 5 && tryAccept(5, false)) return true;
    uvOut.clear();
    planarProjectUv(chart, uvOut);
    return false;
}

struct PackedChart {
    Mesh mesh;
    std::unordered_map<Mesh::Vertex_index, Point2> uvs;
    double width = 0.0;
    double height = 0.0;
    double packX = 0.0;
    double packY = 0.0;
};

} // namespace

extern "C" {

void sc_cgal_uv_ops_release_mesh(ScMeshBuffer* buf) {
    if (!buf) return;
    delete[] buf->positions_xyz;
    delete[] buf->triangle_indices;
    *buf = ScMeshBuffer{};
}

void sc_cgal_uv_ops_release_uv_mesh(ScUvMeshBuffer* buf) {
    if (!buf) return;
    delete[] buf->positions_xyz;
    delete[] buf->triangle_indices;
    delete[] buf->uvs_uv;
    *buf = ScUvMeshBuffer{};
}

void sc_cgal_uv_ops_release_polylines(ScCgalPolylineBuffer* buf) {
    if (!buf) return;
    delete[] buf->points_xyz;
    delete[] buf->polyline_sizes;
    *buf = ScCgalPolylineBuffer{};
}

void sc_cgal_uv_ops_release_curvatures(ScCurvatureBuffer* buf) {
    if (!buf) return;
    delete[] buf->mean_curvature;
    delete[] buf->gaussian_curvature;
    delete[] buf->k_min;
    delete[] buf->k_max;
    delete[] buf->dir_min_xyz;
    delete[] buf->dir_max_xyz;
    *buf = ScCurvatureBuffer{};
}

int sc_cgal_parameterize_uv_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t method, double chart_angle_deg, double island_margin,
    ScUvMeshBuffer* out_mesh) {
    sc_cgal_uv_ops_release_uv_mesh(out_mesh);
    if (!out_mesh || !positions_xyz || !triangle_indices ||
        vertex_count < 3U || triangle_count == 0U ||
        method > 5U ||
        !std::isfinite(chart_angle_deg) || !(chart_angle_deg > 0.0 && chart_angle_deg <= 180.0) ||
        !std::isfinite(island_margin) || !(island_margin >= 0.0 && island_margin < 0.25)) {
        return 1;
    }
    try {
        Mesh sm;
        if (!buildMeshFromRaw(positions_xyz, vertex_count, triangle_indices, triangle_count, sm)) {
            return 2;
        }
        if (!CGAL::is_triangle_mesh(sm) && !PMP::triangulate_faces(sm)) return 3;

        // Step 1: Crease-edge chart decomposition (preserves flat faces & smooth organic surfaces intact)
        std::vector<Mesh> initialCharts;
        const DiskCheck wholeCheck = inspectDiskTopology(sm);
        if (wholeCheck.isDisk && chart_angle_deg >= 179.9) {
            initialCharts.push_back(std::move(sm));
        } else {
            initialCharts = partitionByCreaseEdges(sm, chart_angle_deg);
        }

        // Step 2: Keep planar charts intact (even with holes!); recursively split non-disk or high-curvature
        // charts via CGAL VSA until every curved chart is a true topological disk (prevents planar fallback blur).
        const double maxConeCos = std::cos(std::min(chart_angle_deg * 1.35, 110.0) * (kPi / 180.0));
        std::vector<Mesh> diskCharts;
        struct PendingChart {
            Mesh mesh;
            int depth{0};
        };
        std::vector<PendingChart> pending;
        pending.reserve(initialCharts.size());
        for (auto& ch : initialCharts) {
            pending.push_back({std::move(ch), 0});
        }
        while (!pending.empty()) {
            PendingChart cur = std::move(pending.back());
            pending.pop_back();
            if (cur.mesh.is_empty() || cur.mesh.number_of_faces() == 0U) continue;
            if (isPlanarChart(cur.mesh) || cur.mesh.number_of_faces() <= 2U || cur.depth >= 4) {
                diskCharts.push_back(std::move(cur.mesh));
                continue;
            }
            const DiskCheck dc = inspectDiskTopology(cur.mesh);
            if (dc.isDisk && (cur.depth > 0 || chartMinNormalDot(cur.mesh) >= maxConeCos)) {
                diskCharts.push_back(std::move(cur.mesh));
                continue;
            }
            const std::size_t kSplit = (cur.depth == 0) ? ((dc.borderLoops == 2U) ? 4U : 6U) : 4U;
            auto pieces = splitWithVsa(cur.mesh, kSplit);
            if (pieces.size() <= 1U) {
                diskCharts.push_back(std::move(cur.mesh));
            } else {
                for (auto& p : pieces) {
                    pending.push_back({std::move(p), cur.depth + 1});
                }
            }
        }
        if (diskCharts.empty()) return 3;

        // Step 3: Parameterize each chart via CGAL Surface_mesh_parameterization and normalize to 3D area scale
        std::vector<PackedChart> packed;
        packed.reserve(diskCharts.size());
        for (auto& ch : diskCharts) {
            if (ch.is_empty() || ch.number_of_faces() == 0U) continue;
            PackedChart pc;
            pc.mesh = std::move(ch);
            parameterizeSingleDiskChart(pc.mesh, method, pc.uvs);

            // Rotate every chart (planar and curved) to its principal 2D axis so rotated flat faces
            // and elongated strips align with UV grid axes and pack tightly instead of diagonally.
            if (pc.uvs.size() >= 3U) {
                double meanU = 0.0, meanV = 0.0;
                for (const auto& [v, uv] : pc.uvs) {
                    meanU += uv.x();
                    meanV += uv.y();
                }
                const double invN = 1.0 / static_cast<double>(pc.uvs.size());
                meanU *= invN;
                meanV *= invN;
                double cxx = 0.0, cxy = 0.0, cyy = 0.0;
                for (const auto& [v, uv] : pc.uvs) {
                    const double du = uv.x() - meanU;
                    const double dv = uv.y() - meanV;
                    cxx += du * du;
                    cxy += du * dv;
                    cyy += dv * dv;
                }
                if (std::abs(cxy) > 1e-12 || std::abs(cxx - cyy) > 1e-12) {
                    const double theta = 0.5 * std::atan2(2.0 * cxy, cxx - cyy);
                    const double cs = std::cos(-theta);
                    const double sn = std::sin(-theta);
                    for (auto& [v, uv] : pc.uvs) {
                        const double du = uv.x() - meanU;
                        const double dv = uv.y() - meanV;
                        uv = Point2(du * cs - dv * sn, du * sn + dv * cs);
                    }
                }
            }

            double minU = std::numeric_limits<double>::infinity();
            double maxU = -std::numeric_limits<double>::infinity();
            double minV = std::numeric_limits<double>::infinity();
            double maxV = -std::numeric_limits<double>::infinity();
            for (const auto& [v, uv] : pc.uvs) {
                minU = std::min(minU, uv.x());
                maxU = std::max(maxU, uv.x());
                minV = std::min(minV, uv.y());
                maxV = std::max(maxV, uv.y());
            }
            const double w2d = std::max(1e-9, maxU - minU);
            const double h2d = std::max(1e-9, maxV - minV);

            // Compute 2D parameterized area & 3D surface area for uniform texel density
            double area2d = 0.0;
            for (auto f : pc.mesh.faces()) {
                const auto h = pc.mesh.halfedge(f);
                const Point2& a = pc.uvs[pc.mesh.source(h)];
                const Point2& b = pc.uvs[pc.mesh.target(h)];
                const Point2& c = pc.uvs[pc.mesh.target(pc.mesh.next(h))];
                area2d += 0.5 * std::abs((b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x()));
            }
            const double area3d = std::max(1e-12, static_cast<double>(PMP::area(pc.mesh)));
            const double scale = (area2d > 1e-12) ? std::sqrt(area3d / area2d) : (std::sqrt(area3d) / std::max(w2d, h2d));

            for (auto& [v, uv] : pc.uvs) {
                uv = Point2((uv.x() - minU) * scale, (uv.y() - minV) * scale);
            }
            pc.width = w2d * scale;
            pc.height = h2d * scale;
            packed.push_back(std::move(pc));
        }
        if (packed.empty()) return 3;

        // Step 4: Shelf-pack UV islands into [0, 1] x [0, 1] with island_margin
        std::sort(packed.begin(), packed.end(), [](const PackedChart& a, const PackedChart& b) {
            return a.height > b.height;
        });

        double maxW = 0.0;
        double sumAreaBox = 0.0;
        for (const auto& pc : packed) {
            maxW = std::max(maxW, pc.width);
            sumAreaBox += pc.width * pc.height;
        }
        const double estSide = std::max(maxW, std::sqrt(std::max(1e-12, sumAreaBox)) * 1.18);
        const double pad = (packed.size() > 1U) ? (island_margin * estSide) : 0.0;
        const double targetRowWidth = std::max(maxW + pad, estSide);

        double cursorX = 0.0;
        double cursorY = 0.0;
        double rowHeight = 0.0;
        double atlasW = 0.0;
        double atlasH = 0.0;
        for (auto& pc : packed) {
            if (cursorX > 0.0 && cursorX + pc.width > targetRowWidth) {
                cursorX = 0.0;
                cursorY += rowHeight + pad;
                rowHeight = 0.0;
            }
            pc.packX = cursorX;
            pc.packY = cursorY;
            cursorX += pc.width + pad;
            rowHeight = std::max(rowHeight, pc.height);
            atlasW = std::max(atlasW, pc.packX + pc.width);
            atlasH = std::max(atlasH, pc.packY + pc.height);
        }
        const double atlasSpan = std::max({1e-12, atlasW, atlasH});
        const double outerMargin = (packed.size() > 1U) ? (0.5 * island_margin) : 0.0;
        const double normScale = (1.0 - 2.0 * outerMargin) / atlasSpan;

        // Step 5: Emit seam-split mesh with clean per-vertex UVs in [0, 1]^2
        std::vector<double> outPos;
        std::vector<double> outUv;
        std::vector<std::uint32_t> outIdx;
        for (const auto& pc : packed) {
            std::unordered_map<Mesh::Vertex_index, std::uint32_t> vmap;
            vmap.reserve(pc.mesh.number_of_vertices());
            for (auto v : pc.mesh.vertices()) {
                const Point3& p = pc.mesh.point(v);
                const Point2& uv = pc.uvs.at(v);
                vmap[v] = static_cast<std::uint32_t>(outPos.size() / 3U);
                outPos.push_back(p.x());
                outPos.push_back(p.y());
                outPos.push_back(p.z());
                const double u = std::clamp(outerMargin + (pc.packX + uv.x()) * normScale, 0.0, 1.0);
                const double vCoord = std::clamp(outerMargin + (pc.packY + uv.y()) * normScale, 0.0, 1.0);
                outUv.push_back(u);
                outUv.push_back(vCoord);
            }
            for (auto f : pc.mesh.faces()) {
                std::array<std::uint32_t, 3> tri{};
                int k = 0;
                for (auto v : CGAL::vertices_around_face(pc.mesh.halfedge(f), pc.mesh)) {
                    if (k < 3) tri[static_cast<std::size_t>(k++)] = vmap[v];
                }
                if (k == 3) {
                    outIdx.push_back(tri[0]);
                    outIdx.push_back(tri[1]);
                    outIdx.push_back(tri[2]);
                }
            }
        }
        if (outPos.empty() || outIdx.empty()) return 3;

        ScUvMeshBuffer res{};
        res.vertex_count = outPos.size() / 3U;
        res.triangle_count = outIdx.size() / 3U;
        res.chart_count = static_cast<std::uint32_t>(packed.size());
        res.positions_xyz = new (std::nothrow) double[outPos.size()];
        res.triangle_indices = new (std::nothrow) std::uint32_t[outIdx.size()];
        res.uvs_uv = new (std::nothrow) double[outUv.size()];
        if (!res.positions_xyz || !res.triangle_indices || !res.uvs_uv) {
            delete[] res.positions_xyz;
            delete[] res.triangle_indices;
            delete[] res.uvs_uv;
            return 3;
        }
        std::copy(outPos.begin(), outPos.end(), res.positions_xyz);
        std::copy(outIdx.begin(), outIdx.end(), res.triangle_indices);
        std::copy(outUv.begin(), outUv.end(), res.uvs_uv);
        *out_mesh = res;
        return 0;
    } catch (...) {
        sc_cgal_uv_ops_release_uv_mesh(out_mesh);
        return 3;
    }
}

int sc_cgal_geodesic_path_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double sx, double sy, double sz,
    double tx, double ty, double tz,
    ScCgalPolylineBuffer* out_path) {
    sc_cgal_uv_ops_release_polylines(out_path);
    if (!out_path || !positions_xyz || !triangle_indices ||
        vertex_count < 3U || triangle_count == 0U ||
        !std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(sz) ||
        !std::isfinite(tx) || !std::isfinite(ty) || !std::isfinite(tz)) {
        return 1;
    }
    try {
        Mesh sm;
        if (!buildMeshFromRaw(positions_xyz, vertex_count, triangle_indices, triangle_count, sm)) {
            return 2;
        }
        if (!CGAL::is_triangle_mesh(sm) && !PMP::triangulate_faces(sm)) return 3;

        using Traits = CGAL::Surface_mesh_shortest_path_traits<K, Mesh>;
        using ShortestPath = CGAL::Surface_mesh_shortest_path<Traits>;
        using AABBPrimitive = CGAL::AABB_face_graph_triangle_primitive<Mesh>;
        using AABBTraits = CGAL::AABB_traits_3<K, AABBPrimitive>;
        using AABBTree = CGAL::AABB_tree<AABBTraits>;

        ShortestPath sp(sm);
        AABBTree tree;
        sp.build_aabb_tree(tree);
        const auto startLoc = sp.locate(Point3(sx, sy, sz), tree);
        const auto targetLoc = sp.locate(Point3(tx, ty, tz), tree);
        sp.add_source_point(startLoc.first, startLoc.second);

        std::vector<Point3> pts;
        sp.shortest_path_points_to_source_points(targetLoc.first, targetLoc.second, std::back_inserter(pts));
        if (pts.empty()) return 3;
        // CGAL outputs points from target to source; reverse to start -> target
        std::reverse(pts.begin(), pts.end());
        return exportPolylines({pts}, out_path);
    } catch (...) {
        sc_cgal_uv_ops_release_polylines(out_path);
        return 3;
    }
}

int sc_cgal_curvatures_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double ball_radius,
    ScCurvatureBuffer* out_curv) {
    sc_cgal_uv_ops_release_curvatures(out_curv);
    if (!out_curv || !positions_xyz || !triangle_indices ||
        vertex_count < 3U || triangle_count == 0U || !std::isfinite(ball_radius)) {
        return 1;
    }
    try {
        Mesh sm;
        if (!buildMeshFromRaw(positions_xyz, vertex_count, triangle_indices, triangle_count, sm, true)) {
            return 2;
        }
        if (!CGAL::is_triangle_mesh(sm) && !PMP::triangulate_faces(sm)) return 3;

        using PC = PMP::Principal_curvatures_and_directions<K>;
        auto meanMap = sm.add_property_map<Mesh::Vertex_index, double>("v:mean_curv", 0.0).first;
        auto gaussMap = sm.add_property_map<Mesh::Vertex_index, double>("v:gauss_curv", 0.0).first;
        auto pcMap = sm.add_property_map<Mesh::Vertex_index, PC>("v:pc_curv", PC{}).first;

        const double radius = (ball_radius > 0.0) ? ball_radius : -1.0;
        PMP::interpolated_corrected_curvatures(
            sm,
            CGAL::parameters::vertex_mean_curvature_map(meanMap)
                .vertex_Gaussian_curvature_map(gaussMap)
                .vertex_principal_curvatures_and_directions_map(pcMap)
                .ball_radius(radius));

        const std::uint64_t n = sm.number_of_vertices();
        ScCurvatureBuffer res{};
        res.vertex_count = n;
        res.mean_curvature = new (std::nothrow) double[n];
        res.gaussian_curvature = new (std::nothrow) double[n];
        res.k_min = new (std::nothrow) double[n];
        res.k_max = new (std::nothrow) double[n];
        res.dir_min_xyz = new (std::nothrow) double[n * 3U];
        res.dir_max_xyz = new (std::nothrow) double[n * 3U];
        if (!res.mean_curvature || !res.gaussian_curvature || !res.k_min || !res.k_max ||
            !res.dir_min_xyz || !res.dir_max_xyz) {
            sc_cgal_uv_ops_release_curvatures(&res);
            return 3;
        }

        std::size_t i = 0;
        for (auto v : sm.vertices()) {
            res.mean_curvature[i] = meanMap[v];
            res.gaussian_curvature[i] = gaussMap[v];
            const PC& pc = pcMap[v];
            res.k_min[i] = pc.min_curvature;
            res.k_max[i] = pc.max_curvature;
            res.dir_min_xyz[i * 3U + 0U] = pc.min_direction.x();
            res.dir_min_xyz[i * 3U + 1U] = pc.min_direction.y();
            res.dir_min_xyz[i * 3U + 2U] = pc.min_direction.z();
            res.dir_max_xyz[i * 3U + 0U] = pc.max_direction.x();
            res.dir_max_xyz[i * 3U + 1U] = pc.max_direction.y();
            res.dir_max_xyz[i * 3U + 2U] = pc.max_direction.z();
            ++i;
        }
        *out_curv = res;
        return 0;
    } catch (...) {
        sc_cgal_uv_ops_release_curvatures(out_curv);
        return 3;
    }
}

int sc_cgal_slice_planes_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const double* planes_abcd, std::uint64_t plane_count,
    ScCgalPolylineBuffer* out_polylines) {
    sc_cgal_uv_ops_release_polylines(out_polylines);
    if (!out_polylines || !positions_xyz || !triangle_indices || !planes_abcd ||
        vertex_count < 3U || triangle_count == 0U || plane_count == 0U) {
        return 1;
    }
    try {
        Mesh sm;
        if (!buildMeshFromRaw(positions_xyz, vertex_count, triangle_indices, triangle_count, sm)) {
            return 2;
        }
        if (!CGAL::is_triangle_mesh(sm) && !PMP::triangulate_faces(sm)) return 3;

        CGAL::Polygon_mesh_slicer<Mesh, K> slicer(sm);
        std::vector<std::vector<Point3>> allPolylines;
        for (std::uint64_t i = 0; i < plane_count; ++i) {
            const double a = planes_abcd[i * 4U + 0U];
            const double b = planes_abcd[i * 4U + 1U];
            const double c = planes_abcd[i * 4U + 2U];
            const double d = planes_abcd[i * 4U + 3U];
            if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c) || !std::isfinite(d)) return 1;
            if (a * a + b * b + c * c <= 1e-24) return 1;
            slicer(Plane3(a, b, c, d), std::back_inserter(allPolylines));
        }
        return exportPolylines(allPolylines, out_polylines);
    } catch (...) {
        sc_cgal_uv_ops_release_polylines(out_polylines);
        return 3;
    }
}

int sc_cgal_extrude_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t mode, double offset_or_dx, double dy, double dz,
    ScMeshBuffer* out_mesh) {
    sc_cgal_uv_ops_release_mesh(out_mesh);
    if (!out_mesh || !positions_xyz || !triangle_indices ||
        vertex_count < 3U || triangle_count == 0U || mode > 1U ||
        !std::isfinite(offset_or_dx) || !std::isfinite(dy) || !std::isfinite(dz)) {
        return 1;
    }
    try {
        Mesh input;
        if (!buildMeshFromRaw(positions_xyz, vertex_count, triangle_indices, triangle_count, input)) {
            return 2;
        }
        if (!CGAL::is_triangle_mesh(input)) PMP::triangulate_faces(input);

        // Each component needs a boundary to stitch the two caps together.
        // A closed component would produce two unrelated, possibly intersecting shells.
        auto component = input.add_property_map<Mesh::Face_index, std::size_t>("f:component", 0).first;
        std::vector<bool> open(PMP::connected_components(input, component), false);
        for (auto h : input.halfedges()) {
            if (input.is_border(h)) open[component[input.face(input.opposite(h))]] = true;
        }
        if (std::find(open.begin(), open.end(), false) != open.end()) return 3;
        for (auto f : input.faces()) {
            if (PMP::is_degenerate_triangle_face(f, input)) return 3;
        }

        Mesh output;
        if (mode == 0U) {
            // Normal-direction shell thickening (strictly positive thickness)
            if (!(offset_or_dx > 1e-12)) return 1;
            auto vNormals = input.add_property_map<Mesh::Vertex_index, Vector3>("v:nrm", Vector3(0.0, 0.0, 0.0)).first;
            PMP::compute_vertex_normals(input, vNormals);
            const double halfT = 0.5 * offset_or_dx;
            auto bot = [&](const Mesh::Vertex_index& vin, const Mesh::Vertex_index& vout) {
                output.point(vout) = input.point(vin) - vNormals[vin] * halfT;
            };
            auto top = [&](const Mesh::Vertex_index& vin, const Mesh::Vertex_index& vout) {
                output.point(vout) = input.point(vin) + vNormals[vin] * halfT;
            };
            PMP::extrude_mesh(input, output, bot, top);
        } else {
            // Directional extrusion along (dx, dy, dz)
            const double len2 = offset_or_dx * offset_or_dx + dy * dy + dz * dz;
            if (len2 <= 1e-24) return 1;
            PMP::extrude_mesh(input, output, Vector3(offset_or_dx, dy, dz));
        }

        if (!CGAL::is_closed(output) || !CGAL::is_triangle_mesh(output)) return 3;
        for (auto f : output.faces()) {
            if (PMP::is_degenerate_triangle_face(f, output)) return 3;
        }
        // orient_to_bound_a_volume requires a non-self-intersecting surface.
        if (PMP::does_self_intersect(output)) return 3;
        PMP::orient_to_bound_a_volume(output);
        return exportSurfaceMesh(output, out_mesh);
    } catch (...) {
        sc_cgal_uv_ops_release_mesh(out_mesh);
        return 3;
    }
}

int sc_cgal_remesh_planar_patches_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double max_angle_deg, double max_offset,
    ScMeshBuffer* out_mesh) {
    sc_cgal_uv_ops_release_mesh(out_mesh);
    if (!out_mesh || !positions_xyz || !triangle_indices ||
        vertex_count < 3U || triangle_count == 0U ||
        !std::isfinite(max_angle_deg) || !(max_angle_deg >= 0.0 && max_angle_deg < 90.0) ||
        !std::isfinite(max_offset) || !(max_offset >= 0.0)) {
        return 1;
    }
    try {
        Mesh input;
        if (!buildMeshFromRaw(positions_xyz, vertex_count, triangle_indices, triangle_count, input)) {
            return 2;
        }
        if (!CGAL::is_triangle_mesh(input)) PMP::triangulate_faces(input);

        Mesh output;
        const double cosAngle = std::cos(max_angle_deg * (kPi / 180.0));
        PMP::remesh_planar_patches(
            input, output,
            CGAL::parameters::cosine_of_maximum_angle(cosAngle)
                .maximum_offset(max_offset));
        if (output.is_empty() || output.number_of_faces() == 0U) return 3;
        if (!CGAL::is_triangle_mesh(output) && !PMP::triangulate_faces(output)) return 3;
        if (CGAL::is_closed(output)) PMP::orient_to_bound_a_volume(output);
        return exportSurfaceMesh(output, out_mesh);
    } catch (...) {
        sc_cgal_uv_ops_release_mesh(out_mesh);
        return 3;
    }
}

int sc_cgal_repair_or_autorefine_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t mode,
    ScMeshBuffer* out_mesh) {
    sc_cgal_uv_ops_release_mesh(out_mesh);
    if (!out_mesh || !positions_xyz || !triangle_indices ||
        vertex_count < 3U || triangle_count == 0U || mode > 1U) {
        return 1;
    }
    try {
        Mesh sm;
        if (!buildMeshFromRaw(positions_xyz, vertex_count, triangle_indices, triangle_count, sm)) {
            return 2;
        }
        if (!CGAL::is_triangle_mesh(sm) && !PMP::triangulate_faces(sm)) return 3;

        if (mode == 0U) {
            PMP::experimental::remove_self_intersections(sm);
        } else {
            PMP::autorefine(sm);
        }
        if (sm.is_empty() || sm.number_of_faces() == 0U) return 3;
        if (CGAL::is_closed(sm)) PMP::orient_to_bound_a_volume(sm);
        return exportSurfaceMesh(sm, out_mesh);
    } catch (...) {
        sc_cgal_uv_ops_release_mesh(out_mesh);
        return 3;
    }
}

int sc_cgal_approximate_vsa_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t max_proxies, double min_error_drop,
    ScMeshBuffer* out_mesh) {
    sc_cgal_uv_ops_release_mesh(out_mesh);
    if (!out_mesh || !positions_xyz || !triangle_indices ||
        vertex_count < 3U || triangle_count == 0U ||
        max_proxies < 4U ||
        !std::isfinite(min_error_drop) || !(min_error_drop >= 0.0)) {
        return 1;
    }
    try {
        Mesh sm;
        if (!buildMeshFromRaw(positions_xyz, vertex_count, triangle_indices, triangle_count, sm)) {
            return 2;
        }
        if (!CGAL::is_triangle_mesh(sm) && !PMP::triangulate_faces(sm)) return 3;

        std::vector<Point3> anchors;
        std::vector<std::array<std::size_t, 3>> triangles;
        if (!VSA::approximate_triangle_mesh(
            sm,
            CGAL::parameters::max_number_of_proxies(static_cast<std::size_t>(max_proxies))
                .min_error_drop(min_error_drop)
                .anchors(std::back_inserter(anchors))
                .triangles(std::back_inserter(triangles)))) return 3;
        if (anchors.empty() || triangles.empty()) return 3;

        Mesh outSm;
        PMP::polygon_soup_to_polygon_mesh(anchors, triangles, outSm);
        if (outSm.number_of_faces() != triangles.size() ||
            (CGAL::is_closed(sm) && !CGAL::is_closed(outSm)) ||
            PMP::does_self_intersect(outSm)) return 3;
        if (CGAL::is_closed(outSm)) PMP::orient_to_bound_a_volume(outSm);
        return exportSurfaceMesh(outSm, out_mesh);
    } catch (...) {
        sc_cgal_uv_ops_release_mesh(out_mesh);
        return 3;
    }
}

} // extern "C"
