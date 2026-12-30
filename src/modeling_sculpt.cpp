#include "modeling_sculpt.h"
#include "modeling_cgal.h"

#include <CGAL/AABB_face_graph_triangle_primitive.h>
#include <CGAL/AABB_traits_3.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_mesh_processing/compute_normal.h>
#include <CGAL/Polygon_mesh_processing/orientation.h>
#include <CGAL/Polygon_mesh_processing/repair.h>
#include <CGAL/Polygon_mesh_processing/stitch_borders.h>
#include <CGAL/Polygon_mesh_processing/triangulate_faces.h>
#include <CGAL/Side_of_triangle_mesh.h>
#include <CGAL/Fuzzy_sphere.h>
#include <CGAL/Kd_tree.h>
#include <CGAL/Search_traits_3.h>
#include <CGAL/Search_traits_adapter.h>
#include <CGAL/Polygon_mesh_processing/repair_polygon_soup.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/subdivision_method_3.h>

#include <manifold/cross_section.h>
#include <manifold/manifold.h>
#include <manifold/polygon.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <new>
#include <numeric>
#include <random>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point3 = K::Point_3;
using Vector3 = K::Vector_3;
using CgalMesh = CGAL::Surface_mesh<Point3>;
namespace PMP = CGAL::Polygon_mesh_processing;

constexpr double kPi = 3.14159265358979323846;

int allocOutMesh(const std::vector<double>& pos,
                 const std::vector<std::uint32_t>& idx,
                 ScMeshBuffer* out) noexcept {
    if (!out || pos.size() % 3 != 0 || idx.size() % 3 != 0) return 1;
    const std::uint64_t vCount = pos.size() / 3;
    const std::uint64_t tCount = idx.size() / 3;
    ScMeshBuffer res{};
    res.vertex_count = vCount;
    res.triangle_count = tCount;
    if (vCount > 0) {
        res.positions_xyz = new (std::nothrow) double[pos.size()];
        if (!res.positions_xyz) return 3;
        std::copy(pos.begin(), pos.end(), res.positions_xyz);
    }
    if (tCount > 0) {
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

bool validateInput(const double* pos, std::uint64_t vCount,
                   const std::uint32_t* idx, std::uint64_t tCount) noexcept {
    if ((vCount > 0 && !pos) || (tCount > 0 && !idx)) return false;
    for (std::uint64_t i = 0; i < vCount * 3; ++i) {
        if (!std::isfinite(pos[i])) return false;
    }
    for (std::uint64_t i = 0; i < tCount * 3; ++i) {
        if (idx[i] >= vCount) return false;
    }
    return true;
}

bool buildCgalMesh(const double* pos, std::uint64_t vCount,
                   const std::uint32_t* idx, std::uint64_t tCount,
                   CgalMesh& sm, bool stitch=true) {
    if (!validateInput(pos, vCount, idx, tCount)) return false;
    sm.clear();
    std::vector<CgalMesh::Vertex_index> verts(vCount);
    for (std::uint64_t i = 0; i < vCount; ++i) {
        verts[i] = sm.add_vertex(Point3(pos[i * 3 + 0], pos[i * 3 + 1], pos[i * 3 + 2]));
    }
    for (std::uint64_t t = 0; t < tCount; ++t) {
        const auto a = idx[t * 3 + 0];
        const auto b = idx[t * 3 + 1];
        const auto c = idx[t * 3 + 2];
        if (a == b || b == c || c == a) return false;
        if (sm.add_face(verts[a], verts[b], verts[c]) == CgalMesh::null_face()) return false;
    }
    if (stitch && !CGAL::is_closed(sm)) {
        PMP::stitch_borders(sm);
        sm.collect_garbage();
    }
    return sm.number_of_faces() > 0;
}

int exportCgalMesh(CgalMesh& sm, ScMeshBuffer* out) {
    if (sm.number_of_faces() == 0) return 2;
    if (!CGAL::is_triangle_mesh(sm) && !PMP::triangulate_faces(sm)) return 2;
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve(sm.number_of_vertices() * 3);
    idx.reserve(sm.number_of_faces() * 3);
    std::unordered_map<CgalMesh::Vertex_index, std::uint32_t> vmap;
    vmap.reserve(sm.number_of_vertices());
    for (auto v : sm.vertices()) {
        if (sm.is_removed(v)) continue;
        const auto& p = sm.point(v);
        vmap[v] = static_cast<std::uint32_t>(pos.size() / 3);
        pos.push_back(p.x());
        pos.push_back(p.y());
        pos.push_back(p.z());
    }
    for (auto f : sm.faces()) {
        if (sm.is_removed(f)) continue;
        std::array<std::uint32_t, 3> tri{};
        int k = 0;
        for (auto v : CGAL::vertices_around_face(sm.halfedge(f), sm)) {
            if (k < 3) tri[static_cast<std::size_t>(k)] = vmap[v];
            ++k;
        }
        if (k != 3) return 2;
        idx.insert(idx.end(),tri.begin(),tri.end());
    }
    return allocOutMesh(pos, idx, out);
}

int exportManifold(const manifold::Manifold& m, ScMeshBuffer* out) {
    const auto gl = m.GetMeshGL64();
    const std::size_t vCount = gl.NumVert();
    std::vector<double> pos(vCount * 3);
    for (std::size_t i = 0; i < vCount; ++i) {
        const auto p = gl.GetVertPos(i);
        pos[i * 3 + 0] = p[0];
        pos[i * 3 + 1] = p[1];
        pos[i * 3 + 2] = p[2];
    }
    std::vector<std::uint32_t> idx(gl.triVerts.size());
    for (std::size_t i = 0; i < gl.triVerts.size(); ++i) {
        idx[i] = static_cast<std::uint32_t>(gl.triVerts[i]);
    }
    return allocOutMesh(pos, idx, out);
}

manifold::MeshGL64 toManifoldGL(const double* pos, std::uint64_t vCount,
                                const std::uint32_t* idx, std::uint64_t tCount) {
    manifold::MeshGL64 gl;
    gl.numProp = 3;
    gl.vertProperties.assign(pos, pos + vCount * 3);
    gl.triVerts.assign(idx, idx + tCount * 3);
    gl.Merge();
    return gl;
}

std::vector<double> computeVertexNormals(const double* pos, std::uint64_t vCount,
                                         const std::uint32_t* idx, std::uint64_t tCount) {
    std::vector<double> nrm(vCount * 3, 0.0);
    for (std::uint64_t t = 0; t < tCount; ++t) {
        const auto i0 = idx[t * 3 + 0];
        const auto i1 = idx[t * 3 + 1];
        const auto i2 = idx[t * 3 + 2];
        const double ux = pos[i1 * 3 + 0] - pos[i0 * 3 + 0];
        const double uy = pos[i1 * 3 + 1] - pos[i0 * 3 + 1];
        const double uz = pos[i1 * 3 + 2] - pos[i0 * 3 + 2];
        const double vx = pos[i2 * 3 + 0] - pos[i0 * 3 + 0];
        const double vy = pos[i2 * 3 + 1] - pos[i0 * 3 + 1];
        const double vz = pos[i2 * 3 + 2] - pos[i0 * 3 + 2];
        const double nx = uy * vz - uz * vy;
        const double ny = uz * vx - ux * vz;
        const double nz = ux * vy - uy * vx;
        for (const auto vi : {i0, i1, i2}) {
            nrm[vi * 3 + 0] += nx;
            nrm[vi * 3 + 1] += ny;
            nrm[vi * 3 + 2] += nz;
        }
    }
    for (std::uint64_t i = 0; i < vCount; ++i) {
        const double l = std::sqrt(
            nrm[i * 3 + 0] * nrm[i * 3 + 0] +
            nrm[i * 3 + 1] * nrm[i * 3 + 1] +
            nrm[i * 3 + 2] * nrm[i * 3 + 2]);
        if (l > 1e-12) {
            nrm[i * 3 + 0] /= l;
            nrm[i * 3 + 1] /= l;
            nrm[i * 3 + 2] /= l;
        } else {
            nrm[i * 3 + 1] = 1.0;
        }
    }
    return nrm;
}

void computeBounds(const double* pos, std::uint64_t vCount,
                   std::array<double, 3>& bMin, std::array<double, 3>& bMax) {
    bMin = {std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::infinity()};
    bMax = {-std::numeric_limits<double>::infinity(),
            -std::numeric_limits<double>::infinity(),
            -std::numeric_limits<double>::infinity()};
    for (std::uint64_t i = 0; i < vCount; ++i) {
        for (std::size_t c = 0; c < 3; ++c) {
            bMin[c] = std::min(bMin[c], pos[i * 3 + c]);
            bMax[c] = std::max(bMax[c], pos[i * 3 + c]);
        }
    }
    if (vCount == 0) {
        bMin = {0.0, 0.0, 0.0};
        bMax = {0.0, 0.0, 0.0};
    }
}

// Deterministic 3D gradient/value noise for procedural artistic displacement
double hash3(std::int64_t ix, std::int64_t iy, std::int64_t iz, std::uint32_t seed) noexcept {
    std::uint64_t h = static_cast<std::uint64_t>(ix) * 73856093ULL ^
                      static_cast<std::uint64_t>(iy) * 19349663ULL ^
                      static_cast<std::uint64_t>(iz) * 83492791ULL ^
                      static_cast<std::uint64_t>(seed) * 2654435761ULL;
    h ^= h >> 33;
    h *= 0xff51afd7ed558ccdULL;
    h ^= h >> 33;
    h *= 0xc4ceb9fe1a85ec53ULL;
    h ^= h >> 33;
    return static_cast<double>(h & 0xFFFFFFFFULL) / static_cast<double>(0xFFFFFFFFULL) * 2.0 - 1.0;
}

double valueNoise3(double x, double y, double z, std::uint32_t seed) noexcept {
    const double sx = std::floor(x);
    const double sy = std::floor(y);
    const double sz = std::floor(z);
    const double fx = x - sx;
    const double fy = y - sy;
    const double fz = z - sz;
    const std::int64_t ix = static_cast<std::int64_t>(std::fmod(sx, 4294967296.0));
    const std::int64_t iy = static_cast<std::int64_t>(std::fmod(sy, 4294967296.0));
    const std::int64_t iz = static_cast<std::int64_t>(std::fmod(sz, 4294967296.0));
    const auto s = [](double t) { return t * t * (3.0 - 2.0 * t); };
    const double ux = s(fx), uy = s(fy), uz = s(fz);
    auto lerp = [](double a, double b, double t) { return a + (b - a) * t; };
    const double n000 = hash3(ix, iy, iz, seed);
    const double n100 = hash3(ix + 1, iy, iz, seed);
    const double n010 = hash3(ix, iy + 1, iz, seed);
    const double n110 = hash3(ix + 1, iy + 1, iz, seed);
    const double n001 = hash3(ix, iy, iz + 1, seed);
    const double n101 = hash3(ix + 1, iy, iz + 1, seed);
    const double n011 = hash3(ix, iy + 1, iz + 1, seed);
    const double n111 = hash3(ix + 1, iy + 1, iz + 1, seed);
    return lerp(
        lerp(lerp(n000, n100, ux), lerp(n010, n110, ux), uy),
        lerp(lerp(n001, n101, ux), lerp(n011, n111, ux), uy),
        uz);
}

double fbmNoise3(double x, double y, double z, std::uint32_t octaves, std::uint32_t seed) noexcept {
    double sum = 0.0, amp = 0.5, freq = 1.0, norm = 0.0;
    const std::uint32_t oct = std::clamp(octaves, 1U, 8U);
    for (std::uint32_t o = 0; o < oct; ++o) {
        sum += amp * valueNoise3(x * freq, y * freq, z * freq, seed + o * 101U);
        norm += amp;
        amp *= 0.5;
        freq *= 2.03;
    }
    return norm > 0.0 ? (sum / norm) : 0.0;
}

} // namespace

extern "C" {

// ============================================================================
// Category A: CGAL Subdivision & Artistic Topology
// ============================================================================

int sc_art_triangulate_face3(const double* xyz, const std::uint32_t* face,
                             std::size_t count, std::uint32_t* triangles) {
    // Process each polygon independently so UV seams and the original
    // vertex numbering survive the triangulation.
    CgalMesh sm;
    std::vector<CgalMesh::Vertex_index> ring;
    ring.reserve(count);
    for (std::size_t i=0;i<count;++i) {
        const auto* point=xyz+3ULL*face[i];
        ring.push_back(sm.add_vertex(Point3(point[0],point[1],point[2])));
    }
    if (sm.add_face(ring)==CgalMesh::null_face() || !PMP::triangulate_faces(sm) ||
        !CGAL::is_triangle_mesh(sm) || sm.number_of_faces()!=count-2 || sm.number_of_vertices()!=count)
        return 1;
    for (auto f:sm.faces())
        for (auto v:CGAL::vertices_around_face(sm.halfedge(f),sm))
            *triangles++=face[v.idx()];
    return 0;
}

int sc_art_subdivide_catmull_clark_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t iterations, ScMeshBuffer* out_mesh) {
    CgalMesh sm;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm)) return 1;
    const unsigned steps = std::clamp(iterations, 1U, 4U);
    CGAL::Subdivision_method_3::CatmullClark_subdivision(sm, CGAL::parameters::number_of_iterations(steps));
    return exportCgalMesh(sm, out_mesh);
}

int sc_art_subdivide_doo_sabin_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t iterations, ScMeshBuffer* out_mesh) {
    CgalMesh sm;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm)) return 1;
    const unsigned steps = std::clamp(iterations, 1U, 3U);
    CGAL::Subdivision_method_3::DooSabin_subdivision(sm, CGAL::parameters::number_of_iterations(steps));
    return exportCgalMesh(sm, out_mesh);
}

int sc_art_subdivide_sqrt3_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t iterations, ScMeshBuffer* out_mesh) {
    CgalMesh sm;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm)) return 1;
    const unsigned steps = std::clamp(iterations, 1U, 4U);
    CGAL::Subdivision_method_3::Sqrt3_subdivision(sm, CGAL::parameters::number_of_iterations(steps));
    return exportCgalMesh(sm, out_mesh);
}

int sc_art_dual_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh) {
    CgalMesh sm;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm)) return 1;
    std::unordered_map<CgalMesh::Face_index, std::uint32_t> faceToDualVert;
    std::vector<double> pos;
    pos.reserve(sm.number_of_faces() * 3);
    for (auto f : sm.faces()) {
        double sx = 0.0, sy = 0.0, sz = 0.0;
        int cnt = 0;
        for (auto v : CGAL::vertices_around_face(sm.halfedge(f), sm)) {
            const auto& p = sm.point(v);
            sx += p.x(); sy += p.y(); sz += p.z();
            ++cnt;
        }
        if (cnt > 0) {
            faceToDualVert[f] = static_cast<std::uint32_t>(pos.size() / 3);
            pos.push_back(sx / cnt);
            pos.push_back(sy / cnt);
            pos.push_back(sz / cnt);
        }
    }
    std::vector<std::uint32_t> idx;
    for (auto v : sm.vertices()) {
        std::vector<std::uint32_t> ring;
        if (sm.is_isolated(v)) continue;
        for (auto h : CGAL::halfedges_around_target(v, sm)) {
            if (!sm.is_border(h)) {
                auto f = sm.face(h);
                if (auto it = faceToDualVert.find(f); it != faceToDualVert.end()) {
                    ring.push_back(it->second);
                }
            }
        }
        if (ring.size() >= 3) {
            // halfedges_around_target visits the dual ring clockwise.
            std::reverse(ring.begin(),ring.end());
            const auto start=idx.size();
            idx.resize(start+3*(ring.size()-2));
            if (sc_art_triangulate_face3(pos.data(),ring.data(),ring.size(),idx.data()+start))
                return 2;
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_poke_faces_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double poke_offset_meters, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !std::isfinite(poke_offset_meters)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    std::vector<std::uint32_t> idx;
    pos.reserve((vertex_count + triangle_count) * 3);
    idx.reserve(triangle_count * 9);
    for (std::uint64_t t = 0; t < triangle_count; ++t) {
        const auto i0 = triangle_indices[t * 3 + 0];
        const auto i1 = triangle_indices[t * 3 + 1];
        const auto i2 = triangle_indices[t * 3 + 2];
        const double ux = pos[i1 * 3 + 0] - pos[i0 * 3 + 0];
        const double uy = pos[i1 * 3 + 1] - pos[i0 * 3 + 1];
        const double uz = pos[i1 * 3 + 2] - pos[i0 * 3 + 2];
        const double vx = pos[i2 * 3 + 0] - pos[i0 * 3 + 0];
        const double vy = pos[i2 * 3 + 1] - pos[i0 * 3 + 1];
        const double vz = pos[i2 * 3 + 2] - pos[i0 * 3 + 2];
        double nx = uy * vz - uz * vy;
        double ny = uz * vx - ux * vz;
        double nz = ux * vy - uy * vx;
        const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nlen > 1e-12) { nx /= nlen; ny /= nlen; nz /= nlen; } else { nx = 0; ny = 1; nz = 0; }
        const double cx = (pos[i0 * 3 + 0] + pos[i1 * 3 + 0] + pos[i2 * 3 + 0]) / 3.0 + nx * poke_offset_meters;
        const double cy = (pos[i0 * 3 + 1] + pos[i1 * 3 + 1] + pos[i2 * 3 + 1]) / 3.0 + ny * poke_offset_meters;
        const double cz = (pos[i0 * 3 + 2] + pos[i1 * 3 + 2] + pos[i2 * 3 + 2]) / 3.0 + nz * poke_offset_meters;
        const auto cIdx = static_cast<std::uint32_t>(pos.size() / 3);
        pos.push_back(cx); pos.push_back(cy); pos.push_back(cz);
        idx.push_back(i0); idx.push_back(i1); idx.push_back(cIdx);
        idx.push_back(i1); idx.push_back(i2); idx.push_back(cIdx);
        idx.push_back(i2); idx.push_back(i0); idx.push_back(cIdx);
    }
    return allocOutMesh(pos, idx, out_mesh);
}

// ============================================================================
// Category B: Blender Deform & Sculpt Modifiers
// ============================================================================

int sc_art_bend_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t axis, double angle_radians, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !std::isfinite(angle_radians)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    const std::size_t ax = axis % 3U;
    const std::size_t uAx = (ax + 1U) % 3U;
    const std::size_t vAx = (ax + 2U) % 3U;
    std::array<double, 3> bMin, bMax;
    computeBounds(pos.data(), vertex_count, bMin, bMax);
    const double span = std::max(1e-6, bMax[ax] - bMin[ax]);
    if (std::abs(angle_radians) > 1e-8) {
        const double r = span / angle_radians;
        const double mid = 0.5 * (bMin[ax] + bMax[ax]);
        for (std::uint64_t i = 0; i < vertex_count; ++i) {
            const double pAx = pos[i * 3 + ax] - mid;
            const double pU = pos[i * 3 + uAx];
            const double theta = pAx / r;
            const double rad = r - pU;
            pos[i * 3 + ax] = mid + rad * std::sin(theta);
            pos[i * 3 + uAx] = r - rad * std::cos(theta);
            (void)vAx;
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_twist_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t axis, double angle_radians, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !std::isfinite(angle_radians)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    const std::size_t ax = axis % 3U;
    const std::size_t uAx = (ax + 1U) % 3U;
    const std::size_t vAx = (ax + 2U) % 3U;
    std::array<double, 3> bMin, bMax;
    computeBounds(pos.data(), vertex_count, bMin, bMax);
    const double span = std::max(1e-6, bMax[ax] - bMin[ax]);
    const double mid = 0.5 * (bMin[ax] + bMax[ax]);
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double t = (pos[i * 3 + ax] - mid) / span;
        const double a = t * angle_radians;
        const double c = std::cos(a), s = std::sin(a);
        const double u = pos[i * 3 + uAx];
        const double v = pos[i * 3 + vAx];
        pos[i * 3 + uAx] = u * c - v * s;
        pos[i * 3 + vAx] = u * s + v * c;
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_taper_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t axis, double factor, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !std::isfinite(factor)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    const std::size_t ax = axis % 3U;
    const std::size_t uAx = (ax + 1U) % 3U;
    const std::size_t vAx = (ax + 2U) % 3U;
    std::array<double, 3> bMin, bMax;
    computeBounds(pos.data(), vertex_count, bMin, bMax);
    const double span = std::max(1e-6, bMax[ax] - bMin[ax]);
    const double mid = 0.5 * (bMin[ax] + bMax[ax]);
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double t = (pos[i * 3 + ax] - mid) / span;
        const double scale = std::max(0.01, 1.0 + factor * t);
        pos[i * 3 + uAx] *= scale;
        pos[i * 3 + vAx] *= scale;
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_shear_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t axis, double factor_x, double factor_y, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !std::isfinite(factor_x) || !std::isfinite(factor_y)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    const std::size_t ax = axis % 3U;
    const std::size_t uAx = (ax + 1U) % 3U;
    const std::size_t vAx = (ax + 2U) % 3U;
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double d = pos[i * 3 + ax];
        pos[i * 3 + uAx] += factor_x * d;
        pos[i * 3 + vAx] += factor_y * d;
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_wave_deform_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double amplitude_meters, double wavelength_meters, double phase_radians,
    std::uint8_t radial, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !std::isfinite(amplitude_meters) || !(wavelength_meters > 0.0) || !std::isfinite(phase_radians)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    const double k = 2.0 * kPi / wavelength_meters;
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double x = pos[i * 3 + 0];
        const double z = pos[i * 3 + 2];
        const double arg = (radial != 0) ? std::sqrt(x * x + z * z) : x;
        pos[i * 3 + 1] += amplitude_meters * std::sin(arg * k + phase_radians);
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_displace_noise_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double amplitude_meters, double frequency, std::uint32_t octaves, std::uint32_t seed,
    ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !std::isfinite(amplitude_meters) || !std::isfinite(frequency)) return 1;
    const auto nrm = computeVertexNormals(positions_xyz, vertex_count, triangle_indices, triangle_count);
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double d = amplitude_meters * fbmNoise3(
            pos[i * 3 + 0] * frequency,
            pos[i * 3 + 1] * frequency,
            pos[i * 3 + 2] * frequency,
            octaves, seed);
        pos[i * 3 + 0] += nrm[i * 3 + 0] * d;
        pos[i * 3 + 1] += nrm[i * 3 + 1] * d;
        pos[i * 3 + 2] += nrm[i * 3 + 2] * d;
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_spherify_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double radius_meters, double factor,
    double cx, double cy, double cz, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !(radius_meters > 0.0) || !std::isfinite(factor) ||
        !std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(cz)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    const double f = std::clamp(factor, 0.0, 1.0);
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double dx = pos[i * 3 + 0] - cx;
        const double dy = pos[i * 3 + 1] - cy;
        const double dz = pos[i * 3 + 2] - cz;
        const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (len > 1e-12) {
            const double s = radius_meters / len;
            pos[i * 3 + 0] = cx + dx * (1.0 - f + f * s);
            pos[i * 3 + 1] = cy + dy * (1.0 - f + f * s);
            pos[i * 3 + 2] = cz + dz * (1.0 - f + f * s);
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_lattice_deform_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double bulge_x, double bulge_y, double bulge_z, double bend_factor,
    ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !std::isfinite(bulge_x) || !std::isfinite(bulge_y) || !std::isfinite(bulge_z) ||
        !std::isfinite(bend_factor)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    std::array<double, 3> bMin, bMax;
    computeBounds(pos.data(), vertex_count, bMin, bMax);
    const double sx = std::max(1e-6, bMax[0] - bMin[0]);
    const double sy = std::max(1e-6, bMax[1] - bMin[1]);
    const double sz = std::max(1e-6, bMax[2] - bMin[2]);
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double u = (pos[i * 3 + 0] - bMin[0]) / sx * 2.0 - 1.0;
        const double v = (pos[i * 3 + 1] - bMin[1]) / sy * 2.0 - 1.0;
        const double w = (pos[i * 3 + 2] - bMin[2]) / sz * 2.0 - 1.0;
        const double env = (1.0 - v * v);
        pos[i * 3 + 0] *= (1.0 + bulge_x * env);
        pos[i * 3 + 1] *= (1.0 + bulge_y * (1.0 - u * u));
        pos[i * 3 + 2] *= (1.0 + bulge_z * env);
        pos[i * 3 + 0] += bend_factor * (1.0 - w * w) * 0.5 * sy;
    }
    return allocOutMesh(pos, idx, out_mesh);
}

// ============================================================================
// Category C: Array, Surface Scatter & Wireframe Struts
// ============================================================================

int sc_art_array_linear_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t count, double dx, double dy, double dz,
    double step_scale, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        count == 0 || !std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz) ||
        !(step_scale > 0.0)) return 1;
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve(vertex_count * 3 * count);
    idx.reserve(triangle_count * 3 * count);
    double curScale = 1.0;
    for (std::uint32_t c = 0; c < count; ++c) {
        const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
        const double ox = dx * static_cast<double>(c);
        const double oy = dy * static_cast<double>(c);
        const double oz = dz * static_cast<double>(c);
        for (std::uint64_t v = 0; v < vertex_count; ++v) {
            pos.push_back(positions_xyz[v * 3 + 0] * curScale + ox);
            pos.push_back(positions_xyz[v * 3 + 1] * curScale + oy);
            pos.push_back(positions_xyz[v * 3 + 2] * curScale + oz);
        }
        for (std::uint64_t t = 0; t < triangle_count * 3; ++t) {
            idx.push_back(base + triangle_indices[t]);
        }
        curScale *= step_scale;
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_array_radial_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t count, std::uint8_t axis,
    double cx, double cy, double cz, double total_angle_radians,
    ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        count == 0 || !std::isfinite(total_angle_radians)) return 1;
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve(vertex_count * 3 * count);
    idx.reserve(triangle_count * 3 * count);
    const std::size_t ax = axis % 3U;
    const std::size_t uAx = (ax + 1U) % 3U;
    const std::size_t vAx = (ax + 2U) % 3U;
    const double ctr[3]{cx, cy, cz};
    for (std::uint32_t k = 0; k < count; ++k) {
        const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
        const double ang = total_angle_radians * static_cast<double>(k) / static_cast<double>(count);
        const double c = std::cos(ang), s = std::sin(ang);
        for (std::uint64_t v = 0; v < vertex_count; ++v) {
            double p[3]{
                positions_xyz[v * 3 + 0] - ctr[0],
                positions_xyz[v * 3 + 1] - ctr[1],
                positions_xyz[v * 3 + 2] - ctr[2],
            };
            const double u = p[uAx], w = p[vAx];
            p[uAx] = u * c - w * s;
            p[vAx] = u * s + w * c;
            pos.push_back(p[0] + ctr[0]);
            pos.push_back(p[1] + ctr[1]);
            pos.push_back(p[2] + ctr[2]);
        }
        for (std::uint64_t t = 0; t < triangle_count * 3; ++t) {
            idx.push_back(base + triangle_indices[t]);
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_scatter_on_mesh3(
    const double* target_positions_xyz, std::uint64_t target_vertex_count,
    const std::uint32_t* target_triangle_indices, std::uint64_t target_triangle_count,
    const double* inst_positions_xyz, std::uint64_t inst_vertex_count,
    const std::uint32_t* inst_triangle_indices, std::uint64_t inst_triangle_count,
    std::uint32_t count, double scale_min, double scale_max, std::uint32_t seed,
    ScMeshBuffer* out_mesh) {
    if (!validateInput(target_positions_xyz, target_vertex_count, target_triangle_indices, target_triangle_count) ||
        !validateInput(inst_positions_xyz, inst_vertex_count, inst_triangle_indices, inst_triangle_count) ||
        target_triangle_count == 0 || inst_triangle_count == 0 || count == 0 ||
        !(scale_min > 0.0) || !(scale_max >= scale_min)) return 1;

    std::vector<double> cdf(target_triangle_count);
    double totalArea = 0.0;
    for (std::uint64_t t = 0; t < target_triangle_count; ++t) {
        const auto i0 = target_triangle_indices[t * 3 + 0];
        const auto i1 = target_triangle_indices[t * 3 + 1];
        const auto i2 = target_triangle_indices[t * 3 + 2];
        const double ux = target_positions_xyz[i1 * 3 + 0] - target_positions_xyz[i0 * 3 + 0];
        const double uy = target_positions_xyz[i1 * 3 + 1] - target_positions_xyz[i0 * 3 + 1];
        const double uz = target_positions_xyz[i1 * 3 + 2] - target_positions_xyz[i0 * 3 + 2];
        const double vx = target_positions_xyz[i2 * 3 + 0] - target_positions_xyz[i0 * 3 + 0];
        const double vy = target_positions_xyz[i2 * 3 + 1] - target_positions_xyz[i0 * 3 + 1];
        const double vz = target_positions_xyz[i2 * 3 + 2] - target_positions_xyz[i0 * 3 + 2];
        const double cx = uy * vz - uz * vy;
        const double cy = uz * vx - ux * vz;
        const double cz = ux * vy - uy * vx;
        totalArea += 0.5 * std::sqrt(cx * cx + cy * cy + cz * cz);
        cdf[t] = totalArea;
    }
    if (totalArea <= 1e-12) return 2;

    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> u01(0.0, 1.0);
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve(inst_vertex_count * 3 * count);
    idx.reserve(inst_triangle_count * 3 * count);

    for (std::uint32_t k = 0; k < count; ++k) {
        const double r = u01(rng) * totalArea;
        const auto it = std::lower_bound(cdf.begin(), cdf.end(), r);
        const std::uint64_t t = static_cast<std::uint64_t>(
            std::min<std::ptrdiff_t>(it - cdf.begin(), static_cast<std::ptrdiff_t>(target_triangle_count - 1)));
        const auto i0 = target_triangle_indices[t * 3 + 0];
        const auto i1 = target_triangle_indices[t * 3 + 1];
        const auto i2 = target_triangle_indices[t * 3 + 2];

        double r1 = std::sqrt(u01(rng));
        double r2 = u01(rng);
        const double b0 = 1.0 - r1;
        const double b1 = r1 * (1.0 - r2);
        const double b2 = r1 * r2;

        const double px = b0 * target_positions_xyz[i0 * 3 + 0] + b1 * target_positions_xyz[i1 * 3 + 0] + b2 * target_positions_xyz[i2 * 3 + 0];
        const double py = b0 * target_positions_xyz[i0 * 3 + 1] + b1 * target_positions_xyz[i1 * 3 + 1] + b2 * target_positions_xyz[i2 * 3 + 1];
        const double pz = b0 * target_positions_xyz[i0 * 3 + 2] + b1 * target_positions_xyz[i1 * 3 + 2] + b2 * target_positions_xyz[i2 * 3 + 2];

        // Normal basis for instance orientation
        const double ux = target_positions_xyz[i1 * 3 + 0] - target_positions_xyz[i0 * 3 + 0];
        const double uy = target_positions_xyz[i1 * 3 + 1] - target_positions_xyz[i0 * 3 + 1];
        const double uz = target_positions_xyz[i1 * 3 + 2] - target_positions_xyz[i0 * 3 + 2];
        const double vx = target_positions_xyz[i2 * 3 + 0] - target_positions_xyz[i0 * 3 + 0];
        const double vy = target_positions_xyz[i2 * 3 + 1] - target_positions_xyz[i0 * 3 + 1];
        const double vz = target_positions_xyz[i2 * 3 + 2] - target_positions_xyz[i0 * 3 + 2];
        double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        const double nl = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nl > 1e-12) { nx /= nl; ny /= nl; nz /= nl; } else { nx = 0; ny = 1; nz = 0; }
        double tx = std::abs(ny) < 0.9 ? 0.0 : 1.0, ty = 1.0, tz = 0.0;
        if (std::abs(ny) >= 0.9) { ty = 0.0; }
        double bx = ny * tz - nz * ty, by = nz * tx - nx * tz, bz = nx * ty - ny * tx;
        const double bl = std::sqrt(bx * bx + by * by + bz * bz);
        bx /= bl; by /= bl; bz /= bl;
        // t = n x b so that (t, n, b) is right-handed: t x n = +b, det = +1
        tx = ny * bz - nz * by; ty = nz * bx - nx * bz; tz = nx * by - ny * bx;

        const double sc = scale_min + (scale_max - scale_min) * u01(rng);
        const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
        for (std::uint64_t v = 0; v < inst_vertex_count; ++v) {
            const double lx = inst_positions_xyz[v * 3 + 0] * sc;
            const double ly = inst_positions_xyz[v * 3 + 1] * sc;
            const double lz = inst_positions_xyz[v * 3 + 2] * sc;
            pos.push_back(px + tx * lx + nx * ly + bx * lz);
            pos.push_back(py + ty * lx + ny * ly + by * lz);
            pos.push_back(pz + tz * lx + nz * ly + bz * lz);
        }
        for (std::uint64_t ti = 0; ti < inst_triangle_count * 3; ++ti) {
            idx.push_back(base + inst_triangle_indices[ti]);
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_wireframe_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double thickness_meters, std::uint32_t radial_segments,
    ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !(thickness_meters > 0.0)) return 1;
    const std::uint32_t segs = std::clamp(radial_segments, 4U, 24U);
    const double r = thickness_meters * 0.5;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> edges;
    edges.reserve(triangle_count * 3);
    for (std::uint64_t t = 0; t < triangle_count; ++t) {
        for (std::uint32_t e = 0; e < 3U; ++e) {
            std::uint32_t a = triangle_indices[t * 3U + e];
            std::uint32_t b = triangle_indices[t * 3U + (e + 1U) % 3U];
            if (a > b) std::swap(a, b);
            edges.emplace_back(a, b);
        }
    }
    std::sort(edges.begin(), edges.end());
    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());

    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    for (const auto& [a, b] : edges) {
        const double ax = positions_xyz[a * 3 + 0], ay = positions_xyz[a * 3 + 1], az = positions_xyz[a * 3 + 2];
        const double bx = positions_xyz[b * 3 + 0], by = positions_xyz[b * 3 + 1], bz = positions_xyz[b * 3 + 2];
        double dx = bx - ax, dy = by - ay, dz = bz - az;
        const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (len < 1e-9) continue;
        dx /= len; dy /= len; dz /= len;
        double ux = std::abs(dy) < 0.9 ? 0.0 : 1.0, uy = std::abs(dy) < 0.9 ? 1.0 : 0.0, uz = 0.0;
        double vx = dy * uz - dz * uy, vy = dz * ux - dx * uz, vz = dx * uy - dy * ux;
        const double vl = std::sqrt(vx * vx + vy * vy + vz * vz);
        vx /= vl; vy /= vl; vz /= vl;
        ux = vy * dz - vz * dy; uy = vz * dx - vx * dz; uz = vx * dy - vy * dx;

        const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
        for (std::uint32_t s = 0; s < segs; ++s) {
            const double ang = 2.0 * kPi * static_cast<double>(s) / static_cast<double>(segs);
            const double ca = std::cos(ang) * r, sa = std::sin(ang) * r;
            const double ox = ux * ca + vx * sa, oy = uy * ca + vy * sa, oz = uz * ca + vz * sa;
            pos.push_back(ax + ox); pos.push_back(ay + oy); pos.push_back(az + oz);
            pos.push_back(bx + ox); pos.push_back(by + oy); pos.push_back(bz + oz);
        }
        for (std::uint32_t s = 0; s < segs; ++s) {
            const std::uint32_t sn = (s + 1) % segs;
            const std::uint32_t a0 = base + s * 2, b0 = base + s * 2 + 1;
            const std::uint32_t a1 = base + sn * 2, b1 = base + sn * 2 + 1;
            // (u, v, d) is right-handed so outward normal is v x d = (b1 - a0) x (b0 - a0)
            idx.push_back(a0); idx.push_back(b1); idx.push_back(b0);
            idx.push_back(a0); idx.push_back(a1); idx.push_back(b1);
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

// ============================================================================
// Category D: Extrude Faces, Inset Faces, Shrinkwrap, Fair, Voxel Remesh, Flip
// ============================================================================

int sc_art_extrude_faces_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double distance_meters, double scale_factor, ScMeshBuffer* out_mesh,
    const std::uint8_t* face_mask) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !std::isfinite(distance_meters) || !(scale_factor > 0.0)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    std::vector<std::uint32_t> idx;
    if (scale_factor==1.0) {
        // Extrude a selected region as one patch. An edge between two
        // selected triangles is interior and must never get a side wall.
        idx.assign(triangle_indices,triangle_indices+3*triangle_count);
        if (distance_meters==0) return allocOutMesh(pos,idx,out_mesh);
        // Stitch the entire shell before selecting the patch. Stitching only
        // the selected triangles leaves their boundary detached from the body.
        {
            CgalMesh shell;
            if (!buildCgalMesh(positions_xyz,vertex_count,triangle_indices,triangle_count,shell))
                return 2;
            if (shell.number_of_vertices()!=vertex_count) {
                vertex_count=shell.number_of_vertices();
                pos.resize(3*vertex_count);
                for (auto v:shell.vertices()) {
                    const auto& p=shell.point(v);
                    pos[3ULL*v.idx()]=p.x();
                    pos[3ULL*v.idx()+1]=p.y();
                    pos[3ULL*v.idx()+2]=p.z();
                }
                // Border stitching removes vertices and edges but no faces.
                for (auto f:shell.faces()) {
                    std::size_t k=3ULL*f.idx();
                    for (auto v:CGAL::vertices_around_face(shell.halfedge(f),shell))
                        idx[k++]=v.idx();
                }
                triangle_indices=idx.data();
            }
        }
        CgalMesh patch;
        using Vertex=CgalMesh::Vertex_index;
        for (std::size_t i=0;i<vertex_count;++i)
            patch.add_vertex(Point3(pos[i*3],pos[i*3+1],pos[i*3+2]));
        for (std::size_t t=0;t<triangle_count;++t) {
            if (face_mask && !face_mask[t]) continue;
            const auto* tri=triangle_indices+3*t;
            if (patch.add_face(Vertex(tri[0]),Vertex(tri[1]),Vertex(tri[2]))==CgalMesh::null_face())
                return 2;
        }
        if (!patch.number_of_faces()) return allocOutMesh(pos,idx,out_mesh);
        std::vector<std::uint32_t> top(vertex_count);
        for (const auto v:patch.vertices()) {
            if (patch.is_isolated(v)) continue;
            const auto n=PMP::compute_vertex_normal(v,patch);
            if (n==CGAL::NULL_VECTOR) return 2;
            const auto p=patch.point(v)+distance_meters*n;
            auto& dest=top[v.idx()];
            if (patch.is_border(v)) {
                if (pos.size()/3>=std::numeric_limits<std::uint32_t>::max()) return 2;
                dest=static_cast<std::uint32_t>(pos.size()/3);
                pos.insert(pos.end(),{p.x(),p.y(),p.z()});
            } else {
                dest=v.idx();
                pos[3ULL*dest]=p.x(); pos[3ULL*dest+1]=p.y(); pos[3ULL*dest+2]=p.z();
            }
        }
        for (std::size_t t=0;t<triangle_count;++t) {
            if (face_mask && !face_mask[t]) continue;
            for (int c=0;c<3;++c) idx[3*t+c]=top[triangle_indices[3*t+c]];
        }
        for (auto h:patch.halfedges()) {
            if (!patch.is_border(h)) continue;
            const auto a=patch.target(h).idx(), b=patch.source(h).idx();
            idx.insert(idx.end(),{a,b,top[b],a,top[b],top[a]});
        }
        return allocOutMesh(pos,idx,out_mesh);
    }
    // Per-face insets have distinct, scaled top rings.
    pos.reserve((vertex_count + triangle_count * 3) * 3);
    idx.reserve(triangle_count * 21);
    for (std::uint64_t t = 0; t < triangle_count; ++t) {
        const auto i0 = triangle_indices[t * 3 + 0];
        const auto i1 = triangle_indices[t * 3 + 1];
        const auto i2 = triangle_indices[t * 3 + 2];
        if (face_mask != nullptr && face_mask[t] == 0U) {
            idx.push_back(i0); idx.push_back(i1); idx.push_back(i2);
            continue;
        }
        const double ux = pos[i1 * 3 + 0] - pos[i0 * 3 + 0];
        const double uy = pos[i1 * 3 + 1] - pos[i0 * 3 + 1];
        const double uz = pos[i1 * 3 + 2] - pos[i0 * 3 + 2];
        const double vx = pos[i2 * 3 + 0] - pos[i0 * 3 + 0];
        const double vy = pos[i2 * 3 + 1] - pos[i0 * 3 + 1];
        const double vz = pos[i2 * 3 + 2] - pos[i0 * 3 + 2];
        double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        const double nl = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nl > 1e-12) { nx /= nl; ny /= nl; nz /= nl; } else { nx = 0; ny = 1; nz = 0; }
        const double cx = (pos[i0 * 3 + 0] + pos[i1 * 3 + 0] + pos[i2 * 3 + 0]) / 3.0;
        const double cy = (pos[i0 * 3 + 1] + pos[i1 * 3 + 1] + pos[i2 * 3 + 1]) / 3.0;
        const double cz = (pos[i0 * 3 + 2] + pos[i1 * 3 + 2] + pos[i2 * 3 + 2]) / 3.0;
        const std::uint32_t b = static_cast<std::uint32_t>(pos.size() / 3);
        for (const auto vi : {i0, i1, i2}) {
            pos.push_back(cx + (pos[vi * 3 + 0] - cx) * scale_factor + nx * distance_meters);
            pos.push_back(cy + (pos[vi * 3 + 1] - cy) * scale_factor + ny * distance_meters);
            pos.push_back(cz + (pos[vi * 3 + 2] - cz) * scale_factor + nz * distance_meters);
        }
        // Top cap
        idx.push_back(b + 0); idx.push_back(b + 1); idx.push_back(b + 2);
        // 3 side quads
        const std::uint32_t orig[3]{i0, i1, i2};
        for (std::uint32_t e = 0; e < 3U; ++e) {
            const std::uint32_t en = (e + 1U) % 3U;
            idx.push_back(orig[e]); idx.push_back(orig[en]); idx.push_back(b + en);
            idx.push_back(orig[e]); idx.push_back(b + en); idx.push_back(b + e);
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_inset_faces_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double thickness_factor, double depth_meters, ScMeshBuffer* out_mesh,
    const std::uint8_t* face_mask) {
    const double scale = std::clamp(1.0 - thickness_factor, 0.05, 0.99);
    return sc_art_extrude_faces_mesh3(
        positions_xyz, vertex_count, triangle_indices, triangle_count,
        depth_meters, scale, out_mesh, face_mask);
}

int sc_art_shrinkwrap_mesh3(
    const double* src_positions_xyz, std::uint64_t src_vertex_count,
    const std::uint32_t* src_triangle_indices, std::uint64_t src_triangle_count,
    const double* tgt_positions_xyz, std::uint64_t tgt_vertex_count,
    const std::uint32_t* tgt_triangle_indices, std::uint64_t tgt_triangle_count,
    double offset_meters, double blend_factor, ScMeshBuffer* out_mesh) {
    if (!validateInput(src_positions_xyz, src_vertex_count, src_triangle_indices, src_triangle_count) ||
        !std::isfinite(offset_meters) || !std::isfinite(blend_factor)) return 1;
    CgalMesh tgtSm;
    if (!buildCgalMesh(tgt_positions_xyz, tgt_vertex_count, tgt_triangle_indices, tgt_triangle_count, tgtSm)) return 1;

    using Primitive = CGAL::AABB_face_graph_triangle_primitive<CgalMesh>;
    using Traits = CGAL::AABB_traits_3<K, Primitive>;
    using Tree = CGAL::AABB_tree<Traits>;
    Tree tree(CGAL::faces(tgtSm).first, CGAL::faces(tgtSm).second, tgtSm);
    tree.accelerate_distance_queries();

    const auto tgtFNormals = tgtSm.add_property_map<CgalMesh::Face_index, Vector3>("f:normal", Vector3(0, 1, 0)).first;
    PMP::compute_face_normals(tgtSm, tgtFNormals);

    std::vector<double> pos(src_positions_xyz, src_positions_xyz + src_vertex_count * 3);
    std::vector<std::uint32_t> idx(src_triangle_indices, src_triangle_indices + src_triangle_count * 3);
    const double b = std::clamp(blend_factor, 0.0, 1.0);
    for (std::uint64_t i = 0; i < src_vertex_count; ++i) {
        const Point3 q(pos[i * 3 + 0], pos[i * 3 + 1], pos[i * 3 + 2]);
        const auto res = tree.closest_point_and_primitive(q);
        const Point3 cp = res.first;
        const Vector3 fn = tgtFNormals[res.second];
        const Point3 wrapped = cp + fn * offset_meters;
        pos[i * 3 + 0] = pos[i * 3 + 0] * (1.0 - b) + wrapped.x() * b;
        pos[i * 3 + 1] = pos[i * 3 + 1] * (1.0 - b) + wrapped.y() * b;
        pos[i * 3 + 2] = pos[i * 3 + 2] * (1.0 - b) + wrapped.z() * b;
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_fair_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double region_radius_meters, double cx, double cy, double cz,
    ScMeshBuffer* out_mesh) {
    CgalMesh sm;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm) ||
        !std::isfinite(region_radius_meters) || !(region_radius_meters > 0.0) ||
        !std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(cz)) return 1;
    std::vector<CgalMesh::Vertex_index> region;
    const double r2 = region_radius_meters * region_radius_meters;
    for (auto v : sm.vertices()) {
        const auto& p = sm.point(v);
        const double d2 = (p.x() - cx) * (p.x() - cx) + (p.y() - cy) * (p.y() - cy) + (p.z() - cz) * (p.z() - cz);
        if (d2 <= r2) {
            region.push_back(v);
        }
    }
    // Volume-preserving localized Taubin fairing over the selected CGAL Surface_mesh region
    const double lambdas[2]{0.45, -0.47};
    for (int iter = 0; iter < 6 && !region.empty(); ++iter) {
        const double lam = lambdas[iter & 1];
        std::vector<Point3> nextPts;
        nextPts.reserve(region.size());
        for (auto v : region) {
            const auto& p = sm.point(v);
            const auto h = sm.halfedge(v);
            if (h == CgalMesh::null_halfedge()) {
                nextPts.push_back(p);
                continue;
            }
            double sx = 0.0, sy = 0.0, sz = 0.0;
            int cnt = 0;
            for (auto nv : CGAL::vertices_around_target(h, sm)) {
                const auto& np = sm.point(nv);
                sx += np.x(); sy += np.y(); sz += np.z();
                ++cnt;
            }
            if (cnt > 0) {
                const double inv = 1.0 / static_cast<double>(cnt);
                nextPts.emplace_back(
                    p.x() + lam * (sx * inv - p.x()),
                    p.y() + lam * (sy * inv - p.y()),
                    p.z() + lam * (sz * inv - p.z()));
            } else {
                nextPts.push_back(p);
            }
        }
        for (std::size_t i = 0; i < region.size(); ++i) {
            sm.point(region[i]) = nextPts[i];
        }
    }
    return exportCgalMesh(sm, out_mesh);
}

int sc_art_voxelize_remesh_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double voxel_size_meters, ScMeshBuffer* out_mesh) {
    CgalMesh sm;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm) ||
        !std::isfinite(voxel_size_meters) || !(voxel_size_meters > 0.0)) return 1;
    if (!CGAL::is_closed(sm)) return 2;
    using Primitive = CGAL::AABB_face_graph_triangle_primitive<CgalMesh>;
    using Traits = CGAL::AABB_traits_3<K, Primitive>;
    using Tree = CGAL::AABB_tree<Traits>;
    Tree tree(CGAL::faces(sm).first, CGAL::faces(sm).second, sm);
    tree.accelerate_distance_queries();
    CGAL::Side_of_triangle_mesh<CgalMesh, K> inside(tree);

    std::array<double, 3> bMin, bMax;
    computeBounds(positions_xyz, vertex_count, bMin, bMax);
    const double vs = std::max(1e-4, voxel_size_meters);
    const manifold::Box padded(
        manifold::vec3(bMin[0] - vs * 2.0, bMin[1] - vs * 2.0, bMin[2] - vs * 2.0),
        manifold::vec3(bMax[0] + vs * 2.0, bMax[1] + vs * 2.0, bMax[2] + vs * 2.0));
    const manifold::Manifold remeshed = manifold::Manifold::LevelSet(
        [&tree, &inside](manifold::vec3 p) -> double {
            const Point3 q(p.x, p.y, p.z);
            const double d = std::sqrt(tree.squared_distance(q));
            const auto side = inside(q);
            return (side == CGAL::ON_BOUNDED_SIDE || side == CGAL::ON_BOUNDARY) ? d : -d;
        },
        padded, vs, 0.0);
    return exportManifold(remeshed, out_mesh);
}

int sc_art_flip_normals_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh) {
    CgalMesh sm;
    if (!buildCgalMesh(positions_xyz, vertex_count, triangle_indices, triangle_count, sm, false)) return 1;
    PMP::reverse_face_orientations(sm);
    return exportCgalMesh(sm, out_mesh);
}

// ============================================================================
// Category E: Artistic Primitives & Procedural Generators + Multi-Mesh Join
// ============================================================================

int sc_art_icosphere_mesh3(
    double radius_meters, std::uint32_t subdivisions,
    double cx, double cy, double cz, ScMeshBuffer* out_mesh) {
    if (!std::isfinite(radius_meters) || !(radius_meters > 0.0) ||
        !std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(cz)) return 1;
    const double phi = (1.0 + std::sqrt(5.0)) * 0.5;
    std::vector<std::array<double, 3>> verts{
        {-1,  phi, 0}, { 1,  phi, 0}, {-1, -phi, 0}, { 1, -phi, 0},
        { 0, -1,  phi}, { 0,  1,  phi}, { 0, -1, -phi}, { 0,  1, -phi},
        { phi, 0, -1}, { phi, 0,  1}, {-phi, 0, -1}, {-phi, 0,  1},
    };
    for (auto& v : verts) {
        const double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        v = {v[0] / l, v[1] / l, v[2] / l};
    }
    std::vector<std::array<std::uint32_t, 3>> faces{
        {0,11,5},{0,5,1},{0,1,7},{0,7,10},{0,10,11},
        {1,5,9},{5,11,4},{11,10,2},{10,7,6},{7,1,8},
        {3,9,4},{3,4,2},{3,2,6},{3,6,8},{3,8,9},
        {4,9,5},{2,4,11},{6,2,10},{8,6,7},{9,8,1},
    };
    const std::uint32_t subs = std::min(subdivisions, 5U);
    for (std::uint32_t s = 0; s < subs; ++s) {
        std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> midCache;
        auto getMid = [&](std::uint32_t a, std::uint32_t b) {
            if (a > b) std::swap(a, b);
            auto key = std::make_pair(a, b);
            if (auto it = midCache.find(key); it != midCache.end()) return it->second;
            std::array<double, 3> m{
                0.5 * (verts[a][0] + verts[b][0]),
                0.5 * (verts[a][1] + verts[b][1]),
                0.5 * (verts[a][2] + verts[b][2]),
            };
            const double l = std::sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
            m = {m[0] / l, m[1] / l, m[2] / l};
            const auto id = static_cast<std::uint32_t>(verts.size());
            verts.push_back(m);
            midCache[key] = id;
            return id;
        };
        std::vector<std::array<std::uint32_t, 3>> nextFaces;
        nextFaces.reserve(faces.size() * 4);
        for (const auto& f : faces) {
            const auto ab = getMid(f[0], f[1]);
            const auto bc = getMid(f[1], f[2]);
            const auto ca = getMid(f[2], f[0]);
            nextFaces.push_back({f[0], ab, ca});
            nextFaces.push_back({f[1], bc, ab});
            nextFaces.push_back({f[2], ca, bc});
            nextFaces.push_back({ab, bc, ca});
        }
        faces = std::move(nextFaces);
    }
    std::vector<double> pos;
    pos.reserve(verts.size() * 3);
    for (const auto& v : verts) {
        pos.push_back(cx + v[0] * radius_meters);
        pos.push_back(cy + v[1] * radius_meters);
        pos.push_back(cz + v[2] * radius_meters);
    }
    std::vector<std::uint32_t> idx;
    idx.reserve(faces.size() * 3);
    for (const auto& f : faces) {
        idx.push_back(f[0]); idx.push_back(f[1]); idx.push_back(f[2]);
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_grid_mesh3(
    double size_x_meters, double size_y_meters,
    std::uint32_t subdivisions_x, std::uint32_t subdivisions_y,
    ScMeshBuffer* out_mesh) {
    if (!std::isfinite(size_x_meters) || !(size_x_meters > 0.0) ||
        !std::isfinite(size_y_meters) || !(size_y_meters > 0.0) ||
        subdivisions_x == 0U || subdivisions_y == 0U ||
        subdivisions_x > 256U || subdivisions_y > 256U) return 1;
    const std::uint32_t nx = subdivisions_x;
    const std::uint32_t ny = subdivisions_y;
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve((nx + 1) * (ny + 1) * 3);
    idx.reserve(nx * ny * 6);
    for (std::uint32_t j = 0; j <= ny; ++j) {
        const double z = (static_cast<double>(j) / ny - 0.5) * size_y_meters;
        for (std::uint32_t i = 0; i <= nx; ++i) {
            const double x = (static_cast<double>(i) / nx - 0.5) * size_x_meters;
            pos.push_back(x); pos.push_back(0.0); pos.push_back(z);
        }
    }
    for (std::uint32_t j = 0; j < ny; ++j) {
        for (std::uint32_t i = 0; i < nx; ++i) {
            const std::uint32_t a = j * (nx + 1) + i;
            const std::uint32_t b = a + 1;
            const std::uint32_t c = a + (nx + 1);
            const std::uint32_t d = c + 1;
            idx.push_back(a); idx.push_back(c); idx.push_back(b);
            idx.push_back(b); idx.push_back(c); idx.push_back(d);
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_gear_mesh3(
    std::uint32_t teeth_count, double outer_radius_meters,
    double inner_radius_meters, double thickness_meters, double bore_radius_meters,
    ScMeshBuffer* out_mesh) {
    if (teeth_count < 4 || !std::isfinite(outer_radius_meters) || !std::isfinite(inner_radius_meters) ||
        !std::isfinite(thickness_meters) || !std::isfinite(bore_radius_meters) ||
        !(outer_radius_meters > inner_radius_meters) ||
        !(inner_radius_meters > 0.0) || !(thickness_meters > 0.0) ||
        bore_radius_meters < 0.0 || bore_radius_meters >= inner_radius_meters) return 1;
    manifold::SimplePolygon outerPoly;
    const double step = 2.0 * kPi / static_cast<double>(teeth_count);
    for (std::uint32_t i = 0; i < teeth_count; ++i) {
        const double a0 = i * step;
        const double a1 = a0 + step * 0.22;
        const double a2 = a0 + step * 0.34;
        const double a3 = a0 + step * 0.66;
        const double a4 = a0 + step * 0.78;
        outerPoly.push_back({inner_radius_meters * std::cos(a0), inner_radius_meters * std::sin(a0)});
        outerPoly.push_back({inner_radius_meters * std::cos(a1), inner_radius_meters * std::sin(a1)});
        outerPoly.push_back({outer_radius_meters * std::cos(a2), outer_radius_meters * std::sin(a2)});
        outerPoly.push_back({outer_radius_meters * std::cos(a3), outer_radius_meters * std::sin(a3)});
        outerPoly.push_back({inner_radius_meters * std::cos(a4), inner_radius_meters * std::sin(a4)});
    }
    manifold::Polygons polys{outerPoly};
    if (bore_radius_meters > 1e-6) {
        manifold::SimplePolygon hole;
        const int segs = 32;
        for (int i = segs - 1; i >= 0; --i) {
            const double a = 2.0 * kPi * static_cast<double>(i) / segs;
            hole.push_back({bore_radius_meters * std::cos(a), bore_radius_meters * std::sin(a)});
        }
        polys.push_back(hole);
    }
    const manifold::Manifold gear = manifold::Manifold::Extrude(polys, thickness_meters, 1, 0.0, {1.0, 1.0})
                                        .Translate({0.0, 0.0, -thickness_meters * 0.5});
    return exportManifold(gear, out_mesh);
}

int sc_art_superellipsoid_mesh3(
    double rx_meters, double ry_meters, double rz_meters,
    double e1, double e2, std::uint32_t segments,
    ScMeshBuffer* out_mesh) {
    if (!(rx_meters > 0.0) || !(ry_meters > 0.0) || !(rz_meters > 0.0) ||
        !(e1 > 0.0) || !(e2 > 0.0)) return 1;
    const std::uint32_t segU = std::clamp(segments, 8U, 128U);
    const std::uint32_t segV = std::clamp(segments / 2U, 6U, 64U);
    auto spow = [](double v, double p) {
        return (v >= 0.0 ? 1.0 : -1.0) * std::pow(std::abs(v), p);
    };
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve((segV + 1) * (segU + 1) * 3);
    idx.reserve(segV * segU * 6);
    for (std::uint32_t j = 0; j <= segV; ++j) {
        const double phi = -0.5 * kPi + kPi * static_cast<double>(j) / segV;
        const double cp = spow(std::cos(phi), e1);
        const double sp = spow(std::sin(phi), e1);
        for (std::uint32_t i = 0; i <= segU; ++i) {
            const double theta = -kPi + 2.0 * kPi * static_cast<double>(i) / segU;
            const double ct = spow(std::cos(theta), e2);
            const double st = spow(std::sin(theta), e2);
            pos.push_back(rx_meters * cp * ct);
            pos.push_back(ry_meters * sp);
            pos.push_back(rz_meters * cp * st);
        }
    }
    for (std::uint32_t j = 0; j < segV; ++j) {
        for (std::uint32_t i = 0; i < segU; ++i) {
            const std::uint32_t a = j * (segU + 1) + i;
            const std::uint32_t b = a + 1;
            const std::uint32_t c = a + (segU + 1);
            const std::uint32_t d = c + 1;
            // Outward CCW winding: (c - a) x (b - a) = (+Y) x (+Z) = +X outward
            idx.push_back(a); idx.push_back(c); idx.push_back(b);
            idx.push_back(b); idx.push_back(c); idx.push_back(d);
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_mobius_strip_mesh3(
    double radius_meters, double width_meters, double thickness_meters,
    std::uint32_t twists, std::uint32_t segments_u, std::uint32_t segments_v,
    ScMeshBuffer* out_mesh) {
    if (!(radius_meters > 0.0) || !(width_meters > 0.0) || !(thickness_meters >= 0.0)) return 1;
    const std::uint32_t su = std::clamp(segments_u, 16U, 256U);
    const std::uint32_t sv = std::clamp(segments_v, 2U, 32U);
    const double hw = width_meters * 0.5;
    const double ht = thickness_meters * 0.5;
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    const std::uint32_t tw = std::max(1U, twists);
    if (ht <= 1e-6) {
        pos.reserve((su + 1) * (sv + 1) * 3);
        idx.reserve(su * sv * 6);
        for (std::uint32_t i = 0; i <= su; ++i) {
            const double u = 2.0 * kPi * static_cast<double>(i) / su;
            const double alpha = 0.5 * static_cast<double>(tw) * u;
            const double ca = std::cos(alpha), sa = std::sin(alpha);
            const double cu = std::cos(u), suu = std::sin(u);
            for (std::uint32_t j = 0; j <= sv; ++j) {
                const double v = (static_cast<double>(j) / sv - 0.5) * 2.0 * hw;
                const double r = radius_meters + v * ca;
                pos.push_back(r * cu);
                pos.push_back(v * sa);
                pos.push_back(r * suu);
            }
        }
        for (std::uint32_t i = 0; i < su; ++i) {
            for (std::uint32_t j = 0; j < sv; ++j) {
                const std::uint32_t a = i * (sv + 1) + j;
                const std::uint32_t b = a + 1;
                const std::uint32_t c = a + (sv + 1);
                const std::uint32_t d = c + 1;
                idx.push_back(a); idx.push_back(c); idx.push_back(b);
                idx.push_back(b); idx.push_back(c); idx.push_back(d);
            }
        }
        return allocOutMesh(pos, idx, out_mesh);
    }
    // Thick solid Mobius strip: 4-corner cross-section swept along u
    const std::array<std::pair<double, double>, 4> prof{{{-hw, -ht}, {hw, -ht}, {hw, ht}, {-hw, ht}}};
    pos.reserve(su * 4 * 3);
    idx.reserve(su * 4 * 6);
    for (std::uint32_t i = 0; i < su; ++i) {
        const double u = 2.0 * kPi * static_cast<double>(i) / su;
        const double alpha = 0.5 * static_cast<double>(tw) * u;
        const double ca = std::cos(alpha), sa = std::sin(alpha);
        const double cu = std::cos(u), suu = std::sin(u);
        for (const auto& [v, n] : prof) {
            const double r = radius_meters + v * ca - n * sa;
            const double y = v * sa + n * ca;
            pos.push_back(r * cu);
            pos.push_back(y);
            pos.push_back(r * suu);
        }
    }
    for (std::uint32_t i = 0; i < su; ++i) {
        const std::uint32_t in = (i + 1) % su;
        const std::uint32_t shift = (in == 0 && (tw % 2 == 1)) ? 2U : 0U;
        for (std::uint32_t k = 0; k < 4; ++k) {
            const std::uint32_t kn = (k + 1) % 4;
            const std::uint32_t a0 = i * 4 + k, a1 = i * 4 + kn;
            const std::uint32_t b0 = in * 4 + ((k + shift) % 4), b1 = in * 4 + ((kn + shift) % 4);
            // Outward CCW winding: (a1 - a0) x (b0 - a0) points outward from the 4-corner section
            idx.push_back(a0); idx.push_back(b1); idx.push_back(b0);
            idx.push_back(a0); idx.push_back(a1); idx.push_back(b1);
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_merge_meshes3(
    const double* a_positions_xyz, std::uint64_t a_vertex_count,
    const std::uint32_t* a_triangle_indices, std::uint64_t a_triangle_count,
    const double* b_positions_xyz, std::uint64_t b_vertex_count,
    const std::uint32_t* b_triangle_indices, std::uint64_t b_triangle_count,
    std::uint8_t manifold_union, ScMeshBuffer* out_mesh) {
    if (!validateInput(a_positions_xyz, a_vertex_count, a_triangle_indices, a_triangle_count) ||
        !validateInput(b_positions_xyz, b_vertex_count, b_triangle_indices, b_triangle_count)) return 1;
    if (manifold_union != 0) {
        const manifold::Manifold ma(toManifoldGL(a_positions_xyz, a_vertex_count, a_triangle_indices, a_triangle_count));
        const manifold::Manifold mb(toManifoldGL(b_positions_xyz, b_vertex_count, b_triangle_indices, b_triangle_count));
        if (ma.Status() == manifold::Manifold::Error::NoError &&
            mb.Status() == manifold::Manifold::Error::NoError &&
            !ma.IsEmpty() && !mb.IsEmpty()) {
            return exportManifold(ma + mb, out_mesh);
        }
    }
    std::vector<double> pos(a_positions_xyz, a_positions_xyz + a_vertex_count * 3);
    pos.insert(pos.end(), b_positions_xyz, b_positions_xyz + b_vertex_count * 3);
    std::vector<std::uint32_t> idx(a_triangle_indices, a_triangle_indices + a_triangle_count * 3);
    const std::uint32_t offset = static_cast<std::uint32_t>(a_vertex_count);
    for (std::uint64_t t = 0; t < b_triangle_count * 3; ++t) {
        idx.push_back(offset + b_triangle_indices[t]);
    }
    return allocOutMesh(pos, idx, out_mesh);
}

// =========================================================================
// Category F: Blender Sculpt / Brush & Local Deformation
// =========================================================================

int sc_art_inflate_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double distance_meters, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !std::isfinite(distance_meters)) return 1;
    const auto nrm = computeVertexNormals(positions_xyz, vertex_count, triangle_indices, triangle_count);
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    for (std::uint64_t i = 0; i < vertex_count * 3; ++i) {
        pos[i] += nrm[i] * distance_meters;
    }
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_sculpt_grab_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double cx, double cy, double cz, double radius_meters,
    double dx, double dy, double dz, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !(radius_meters > 0.0) || !std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    const double invR = 1.0 / radius_meters;
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double px = pos[i * 3 + 0] - cx;
        const double py = pos[i * 3 + 1] - cy;
        const double pz = pos[i * 3 + 2] - cz;
        const double d = std::sqrt(px * px + py * py + pz * pz) * invR;
        if (d < 1.0) {
            const double t = 1.0 - d;
            const double w = t * t * (3.0 - 2.0 * t);
            pos[i * 3 + 0] += dx * w;
            pos[i * 3 + 1] += dy * w;
            pos[i * 3 + 2] += dz * w;
        }
    }
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_sculpt_pinch_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double cx, double cy, double cz, double radius_meters,
    double strength, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !(radius_meters > 0.0) || !std::isfinite(strength)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    const double invR = 1.0 / radius_meters;
    const double s = std::clamp(strength, -0.95, 0.95);
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double px = pos[i * 3 + 0] - cx;
        const double py = pos[i * 3 + 1] - cy;
        const double pz = pos[i * 3 + 2] - cz;
        const double d = std::sqrt(px * px + py * py + pz * pz) * invR;
        if (d < 1.0) {
            const double t = 1.0 - d;
            const double w = t * t * (3.0 - 2.0 * t) * s;
            pos[i * 3 + 0] -= px * w;
            pos[i * 3 + 1] -= py * w;
            pos[i * 3 + 2] -= pz * w;
        }
    }
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_flatten_region_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double cx, double cy, double cz,
    double nx, double ny, double nz,
    double radius_meters, double strength, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !(radius_meters > 0.0) || !std::isfinite(strength)) return 1;
    const double nl = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (nl <= 1e-12) return 1;
    const double ux = nx / nl, uy = ny / nl, uz = nz / nl;
    const double invR = 1.0 / radius_meters;
    const double s = std::clamp(strength, 0.0, 1.0);
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double px = pos[i * 3 + 0] - cx;
        const double py = pos[i * 3 + 1] - cy;
        const double pz = pos[i * 3 + 2] - cz;
        const double d = std::sqrt(px * px + py * py + pz * pz) * invR;
        if (d < 1.0) {
            const double t = 1.0 - d;
            const double w = t * t * (3.0 - 2.0 * t) * s;
            const double signedDist = px * ux + py * uy + pz * uz;
            pos[i * 3 + 0] -= ux * signedDist * w;
            pos[i * 3 + 1] -= uy * signedDist * w;
            pos[i * 3 + 2] -= uz * signedDist * w;
        }
    }
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    return allocOutMesh(pos, idx, out_mesh);
}

// =========================================================================
// Category G: Blender Topology, Solidify, Weld, Symmetrize, EdgeSplit & Spike
// =========================================================================

int sc_art_solidify_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double thickness_meters, double offset_factor, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !(std::abs(thickness_meters) > 1e-9) || !std::isfinite(offset_factor)) return 1;
    CgalMesh shell;
    if (!buildCgalMesh(positions_xyz,vertex_count,triangle_indices,triangle_count,shell)) return 2;
    PMP::remove_isolated_vertices(shell);
    shell.collect_garbage();
    if (shell.number_of_vertices()>std::numeric_limits<std::uint32_t>::max()/2) return 2;
    const auto count=static_cast<std::uint32_t>(shell.number_of_vertices());
    // Keep the outward layer first even when the caller reverses the offset.
    const double center=thickness_meters*0.5*offset_factor;
    const double half=std::abs(thickness_meters)*0.5;
    std::vector<double> pos(6ULL*count);
    for (auto v:shell.vertices()) {
        const auto normal=PMP::compute_vertex_normal(v,shell);
        if (normal==CGAL::NULL_VECTOR) return 2;
        const auto outer=shell.point(v)+(center+half)*normal;
        const auto inner=shell.point(v)+(center-half)*normal;
        for (int k=0;k<3;++k) {
            pos[3ULL*v.idx()+k]=outer[k];
            pos[3ULL*(count+v.idx())+k]=inner[k];
        }
    }
    std::vector<std::uint32_t> idx;
    idx.reserve(triangle_count*6);
    for (auto f:shell.faces()) {
        const auto h=shell.halfedge(f);
        const auto a=shell.source(h).idx(), b=shell.target(h).idx(), c=shell.target(shell.next(h)).idx();
        idx.insert(idx.end(),{a,b,c,count+a,count+c,count+b});
    }
    // Only true borders need side walls. A split shading seam is not a hole.
    for (auto h:shell.halfedges()) {
        if (!shell.is_border(h)) continue;
        const auto a=shell.source(h).idx(), b=shell.target(h).idx();
        idx.insert(idx.end(),{a,b,count+b,a,count+b,count+a});
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_weld_vertices_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double merge_distance_meters, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !(merge_distance_meters > 0.0)) return 1;
    using Entry=std::pair<Point3,std::uint32_t>;
    using Traits=CGAL::Search_traits_adapter<Entry,CGAL::First_of_pair_property_map<Entry>,
                                             CGAL::Search_traits_3<K>>;
    if (vertex_count>std::numeric_limits<std::uint32_t>::max()) return 1;
    std::vector<Entry> input;
    input.reserve(vertex_count);
    for (std::size_t i=0;i<vertex_count;++i)
        input.emplace_back(Point3(positions_xyz[3*i],positions_xyz[3*i+1],positions_xyz[3*i+2]),i);

    // Query an actual metric ball. Only a surviving representative can
    // absorb neighbors, so a chain of near points cannot collapse a long edge.
    constexpr auto unused=std::numeric_limits<std::uint32_t>::max();
    std::vector<std::uint32_t> remap(vertex_count,unused);
    std::vector<Point3> points;
    {
        CGAL::Kd_tree<Traits> tree(input.begin(),input.end());
        std::vector<Entry> neighbors;
        for (const auto& [point,i]:input) {
            if (remap[i]!=unused) continue;
            const auto dest=static_cast<std::uint32_t>(points.size());
            points.push_back(point);
            remap[i]=dest;
            neighbors.clear();
            tree.search(std::back_inserter(neighbors),CGAL::Fuzzy_sphere<Traits>(point,merge_distance_meters));
            for (const auto& hit:neighbors)
                if (remap[hit.second]==unused) remap[hit.second]=dest;
        }
    }
    std::vector<std::array<std::uint32_t,3>> faces;
    faces.reserve(triangle_count);
    for (std::size_t t=0;t<triangle_count;++t) {
        const auto a=remap[triangle_indices[3*t]], b=remap[triangle_indices[3*t+1]],
                   c=remap[triangle_indices[3*t+2]];
        if (a!=b && b!=c && a!=c && !CGAL::collinear(points[a],points[b],points[c]))
            faces.push_back({a,b,c});
    }
    if (faces.empty()) return allocOutMesh({},{},out_mesh);
    PMP::merge_duplicate_polygons_in_polygon_soup(points,faces);
    PMP::remove_isolated_points_in_polygon_soup(points,faces);
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve(points.size()*3);
    idx.reserve(faces.size()*3);
    for (const auto& p:points) pos.insert(pos.end(),{p.x(),p.y(),p.z()});
    for (const auto& f:faces) idx.insert(idx.end(),f.begin(),f.end());
    return allocOutMesh(pos,idx,out_mesh);
}

int sc_art_symmetrize_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t axis, std::uint8_t positive_to_negative, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) || axis > 2) return 1;
    const double signKeep = positive_to_negative ? 1.0 : -1.0;
    bool positive=false, negative=false;
    for (std::size_t i=0;i<triangle_count*3;++i) {
        const double h=signKeep*positions_xyz[3ULL*triangle_indices[i]+axis];
        positive |= h>0;
        negative |= h<0;
    }
    if (!positive && negative) return allocOutMesh({}, {}, out_mesh);

    // Clip triangles exactly, without a cap. The negative half-space of the
    // CGAL clipping plane is the side we want to keep.
    struct Clip {
        ScMeshBuffer mesh{};
        ~Clip() { sc_cgal_epeck_release_mesh(&mesh); }
    } clipped;
    if (negative) {
        double normal[3]{};
        normal[axis]=-signKeep;
        const int rc=sc_cgal_clip_plane_mesh3(positions_xyz,vertex_count,triangle_indices,triangle_count,
            0,0,0,normal[0],normal[1],normal[2],0,&clipped.mesh);
        if (rc) return rc;
        positions_xyz=clipped.mesh.positions_xyz;
        triangle_indices=clipped.mesh.triangle_indices;
        vertex_count=clipped.mesh.vertex_count;
        triangle_count=clipped.mesh.triangle_count;
    }
    constexpr auto missing=std::numeric_limits<std::uint32_t>::max();
    if (vertex_count>missing/2) return 2;
    std::vector<std::uint32_t> original(vertex_count,missing), reflected(vertex_count,missing);
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    const auto onPlane=[&](std::uint32_t i){return positions_xyz[3ULL*i+axis]==0;};
    for (std::size_t t=0;t<triangle_count;++t) {
        const auto* tri=triangle_indices+3*t;
        const bool coplanar=onPlane(tri[0]) && onPlane(tri[1]) && onPlane(tri[2]);
        if (positive && coplanar) continue; // remove internal caps
        for (int k=0;k<3;++k) {
            const auto i=tri[k];
            if (original[i]!=missing) continue;
            const auto* p=positions_xyz+3ULL*i;
            original[i]=static_cast<std::uint32_t>(pos.size()/3);
            pos.insert(pos.end(),p,p+3);
            reflected[i]=original[i];
            if (!onPlane(i)) {
                reflected[i]=static_cast<std::uint32_t>(pos.size()/3);
                pos.insert(pos.end(),p,p+3);
                pos[pos.size()-3+axis]*=-1;
            }
        }
        idx.insert(idx.end(),{original[tri[0]],original[tri[1]],original[tri[2]]});
        if (!coplanar) idx.insert(idx.end(),{reflected[tri[0]],reflected[tri[2]],reflected[tri[1]]});
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_split_edges_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count)) return 1;
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve(triangle_count * 9);
    idx.reserve(triangle_count * 3);
    for (std::uint64_t t = 0; t < triangle_count; ++t) {
        for (std::uint64_t k = 0; k < 3U; ++k) {
            const std::uint32_t vi = triangle_indices[t * 3 + k];
            pos.push_back(positions_xyz[vi * 3 + 0]);
            pos.push_back(positions_xyz[vi * 3 + 1]);
            pos.push_back(positions_xyz[vi * 3 + 2]);
            idx.push_back(static_cast<std::uint32_t>(t * 3 + k));
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_triangulate_spike_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double spike_height_meters, std::uint32_t seed, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !std::isfinite(spike_height_meters)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    std::vector<std::uint32_t> idx;
    idx.reserve(triangle_count * 9);
    for (std::uint64_t t = 0; t < triangle_count; ++t) {
        const std::uint32_t i0 = triangle_indices[t * 3 + 0];
        const std::uint32_t i1 = triangle_indices[t * 3 + 1];
        const std::uint32_t i2 = triangle_indices[t * 3 + 2];
        const double ax = pos[i0 * 3 + 0], ay = pos[i0 * 3 + 1], az = pos[i0 * 3 + 2];
        const double bx = pos[i1 * 3 + 0], by = pos[i1 * 3 + 1], bz = pos[i1 * 3 + 2];
        const double cx = pos[i2 * 3 + 0], cy = pos[i2 * 3 + 1], cz = pos[i2 * 3 + 2];
        const double ux = bx - ax, uy = by - ay, uz = bz - az;
        const double vx = cx - ax, vy = cy - ay, vz = cz - az;
        double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        const double nl = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nl > 1e-12) { nx /= nl; ny /= nl; nz /= nl; } else { nx = 0; ny = 1; nz = 0; }
        const double jitter = 0.55 + 0.45 * (hash3(static_cast<std::int64_t>(t), 13, 29, seed) * 0.5 + 0.5);
        const double h = spike_height_meters * jitter;
        const std::uint32_t apex = static_cast<std::uint32_t>(pos.size() / 3);
        pos.push_back((ax + bx + cx) / 3.0 + nx * h);
        pos.push_back((ay + by + cy) / 3.0 + ny * h);
        pos.push_back((az + bz + cz) / 3.0 + nz * h);
        idx.push_back(i0); idx.push_back(i1); idx.push_back(apex);
        idx.push_back(i1); idx.push_back(i2); idx.push_back(apex);
        idx.push_back(i2); idx.push_back(i0); idx.push_back(apex);
    }
    return allocOutMesh(pos, idx, out_mesh);
}

// =========================================================================
// Category H: Blender Modifiers (Spiral Array, Radial Vortex, 3D Sinusoidal)
// =========================================================================

int sc_art_array_curve_spiral_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t count, double radius_meters, double height_meters,
    double turns, double scale_decay, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        count == 0 || !std::isfinite(radius_meters) || !std::isfinite(height_meters) ||
        !std::isfinite(turns) || !(scale_decay > 0.0)) return 1;
    const std::uint32_t n = count;
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve(n * vertex_count * 3);
    idx.reserve(n * triangle_count * 3);
    double sc = 1.0;
    for (std::uint32_t k = 0; k < n; ++k) {
        const double u = (n > 1) ? static_cast<double>(k) / static_cast<double>(n - 1) : 0.0;
        const double theta = u * turns * 2.0 * kPi;
        const double c = std::cos(theta), s = std::sin(theta);
        const double ox = radius_meters * c;
        const double oz = u * height_meters;
        const double oy = radius_meters * s;
        const std::uint32_t base = static_cast<std::uint32_t>(pos.size() / 3);
        for (std::uint64_t i = 0; i < vertex_count; ++i) {
            const double lx = positions_xyz[i * 3 + 0] * sc;
            const double ly = positions_xyz[i * 3 + 1] * sc;
            const double lz = positions_xyz[i * 3 + 2] * sc;
            pos.push_back(ox + lx * c - ly * s);
            pos.push_back(oy + lx * s + ly * c);
            pos.push_back(oz + lz);
        }
        for (std::uint64_t t = 0; t < triangle_count * 3; ++t) {
            idx.push_back(base + triangle_indices[t]);
        }
        sc *= scale_decay;
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_warp_twist_radial_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t axis, double cx, double cy, double cz,
    double radius_meters, double angle_radians, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        axis > 2 || !(radius_meters > 0.0) || !std::isfinite(angle_radians) ||
        !std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(cz)) return 1;
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    const std::uint8_t u = static_cast<std::uint8_t>((axis + 1U) % 3U);
    const std::uint8_t v = static_cast<std::uint8_t>((axis + 2U) % 3U);
    const double center[3]{cx, cy, cz};
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double du = pos[i * 3 + u] - center[u];
        const double dv = pos[i * 3 + v] - center[v];
        const double r = std::sqrt(du * du + dv * dv);
        if (r < radius_meters) {
            const double t = 1.0 - r / radius_meters;
            const double ang = angle_radians * t * t;
            const double c = std::cos(ang), s = std::sin(ang);
            pos[i * 3 + u] = center[u] + du * c - dv * s;
            pos[i * 3 + v] = center[v] + du * s + dv * c;
        }
    }
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_displace_sinusoidal_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double freq_x, double freq_y, double freq_z,
    double amplitude_meters, double phase_radians, ScMeshBuffer* out_mesh) {
    if (!validateInput(positions_xyz, vertex_count, triangle_indices, triangle_count) ||
        !std::isfinite(freq_x) || !std::isfinite(freq_y) || !std::isfinite(freq_z) ||
        !std::isfinite(amplitude_meters) || !std::isfinite(phase_radians)) return 1;
    const auto nrm = computeVertexNormals(positions_xyz, vertex_count, triangle_indices, triangle_count);
    std::vector<double> pos(positions_xyz, positions_xyz + vertex_count * 3);
    for (std::uint64_t i = 0; i < vertex_count; ++i) {
        const double x = pos[i * 3 + 0], y = pos[i * 3 + 1], z = pos[i * 3 + 2];
        const double disp = amplitude_meters *
            (std::sin(x * freq_x + phase_radians) * std::cos(y * freq_y + phase_radians) +
             std::sin(z * freq_z + phase_radians)) * 0.5;
        pos[i * 3 + 0] += nrm[i * 3 + 0] * disp;
        pos[i * 3 + 1] += nrm[i * 3 + 1] * disp;
        pos[i * 3 + 2] += nrm[i * 3 + 2] * disp;
    }
    std::vector<std::uint32_t> idx(triangle_indices, triangle_indices + triangle_count * 3);
    return allocOutMesh(pos, idx, out_mesh);
}

// =========================================================================
// Category I: Blender Extra Mesh Primitives (Capsule, TorusKnot, HelixTube, StarPrism)
// =========================================================================

int sc_art_capsule_mesh3(
    double radius_meters, double height_meters, std::uint32_t circular_segments,
    std::uint8_t axis, ScMeshBuffer* out_mesh) {
    if (!(radius_meters > 0.0) || !(height_meters >= 0.0) || axis > 2) return 1;
    const int segs = static_cast<int>(std::clamp(circular_segments, 8U, 128U));
    const manifold::Manifold cyl = (height_meters > 1e-9)
        ? manifold::Manifold::Cylinder(height_meters, radius_meters, radius_meters, segs, true)
        : manifold::Manifold::Sphere(radius_meters, segs);
    manifold::Manifold cap = manifold::Manifold::Sphere(radius_meters, segs);
    manifold::Manifold res = (height_meters > 1e-9)
        ? (cyl + cap.Translate({0.0, 0.0, height_meters * 0.5}) + cap.Translate({0.0, 0.0, -height_meters * 0.5}))
        : cap;
    if (axis == 0U) res = res.Rotate(0.0, 90.0, 0.0);
    else if (axis == 1U) res = res.Rotate(-90.0, 0.0, 0.0);
    return exportManifold(res, out_mesh);
}

int sc_art_torus_knot_mesh3(
    std::uint32_t p, std::uint32_t q,
    double major_radius_meters, double minor_radius_meters, double tube_radius_meters,
    std::uint32_t segments_u, std::uint32_t segments_v, ScMeshBuffer* out_mesh) {
    if (p == 0 || q == 0 || !(major_radius_meters > 0.0) || !(minor_radius_meters > 0.0) || !(tube_radius_meters > 0.0)) return 1;
    const std::uint32_t su = std::clamp(segments_u, 24U, 512U);
    const std::uint32_t sv = std::clamp(segments_v, 6U, 64U);
    auto knotPt = [&](double t) {
        const double r = major_radius_meters + minor_radius_meters * std::cos(q * t);
        return std::array<double, 3>{r * std::cos(p * t), minor_radius_meters * std::sin(q * t), r * std::sin(p * t)};
    };
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve(su * sv * 3);
    idx.reserve(su * sv * 6);
    for (std::uint32_t i = 0; i < su; ++i) {
        const double t0 = 2.0 * kPi * static_cast<double>(i) / su;
        const double t1 = 2.0 * kPi * static_cast<double>(i + 1) / su;
        const auto c0 = knotPt(t0), c1 = knotPt(t1);
        double tx = c1[0] - c0[0], ty = c1[1] - c0[1], tz = c1[2] - c0[2];
        const double tl = std::sqrt(tx * tx + ty * ty + tz * tz);
        tx /= tl; ty /= tl; tz /= tl;
        const double rx = std::abs(ty) < 0.9 ? 0.0 : 1.0, ry = std::abs(ty) < 0.9 ? 1.0 : 0.0, rz = 0.0;
        double bx = ty * rz - tz * ry, by = tz * rx - tx * rz, bz = tx * ry - ty * rx;
        const double bl = std::sqrt(bx * bx + by * by + bz * bz);
        bx /= bl; by /= bl; bz /= bl;
        const double nx = ty * bz - tz * by, ny = tz * bx - tx * bz, nz = tx * by - ty * bx;
        for (std::uint32_t j = 0; j < sv; ++j) {
            const double phi = 2.0 * kPi * static_cast<double>(j) / sv;
            const double cp = std::cos(phi) * tube_radius_meters, sp = std::sin(phi) * tube_radius_meters;
            pos.push_back(c0[0] + bx * cp + nx * sp);
            pos.push_back(c0[1] + by * cp + ny * sp);
            pos.push_back(c0[2] + bz * cp + nz * sp);
        }
    }
    for (std::uint32_t i = 0; i < su; ++i) {
        const std::uint32_t in = (i + 1) % su;
        for (std::uint32_t j = 0; j < sv; ++j) {
            const std::uint32_t jn = (j + 1) % sv;
            const std::uint32_t a = i * sv + j, b = i * sv + jn, c = in * sv + j, d = in * sv + jn;
            // (b, n, t) is right-handed => (b_vert - a) x (c_vert - a) = n x t = +b outward
            idx.push_back(a); idx.push_back(b); idx.push_back(c);
            idx.push_back(b); idx.push_back(d); idx.push_back(c);
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_helix_tube_mesh3(
    double radius_meters, double pitch_meters, double turns, double tube_radius_meters,
    std::uint32_t segments_per_turn, std::uint32_t radial_segments,
    std::uint8_t axis, ScMeshBuffer* out_mesh) {
    if (!(radius_meters > 0.0) || !(pitch_meters > 0.0) || !(turns > 0.0) ||
        !(tube_radius_meters > 0.0) || axis > 2) return 1;
    const std::uint32_t spt = std::clamp(segments_per_turn, 8U, 128U);
    const std::uint32_t totalRings = std::max(4U, static_cast<std::uint32_t>(std::ceil(turns * spt))) + 1U;
    const std::uint32_t rs = std::clamp(radial_segments, 6U, 48U);
    const double totalH = turns * pitch_meters;
    std::vector<double> pos;
    std::vector<std::uint32_t> idx;
    pos.reserve(totalRings * rs * 3 + 6);
    idx.reserve(totalRings * rs * 6);
    for (std::uint32_t i = 0; i < totalRings; ++i) {
        const double u = static_cast<double>(i) / static_cast<double>(totalRings - 1U);
        const double theta = u * turns * 2.0 * kPi;
        const double z = (u - 0.5) * totalH;
        const double cx = radius_meters * std::cos(theta), cy = radius_meters * std::sin(theta);
        double tx = -radius_meters * std::sin(theta) * (turns * 2.0 * kPi);
        double ty = radius_meters * std::cos(theta) * (turns * 2.0 * kPi);
        double tz = totalH;
        const double tl = std::sqrt(tx * tx + ty * ty + tz * tz);
        tx /= tl; ty /= tl; tz /= tl;
        const double rx = std::cos(theta), ry = std::sin(theta), rz = 0.0;
        const double bx = ty * rz - tz * ry, by = tz * rx - tx * rz, bz = tx * ry - ty * rx;
        const double nx = ty * bz - tz * by, ny = tz * bx - tx * bz, nz = tx * by - ty * bx;
        for (std::uint32_t j = 0; j < rs; ++j) {
            const double phi = 2.0 * kPi * static_cast<double>(j) / rs;
            const double cp = std::cos(phi) * tube_radius_meters, sp = std::sin(phi) * tube_radius_meters;
            double p[3]{cx + bx * cp + nx * sp, cy + by * cp + ny * sp, z + bz * cp + nz * sp};
            if (axis == 0U) pos.insert(pos.end(), {p[2], p[1], -p[0]});
            else if (axis == 1U) pos.insert(pos.end(), {p[0], p[2], -p[1]});
            else pos.insert(pos.end(), {p[0], p[1], p[2]});
        }
    }
    for (std::uint32_t i = 0; i + 1 < totalRings; ++i) {
        for (std::uint32_t j = 0; j < rs; ++j) {
            const std::uint32_t jn = (j + 1) % rs;
            const std::uint32_t a = i * rs + j, b = i * rs + jn, c = (i + 1) * rs + j, d = (i + 1) * rs + jn;
            // (b, n, t) is right-handed => (b_vert - a) x (c_vert - a) = n x t = +b outward
            idx.push_back(a); idx.push_back(b); idx.push_back(c);
            idx.push_back(b); idx.push_back(d); idx.push_back(c);
        }
    }
    return allocOutMesh(pos, idx, out_mesh);
}

int sc_art_star_prism_mesh3(
    std::uint32_t points_count, double outer_radius_meters, double inner_radius_meters,
    double height_meters, std::uint8_t axis, ScMeshBuffer* out_mesh) {
    if (points_count < 3 || !(outer_radius_meters > inner_radius_meters) ||
        !(inner_radius_meters > 0.0) || !(height_meters > 0.0) || axis > 2) return 1;
    manifold::SimplePolygon poly;
    const std::uint32_t verts = points_count * 2U;
    poly.reserve(verts);
    for (std::uint32_t i = 0; i < verts; ++i) {
        const double a = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(verts);
        const double r = (i % 2U == 0U) ? outer_radius_meters : inner_radius_meters;
        poly.push_back({r * std::cos(a), r * std::sin(a)});
    }
    manifold::Manifold m = manifold::Manifold::Extrude(manifold::Polygons{poly}, height_meters, 1, 0.0, {1.0, 1.0})
                               .Translate({0.0, 0.0, -height_meters * 0.5});
    if (axis == 0U) m = m.Rotate(0.0, 90.0, 0.0);
    else if (axis == 1U) m = m.Rotate(-90.0, 0.0, 0.0);
    return exportManifold(m, out_mesh);
}

} // extern "C"
