#pragma once

#include "modeling_kernels.h"

#include <cstdint>

extern "C" {

struct ScUvMeshBuffer {
    double* positions_xyz = nullptr;
    std::uint64_t vertex_count = 0;
    std::uint32_t* triangle_indices = nullptr;
    std::uint64_t triangle_count = 0;
    double* uvs_uv = nullptr; // vertex_count * 2
    std::uint32_t chart_count = 0;
};

struct ScCgalPolylineBuffer {
    double* points_xyz = nullptr;        // total_point_count * 3
    std::uint64_t total_point_count = 0;
    std::uint32_t* polyline_sizes = nullptr;
    std::uint64_t polyline_count = 0;
};

struct ScCurvatureBuffer {
    double* mean_curvature = nullptr;     // vertex_count
    double* gaussian_curvature = nullptr; // vertex_count
    double* k_min = nullptr;              // vertex_count
    double* k_max = nullptr;              // vertex_count
    double* dir_min_xyz = nullptr;        // vertex_count * 3
    double* dir_max_xyz = nullptr;        // vertex_count * 3
    std::uint64_t vertex_count = 0;
};

void sc_cgal_uv_ops_release_mesh(ScMeshBuffer* buf);
void sc_cgal_uv_ops_release_uv_mesh(ScUvMeshBuffer* buf);
void sc_cgal_uv_ops_release_polylines(ScCgalPolylineBuffer* buf);
void sc_cgal_uv_ops_release_curvatures(ScCurvatureBuffer* buf);

// 1. Smart Automatic UV Parameterization (CGAL Surface_mesh_parameterization + auto charting + atlas packing)
// method: 0=Arap, 1=Lscm, 2=Conformal, 3=Authalic, 4=Barycentric, 5=MeanValue
int sc_cgal_parameterize_uv_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t method, double chart_angle_deg, double island_margin,
    ScUvMeshBuffer* out_mesh);

// 2. Exact Geodesic Shortest Path on Surface (CGAL Surface_mesh_shortest_path)
int sc_cgal_geodesic_path_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double sx, double sy, double sz,
    double tx, double ty, double tz,
    ScCgalPolylineBuffer* out_path);

// 3. Interpolated Corrected Discrete Curvatures (CGAL PMP::interpolated_corrected_curvatures)
// ball_radius <= 0 uses 1-ring expansion (-1)
int sc_cgal_curvatures_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double ball_radius,
    ScCurvatureBuffer* out_curv);

// 4. Exact Plane Slicing / Contours (CGAL Polygon_mesh_slicer)
// Plane equation: a*x + b*y + c*z + d = 0
int sc_cgal_slice_planes_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const double* planes_abcd, std::uint64_t plane_count,
    ScCgalPolylineBuffer* out_polylines);

// 5. Surface Thickening / Extrusion (CGAL PMP::extrude_mesh)
// mode: 0 = normal offset thicken (offset_or_dx), 1 = directional extrude (offset_or_dx, dy, dz)
int sc_cgal_extrude_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t mode, double offset_or_dx, double dy, double dz,
    ScMeshBuffer* out_mesh);

// 6. Remesh Planar Patches (CGAL PMP::remesh_planar_patches)
int sc_cgal_remesh_planar_patches_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double max_angle_deg, double max_offset,
    ScMeshBuffer* out_mesh);

// 7. Repair Self-Intersections & Autorefine (CGAL PMP)
// mode: 0 = remove_self_intersections, 1 = autorefine
int sc_cgal_repair_or_autorefine_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t mode,
    ScMeshBuffer* out_mesh);

// 8. Variational Shape Approximation (CGAL Surface_mesh_approximation::approximate_triangle_mesh)
int sc_cgal_approximate_vsa_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t max_proxies, double min_error_drop,
    ScMeshBuffer* out_mesh);

} // extern "C"
