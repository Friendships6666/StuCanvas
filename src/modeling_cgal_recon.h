#pragma once

#include "modeling_kernels.h"

#include <cstdint>

extern "C" {

// Exact 3D Convex Hull via CGAL::convex_hull_3 (triangulated, outward-oriented).
int sc_cgal_convex_hull_points3(
    const double* points_xyz, std::uint64_t point_count,
    ScMeshBuffer* out_mesh);

// 3D Alpha Shape surface reconstruction via CGAL::Alpha_shape_3.
// If alpha < 0, automatically selects CGAL's optimal alpha for 1 solid component.
int sc_cgal_alpha_shape_points3(
    const double* points_xyz, std::uint64_t point_count,
    double alpha, std::uint8_t solid_only,
    ScMeshBuffer* out_mesh);

// Screened Poisson Surface Reconstruction via CGAL::poisson_surface_reconstruction_delaunay.
// If normals_xyz is nullptr, automatically estimates & orients normals via CGAL PCA + MST.
int sc_cgal_poisson_points3(
    const double* points_xyz, const double* normals_xyz, std::uint64_t point_count,
    double sm_angle_deg, double sm_radius_factor, double sm_distance_factor,
    std::uint32_t normal_neighbors,
    ScMeshBuffer* out_mesh);

// Scale-Space Surface Reconstruction via CGAL::Scale_space_surface_reconstruction_3.
int sc_cgal_scale_space_points3(
    const double* points_xyz, std::uint64_t point_count,
    std::uint32_t smoothing_iterations, std::uint32_t neighbors,
    std::uint8_t use_advancing_front,
    ScMeshBuffer* out_mesh);

// 2.5D Delaunay triangulation (XY projection, Z height) via CGAL::Delaunay_triangulation_2.
int sc_cgal_delaunay_xy_points3(
    const double* points_xyz, std::uint64_t point_count,
    ScMeshBuffer* out_mesh);

} // extern "C"
