#pragma once

#include "modeling_kernels.h"

#include <cstdint>

extern "C" {

// operation: 0 union, 1 difference (A-B), 2 intersection.
int sc_manifold_fast_boolean_mesh3(
    const double* a_positions_xyz, std::uint64_t a_vertex_count,
    const std::uint32_t* a_triangle_indices, std::uint64_t a_triangle_count,
    const double* b_positions_xyz, std::uint64_t b_vertex_count,
    const std::uint32_t* b_triangle_indices, std::uint64_t b_triangle_count,
    std::uint8_t operation, ScMeshBuffer* out_mesh);

// 3D primitives, all outputs use flat double XYZ + uint32 triangle indices.
int sc_manifold_primitive_cube(double size_x, double size_y, double size_z,
                               std::uint8_t centered, ScMeshBuffer* out_mesh);
int sc_manifold_primitive_sphere(double radius, std::int32_t circular_segments,
                                 ScMeshBuffer* out_mesh);
int sc_manifold_primitive_cylinder(double height, double radius_low, double radius_high,
                                   std::int32_t circular_segments, std::uint8_t centered,
                                   ScMeshBuffer* out_mesh);
int sc_manifold_primitive_torus(double major_radius, double minor_radius,
                                std::int32_t circular_segments, ScMeshBuffer* out_mesh);
int sc_manifold_primitive_screw(double length, double major_radius, double minor_radius,
                                double pitch, std::int32_t circular_segments,
                                std::uint8_t centered, ScMeshBuffer* out_mesh);

// 2D CrossSection constructors followed by 3D extrusion.
int sc_manifold_extrude_circle(double radius, double height,
                               std::int32_t circular_segments, ScMeshBuffer* out_mesh);
int sc_manifold_extrude_square(double size_x, double size_y, double height,
                               std::uint8_t centered, ScMeshBuffer* out_mesh);

// Revolve a circle CrossSection around the Y axis. This is a toroidal/revolved
// solid operation, intentionally named separately from linear extrusion.
int sc_manifold_revolve_circle(double center_x, double center_y, double radius,
                               std::int32_t circular_segments,
                               double revolve_degrees, ScMeshBuffer* out_mesh);
int sc_manifold_revolve_polygon(const double* xy, std::uint64_t count,
                               std::int32_t segments, double degrees, ScMeshBuffer* out);
int sc_manifold_revolve_rectangle(double min_x, double min_y, double max_x, double max_y,
                                  std::int32_t circular_segments,
                                  double revolve_degrees, ScMeshBuffer* out_mesh);

// Mesh3 transforms and features via Manifold.
int sc_manifold_transform_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double tx, double ty, double tz,
    double rx_deg, double ry_deg, double rz_deg,
    double sx, double sy, double sz,
    ScMeshBuffer* out_mesh);

int sc_manifold_mirror_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double nx, double ny, double nz, ScMeshBuffer* out_mesh);

int sc_manifold_trim_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double nx, double ny, double nz, double origin_offset, ScMeshBuffer* out_mesh);

int sc_manifold_hull_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh);

int sc_manifold_refine_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double max_edge_length, ScMeshBuffer* out_mesh);

int sc_manifold_smooth_refine_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double min_sharp_angle_deg, double min_smoothness, std::int32_t subdivisions,
    ScMeshBuffer* out_mesh);

int sc_manifold_extrude_polygon2(
    const double* xy_points, std::uint64_t point_count,
    double height, std::uint8_t centered, ScMeshBuffer* out_mesh);

int sc_manifold_triangulate_polygons2(
    const double* xy_points, const std::uint32_t* ring_counts, std::uint32_t ring_count,
    ScMeshBuffer* out_mesh);

int sc_manifold_extrude_polygons2(
    const double* xy_points, const std::uint32_t* ring_counts, std::uint32_t ring_count,
    double height, std::uint32_t divisions, std::uint8_t centered, ScMeshBuffer* out_mesh);

int sc_manifold_triangulate_svgx_paths2(
    const double* xy_points,
    const std::uint32_t* ring_counts,
    const std::uint32_t* path_ring_counts,
    const std::uint8_t* path_fill_rules,
    std::uint32_t path_count,
    ScMeshBuffer* out_mesh);

int sc_manifold_extrude_svgx_paths2(
    const double* xy_points,
    const std::uint32_t* ring_counts,
    const std::uint32_t* path_ring_counts,
    const std::uint8_t* path_fill_rules,
    std::uint32_t path_count,
    double height, std::uint32_t divisions, std::uint8_t centered, ScMeshBuffer* out_mesh);

// 2D closed contour morphing via uniform arc-length resampling + optimal cyclic
// vertex alignment (minimum squared chord distance), extruded via Manifold.
int sc_manifold_morph_polygon2_extrude(
    const double* a_xy_points, std::uint64_t a_point_count,
    const double* b_xy_points, std::uint64_t b_point_count,
    double t, double height, std::uint32_t resample_count,
    std::uint8_t centered, ScMeshBuffer* out_mesh);

int sc_manifold_implicit_contour_2d(
    double (*eval_fn)(double x, double y, void* user), void* user,
    double x_min, double x_max, double y_min, double y_max,
    double edge_length, double iso_level, ScPointListBuffer* out_segments_xyxy);

int sc_manifold_implicit_surface_mesh3(
    double (*eval_fn)(double x, double y, double z, void* user), void* user,
    double x_min, double x_max, double y_min, double y_max, double z_min, double z_max,
    double edge_length, double iso_level, double tolerance, ScMeshBuffer* out_mesh);

void sc_manifold_ops_release_mesh(ScMeshBuffer* mesh);
void sc_manifold_ops_release_points(ScPointListBuffer* buf);

}
