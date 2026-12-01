#pragma once

#include "geometry_backends.h"

#include <cstdint>

extern "C" {

// Exact-predicate/exact-construction CGAL mesh Boolean.
// operation: 0 union, 1 difference (A-B), 2 intersection.
int sc_cgal_epeck_boolean_mesh3(
    const double* a_positions_xyz, std::uint64_t a_vertex_count,
    const std::uint32_t* a_triangle_indices, std::uint64_t a_triangle_count,
    const double* b_positions_xyz, std::uint64_t b_vertex_count,
    const std::uint32_t* b_triangle_indices, std::uint64_t b_triangle_count,
    std::uint8_t operation, ScMeshBuffer* out_mesh);

// EPECK validation. Return 0 for a valid polygon mesh, 3 for an invalid
// polygon mesh; the output flags remain useful for both cases.
int sc_cgal_epeck_validate_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t* is_closed, std::uint8_t* is_self_intersecting);

// CGAL Polygon Mesh Processing operations (EPICK).
int sc_cgal_remesh_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double target_edge_length, std::uint32_t iterations,
    ScMeshBuffer* out_mesh);

int sc_cgal_smooth_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double time_step, std::uint32_t iterations,
    ScMeshBuffer* out_mesh);

int sc_cgal_repair_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh);

int sc_cgal_simplify_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double target_edge_ratio, ScMeshBuffer* out_mesh);

int sc_cgal_fill_holes_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh);

int sc_cgal_keep_largest_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh);

int sc_cgal_measure_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double* out_volume, double* out_surface_area);

int sc_cgal_subdivide_loop_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t iterations, ScMeshBuffer* out_mesh);

// Topology-independent 3D mesh morphing:
// Uses exact vertex lerp when connectivity matches, otherwise blends exact CGAL
// AABB signed distance fields and extracts a watertight Manifold LevelSet.
int sc_cgal_morph_mesh3(
    const double* a_positions_xyz, std::uint64_t a_vertex_count,
    const std::uint32_t* a_triangle_indices, std::uint64_t a_triangle_count,
    const double* b_positions_xyz, std::uint64_t b_vertex_count,
    const std::uint32_t* b_triangle_indices, std::uint64_t b_triangle_count,
    double t, double voxel_edge_length, ScMeshBuffer* out_mesh);

int sc_cgal_offset_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double offset, double voxel_edge_length, ScMeshBuffer* out_mesh);

int sc_cgal_shell_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double thickness, double voxel_edge_length, ScMeshBuffer* out_mesh);

int sc_cgal_closest_point_normal_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double px, double py, double pz,
    double* out_px, double* out_py, double* out_pz,
    double* out_nx, double* out_ny, double* out_nz);

// kind: 0=Tetrahedron, 1=Hexahedron, 2=Octahedron, 3=Dodecahedron, 4=Icosahedron
int sc_cgal_platonic_mesh3(
    std::uint8_t kind, double radius,
    double cx, double cy, double cz,
    ScMeshBuffer* out_mesh);

// Export Mesh3d via CGAL IO. format: 1=OFF, 2=STL, 3=OBJ, 4=PLY.
int sc_cgal_export_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const char* file_path, std::uint8_t format);

// Releases buffers returned by this adapter. The layout is identical to the
// existing ScMeshBuffer ABI and may also be released by sc_mesh_buffer_release.
void sc_cgal_epeck_release_mesh(ScMeshBuffer* mesh);

}
