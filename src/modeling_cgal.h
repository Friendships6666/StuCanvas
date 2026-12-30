#pragma once

#include "modeling_kernels.h"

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

// 3D Alpha Wrapping of a triangle soup / mesh into a strictly watertight 2-manifold.
int sc_cgal_alpha_wrap_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double relative_alpha, double relative_offset,
    ScMeshBuffer* out_mesh);

// 3D Alpha Wrapping directly from an unorganized 3D point cloud.
int sc_cgal_alpha_wrap_points3(
    const double* points_xyz, std::uint64_t point_count,
    double relative_alpha, double relative_offset,
    ScMeshBuffer* out_mesh);

// Advancing Front Surface Reconstruction from an unorganized 3D point cloud.
int sc_cgal_advancing_front_points3(
    const double* points_xyz, std::uint64_t point_count,
    double radius_ratio_bound, double beta,
    ScMeshBuffer* out_mesh);

// Exact plane clipping with optional watertight cap closure.
int sc_cgal_clip_plane_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double ox, double oy, double oz,
    double nx, double ny, double nz,
    std::uint8_t close_clip,
    ScMeshBuffer* out_mesh);

// Corefine mesh-by-mesh clipping with optional watertight cap closure.
int sc_cgal_clip_mesh_by_mesh3(
    const double* a_positions_xyz, std::uint64_t a_vertex_count,
    const std::uint32_t* a_triangle_indices, std::uint64_t a_triangle_count,
    const double* b_positions_xyz, std::uint64_t b_vertex_count,
    const std::uint32_t* b_triangle_indices, std::uint64_t b_triangle_count,
    std::uint8_t close_clip,
    ScMeshBuffer* out_mesh);

// Automatically orient closed triangle mesh (or closed polygon soup) so all closed volumes face outward.
int sc_cgal_orient_outward_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh);

// Tangential vertex relaxation to improve triangle quality while preserving shape.
int sc_cgal_tangential_relax_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t iterations,
    ScMeshBuffer* out_mesh);

// Optimal (minimum-volume) oriented bounding box returned as a 12-triangle mesh.
int sc_cgal_optimal_bounding_box_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh);

// Exact point-in-mesh and signed distance query via AABB tree + Side_of_triangle_mesh.
int sc_cgal_signed_distance_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double px, double py, double pz,
    std::uint8_t* out_inside, double* out_signed_distance);

// Symmetric approximate Hausdorff distance between two triangle meshes.
int sc_cgal_hausdorff_distance_mesh3(
    const double* a_positions_xyz, std::uint64_t a_vertex_count,
    const std::uint32_t* a_triangle_indices, std::uint64_t a_triangle_count,
    const double* b_positions_xyz, std::uint64_t b_vertex_count,
    const std::uint32_t* b_triangle_indices, std::uint64_t b_triangle_count,
    double* out_distance);

// Heat-method intrinsic geodesic distance from nearest vertex to (sx, sy, sz).
// out_distances must have length >= vertex_count.
int sc_cgal_geodesic_distances_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double sx, double sy, double sz,
    float* out_distances);

// Shape Diameter Function (SDF) + graph-cut semantic segmentation.
// Writes per-vertex segment IDs (as float) into out_vertex_segments (length >= vertex_count).
int sc_cgal_sdf_segmentation_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t clusters, double smoothing_lambda,
    float* out_vertex_segments, std::uint32_t* out_num_segments);

struct ScMeshListBuffer {
    ScMeshBuffer* meshes;
    std::uint64_t count;
};

// Split a mesh into its connected components.
int sc_cgal_split_components_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshListBuffer* out_list);

void sc_cgal_release_mesh_list(ScMeshListBuffer* list);

struct ScPolylineListBuffer {
    double* points_xyz;              // Flattened [x,y,z,...] across all polylines
    std::uint64_t* polyline_offsets; // Length = polyline_count + 1 (in vertex counts)
    std::uint64_t polyline_count;
};

// Extract 1D mean-curvature-flow curve skeleton polylines from a closed triangle mesh.
int sc_cgal_extract_skeleton_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScPolylineListBuffer* out_polylines);

void sc_cgal_release_polyline_list(ScPolylineListBuffer* list);

// Releases buffers returned by this adapter. The layout is identical to the
// existing ScMeshBuffer ABI and may also be released by sc_mesh_buffer_release.
void sc_cgal_epeck_release_mesh(ScMeshBuffer* mesh);

}
