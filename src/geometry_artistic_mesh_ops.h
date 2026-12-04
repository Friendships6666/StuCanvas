#pragma once

#include "geometry_backends.h"

#include <cstdint>

extern "C" {

// Category A: CGAL Subdivision & Artistic Topology
int sc_art_subdivide_catmull_clark_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t iterations, ScMeshBuffer* out_mesh);

int sc_art_subdivide_doo_sabin_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t iterations, ScMeshBuffer* out_mesh);

int sc_art_subdivide_sqrt3_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t iterations, ScMeshBuffer* out_mesh);

int sc_art_dual_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh);

int sc_art_poke_faces_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double poke_offset_meters, ScMeshBuffer* out_mesh);

// Category B: Blender SimpleDeform, Wave, Noise Displace, Spherify & Lattice
// axis: 0=X, 1=Y, 2=Z
int sc_art_bend_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t axis, double angle_radians, ScMeshBuffer* out_mesh);

int sc_art_twist_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t axis, double angle_radians, ScMeshBuffer* out_mesh);

int sc_art_taper_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t axis, double factor, ScMeshBuffer* out_mesh);

int sc_art_shear_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t axis, double factor_x, double factor_y, ScMeshBuffer* out_mesh);

int sc_art_wave_deform_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double amplitude_meters, double wavelength_meters, double phase_radians,
    std::uint8_t radial, ScMeshBuffer* out_mesh);

int sc_art_displace_noise_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double amplitude_meters, double frequency, std::uint32_t octaves, std::uint32_t seed,
    ScMeshBuffer* out_mesh);

int sc_art_spherify_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double radius_meters, double factor,
    double cx, double cy, double cz, ScMeshBuffer* out_mesh);

int sc_art_lattice_deform_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double bulge_x, double bulge_y, double bulge_z, double bend_factor,
    ScMeshBuffer* out_mesh);

// Category C: Array, Surface Scatter & Wireframe Struts
int sc_art_array_linear_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t count, double dx, double dy, double dz,
    double step_scale, ScMeshBuffer* out_mesh);

int sc_art_array_radial_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t count, std::uint8_t axis,
    double cx, double cy, double cz, double total_angle_radians,
    ScMeshBuffer* out_mesh);

int sc_art_scatter_on_mesh3(
    const double* target_positions_xyz, std::uint64_t target_vertex_count,
    const std::uint32_t* target_triangle_indices, std::uint64_t target_triangle_count,
    const double* inst_positions_xyz, std::uint64_t inst_vertex_count,
    const std::uint32_t* inst_triangle_indices, std::uint64_t inst_triangle_count,
    std::uint32_t count, double scale_min, double scale_max, std::uint32_t seed,
    ScMeshBuffer* out_mesh);

int sc_art_wireframe_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double thickness_meters, std::uint32_t radial_segments,
    ScMeshBuffer* out_mesh);

// Category D: Bevel, Extrude Faces, Inset Faces, Shrinkwrap (CGAL AABB), Fairing, Voxel Remesh, Flip Normals
int sc_art_bevel_edges_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double width_meters, double angle_threshold_radians, ScMeshBuffer* out_mesh,
    const std::uint8_t* face_mask = nullptr);

int sc_art_extrude_faces_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double distance_meters, double scale_factor, ScMeshBuffer* out_mesh,
    const std::uint8_t* face_mask = nullptr);

int sc_art_inset_faces_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double thickness_factor, double depth_meters, ScMeshBuffer* out_mesh,
    const std::uint8_t* face_mask = nullptr);

int sc_art_shrinkwrap_mesh3(
    const double* src_positions_xyz, std::uint64_t src_vertex_count,
    const std::uint32_t* src_triangle_indices, std::uint64_t src_triangle_count,
    const double* tgt_positions_xyz, std::uint64_t tgt_vertex_count,
    const std::uint32_t* tgt_triangle_indices, std::uint64_t tgt_triangle_count,
    double offset_meters, double blend_factor, ScMeshBuffer* out_mesh);

int sc_art_fair_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double region_radius_meters, double cx, double cy, double cz,
    ScMeshBuffer* out_mesh);

int sc_art_voxelize_remesh_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double voxel_size_meters, ScMeshBuffer* out_mesh);

int sc_art_flip_normals_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh);

// Category E: Artistic Primitives & Procedural Generators + Multi-Mesh Join
int sc_art_icosphere_mesh3(
    double radius_meters, std::uint32_t subdivisions,
    double cx, double cy, double cz, ScMeshBuffer* out_mesh);

int sc_art_grid_mesh3(
    double size_x_meters, double size_y_meters,
    std::uint32_t subdivisions_x, std::uint32_t subdivisions_y,
    ScMeshBuffer* out_mesh);

int sc_art_gear_mesh3(
    std::uint32_t teeth_count, double outer_radius_meters,
    double inner_radius_meters, double thickness_meters, double bore_radius_meters,
    ScMeshBuffer* out_mesh);

int sc_art_superellipsoid_mesh3(
    double rx_meters, double ry_meters, double rz_meters,
    double e1, double e2, std::uint32_t segments,
    ScMeshBuffer* out_mesh);

int sc_art_mobius_strip_mesh3(
    double radius_meters, double width_meters, double thickness_meters,
    std::uint32_t twists, std::uint32_t segments_u, std::uint32_t segments_v,
    ScMeshBuffer* out_mesh);

int sc_art_merge_meshes3(
    const double* a_positions_xyz, std::uint64_t a_vertex_count,
    const std::uint32_t* a_triangle_indices, std::uint64_t a_triangle_count,
    const double* b_positions_xyz, std::uint64_t b_vertex_count,
    const std::uint32_t* b_triangle_indices, std::uint64_t b_triangle_count,
    std::uint8_t manifold_union, ScMeshBuffer* out_mesh);

// Category F: Blender Sculpt / Brush & Local Deformation
int sc_art_inflate_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double distance_meters, ScMeshBuffer* out_mesh);

int sc_art_sculpt_grab_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double cx, double cy, double cz, double radius_meters,
    double dx, double dy, double dz, ScMeshBuffer* out_mesh);

int sc_art_sculpt_pinch_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double cx, double cy, double cz, double radius_meters,
    double strength, ScMeshBuffer* out_mesh);

int sc_art_flatten_region_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double cx, double cy, double cz,
    double nx, double ny, double nz,
    double radius_meters, double strength, ScMeshBuffer* out_mesh);

// Category G: Blender Topology, Solidify, Weld, Symmetrize, EdgeSplit & Spike
int sc_art_solidify_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double thickness_meters, double offset_factor, ScMeshBuffer* out_mesh);

int sc_art_weld_vertices_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double merge_distance_meters, ScMeshBuffer* out_mesh);

int sc_art_symmetrize_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t axis, std::uint8_t positive_to_negative, ScMeshBuffer* out_mesh);

int sc_art_split_edges_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh);

int sc_art_triangulate_spike_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double spike_height_meters, std::uint32_t seed, ScMeshBuffer* out_mesh);

// Category H: Blender Modifiers (Spiral Array, Radial Vortex, 3D Sinusoidal Displace)
int sc_art_array_curve_spiral_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t count, double radius_meters, double height_meters,
    double turns, double scale_decay, ScMeshBuffer* out_mesh);

int sc_art_warp_twist_radial_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint8_t axis, double cx, double cy, double cz,
    double radius_meters, double angle_radians, ScMeshBuffer* out_mesh);

int sc_art_displace_sinusoidal_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double freq_x, double freq_y, double freq_z,
    double amplitude_meters, ScMeshBuffer* out_mesh);

// Category I: Blender Extra Mesh Primitives (Capsule, TorusKnot, HelixTube, StarPrism)
int sc_art_capsule_mesh3(
    double radius_meters, double height_meters, std::uint32_t circular_segments,
    std::uint8_t axis, ScMeshBuffer* out_mesh);

int sc_art_torus_knot_mesh3(
    std::uint32_t p, std::uint32_t q,
    double major_radius_meters, double minor_radius_meters, double tube_radius_meters,
    std::uint32_t segments_u, std::uint32_t segments_v, ScMeshBuffer* out_mesh);

int sc_art_helix_tube_mesh3(
    double radius_meters, double pitch_meters, double turns, double tube_radius_meters,
    std::uint32_t segments_per_turn, std::uint32_t radial_segments,
    std::uint8_t axis, ScMeshBuffer* out_mesh);

int sc_art_star_prism_mesh3(
    std::uint32_t points_count, double outer_radius_meters, double inner_radius_meters,
    double height_meters, std::uint8_t axis, ScMeshBuffer* out_mesh);

} // extern "C"
