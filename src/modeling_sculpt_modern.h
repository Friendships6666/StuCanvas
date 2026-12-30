#pragma once

#include "modeling_kernels.h"

#include <cstdint>

extern "C" {

struct ScSculptBrushParams {
    std::uint8_t kind{0};             // 0=Draw..11=Twist
    std::uint8_t falloff{0};          // 0=Smooth..5=Constant
    std::uint8_t geodesic_falloff{0}; // 1 = CGAL Heat Method geodesic distance
    std::uint8_t dyntopo_remesh{0};   // 1 = CGAL local isotropic remesh around stroke
    std::uint8_t symmetry_flags{0};   // bit0=X, bit1=Y, bit2=Z, bit3=RadialY
    std::uint32_t radial_count{1U};
    double radius{0.25};
    double strength{0.1};
    double dyntopo_edge_length{0.0};
    double plane_offset{0.0};
    double pinch_factor{0.5};
    std::uint32_t smooth_iterations{2U};
    double direction_xyz[3]{0.0, 0.0, 0.0};
};

// Blender-like brush dab / polyline stroke with CGAL normals, Heat-Method geodesic falloff,
// optional CGAL local Dyntopo isotropic remeshing, Mirror/Radial symmetry, and lambda mask weights.
int sc_sculpt_brush_stroke_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const double* path_points_xyz, std::uint64_t path_point_count,
    const double* vertex_mask, // nullable; length = vertex_count, values in [0, 1]
    const ScSculptBrushParams* params,
    ScMeshBuffer* out_mesh);

// Apply any sculpt brush directly over a lambda-weighted vertex region (weights in [0, 1]).
int sc_sculpt_region_brush_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const double* vertex_weights, // required; length = vertex_count, values in [0, 1]
    const ScSculptBrushParams* params,
    ScMeshBuffer* out_mesh);

// CGAL Surface_mesh_deformation (SPOKES_AND_RIMS / SRE_ARAP / ORIGINAL_ARAP).
// roi_mask: length = vertex_count (1 = deformable ROI, 0 = fixed outside ROI)
// handle_targets_xyz: for each vertex i where handle_mask[i] != 0, target position is handle_targets_xyz[3*i..3*i+2]
// energy_kind: 0=SpokesAndRims, 1=SreArap, 2=OriginalArap
int sc_sculpt_arap_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const std::uint8_t* roi_mask,
    const std::uint8_t* handle_mask,
    const double* handle_targets_xyz,
    std::uint8_t energy_kind,
    std::uint32_t max_iterations,
    double tolerance,
    double sre_alpha,
    ScMeshBuffer* out_mesh);

// CGAL local isotropic remeshing restricted to faces where face_mask[f] != 0.
int sc_sculpt_remesh_region_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const std::uint8_t* face_mask,
    double target_edge_length,
    std::uint32_t iterations,
    std::uint8_t protect_boundary,
    ScMeshBuffer* out_mesh);

// CGAL biharmonic fairing (PMP::fair) restricted to vertices where vertex_mask[v] != 0.
int sc_sculpt_fair_region_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const std::uint8_t* vertex_mask,
    std::uint32_t continuity,
    ScMeshBuffer* out_mesh);

// CGAL local tangential relaxation / angle-and-area smoothing on vertices where vertex_mask[v] != 0.
int sc_sculpt_relax_region_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    const std::uint8_t* vertex_mask,
    std::uint32_t iterations,
    std::uint8_t preserve_shape,
    ScMeshBuffer* out_mesh);

// Manifold SmoothOut + RefineToLength (guaranteed watertight 2-manifold tangent smoothing).
int sc_sculpt_manifold_smooth_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double min_sharp_angle_deg,
    double min_smoothness,
    double target_edge_length,
    ScMeshBuffer* out_mesh);

// Manifold Boolean sculpt trim / clay-add / intersect + optional CGAL seam smoothing.
// op: 0=Union, 1=Difference, 2=Intersection
int sc_sculpt_trim_manifold_mesh3(
    const double* a_positions_xyz, std::uint64_t a_vertex_count,
    const std::uint32_t* a_triangle_indices, std::uint64_t a_triangle_count,
    const double* b_positions_xyz, std::uint64_t b_vertex_count,
    const std::uint32_t* b_triangle_indices, std::uint64_t b_triangle_count,
    std::uint8_t op,
    double bevel_smooth_radius,
    ScMeshBuffer* out_mesh);

// CGAL AABB-tree shrinkwrap projection weighted by lambda vertex_weights in [0, 1].
int sc_sculpt_shrinkwrap_region_mesh3(
    const double* src_positions_xyz, std::uint64_t src_vertex_count,
    const std::uint32_t* src_triangle_indices, std::uint64_t src_triangle_count,
    const double* tgt_positions_xyz, std::uint64_t tgt_vertex_count,
    const std::uint32_t* tgt_triangle_indices, std::uint64_t tgt_triangle_count,
    const double* vertex_weights, // nullable; length = src_vertex_count
    double offset_meters,
    double blend_factor,
    ScMeshBuffer* out_mesh);

} // extern "C"
