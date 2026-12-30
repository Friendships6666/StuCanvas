#pragma once

#include "modeling_kernels.h"

#include <cstddef>
#include <cstdint>

extern "C" {

struct ScOcctMeshBuffer {
    double* positions_xyz;
    std::uint32_t* triangle_indices;
    std::uint64_t vertex_count;
    std::uint64_t triangle_count;
};

int sc_occt_shape_box(double min_x, double min_y, double min_z,
                      double max_x, double max_y, double max_z,
                      std::uint32_t* out_shape);
int sc_occt_shape_sphere(double x, double y, double z, double radius,
                         std::uint32_t* out_shape);
int sc_occt_shape_cylinder(double x, double y, double z, double radius,
                           double height, std::uint32_t* out_shape);
int sc_occt_shape_cone(double x, double y, double z, double radius_a,
                       double radius_b, double height, std::uint32_t* out_shape);
int sc_occt_shape_torus(double x, double y, double z, double major_radius,
                        double minor_radius, std::uint32_t* out_shape);
int sc_occt_shape_wedge(double dx, double dy, double dz, double ltx,
                        std::uint32_t* out_shape);
int sc_occt_shape_screw(double length, double major_radius, double minor_radius,
                        double pitch, std::uint8_t centered, std::uint32_t* out_shape);

int sc_occt_extrude_circle(double x, double y, double radius, double height,
                           std::uint32_t* out_shape);
int sc_occt_extrude_rectangle(double min_x, double min_y, double max_x,
                              double max_y, double height, std::uint32_t* out_shape);
int sc_occt_extrude_polygon2(const double* xy_points, std::uint64_t point_count,
                             double height, std::uint8_t centered, std::uint32_t* out_shape);
int sc_occt_loft_circles(double x0, double y0, double z0, double r0,
                         double x1, double y1, double z1, double r1,
                         std::uint32_t* out_shape);
int sc_occt_loft_rectangles(double min_x0, double min_y0, double max_x0, double max_y0, double z0,
                            double min_x1, double min_y1, double max_x1, double max_y1, double z1,
                            std::uint32_t* out_shape);
int sc_occt_revolve_circle(double x, double y, double radius, double angle_radians,
                           std::uint32_t* out_shape);
int sc_occt_revolve_polygon(const double* xy, std::uint64_t count,
                               double radians, std::uint32_t* out);
int sc_occt_revolve_rectangle(double min_x, double min_y, double max_x,
                              double max_y, double angle_radians,
                              std::uint32_t* out_shape);
int sc_occt_sweep_circle(double x0, double y0, double z0, double x1, double y1,
                         double z1, double radius, std::uint32_t* out_shape);

int sc_occt_boolean(std::uint32_t shape_a, std::uint32_t shape_b,
                    std::uint8_t operation, double fuzzy_tolerance,
                    std::uint32_t* out_shape);
using ScOcctEdgePredicate = bool (*)(std::uint32_t index,
                                     double x0, double y0, double z0,
                                     double xm, double ym, double zm,
                                     double x1, double y1, double z1,
                                     double length, void* user_data);
using ScOcctFacePredicate = bool (*)(std::uint32_t index,
                                     double cx, double cy, double cz,
                                     double nx, double ny, double nz,
                                     double area, void* user_data);

int sc_occt_fillet_all(std::uint32_t shape, double radius,
                       std::uint32_t* out_shape);
int sc_occt_fillet_selected(std::uint32_t shape, double radius,
                            ScOcctEdgePredicate pred, void* user_data,
                            std::uint32_t* out_shape);
int sc_occt_chamfer_all(std::uint32_t shape, double distance,
                        std::uint32_t* out_shape);
int sc_occt_chamfer_selected(std::uint32_t shape, double distance,
                             ScOcctEdgePredicate pred, void* user_data,
                             std::uint32_t* out_shape);
int sc_occt_draft_face(std::uint32_t shape, std::uint32_t face_index,
                       double angle_radians, double neutral_z,
                       std::uint32_t* out_shape);
int sc_occt_draft_selected(std::uint32_t shape,
                           double px, double py, double pz,
                           double dx, double dy, double dz,
                           double angle_radians,
                           ScOcctFacePredicate pred, void* user_data,
                           std::uint32_t* out_shape);
int sc_occt_rotate_around_axis(std::uint32_t shape,
                               double px, double py, double pz,
                               double dx, double dy, double dz,
                               double angle_deg,
                               std::uint32_t* out_shape);
int sc_occt_array_linear(std::uint32_t shape, std::uint32_t count,
                         double sx, double sy, double sz,
                         std::uint32_t* out_shape);
int sc_occt_array_radial(std::uint32_t shape, std::uint32_t count,
                         double px, double py, double pz,
                         double dx, double dy, double dz,
                         double total_angle_rad,
                         std::uint32_t* out_shape);
int sc_occt_helical_sweep(double px, double py, double pz,
                          double dx, double dy, double dz,
                          const double* profile_rz, std::uint64_t point_count,
                          double pitch, double length,
                          std::uint32_t* out_shape);
int sc_occt_compound(const std::uint32_t* shapes, std::uint64_t count,
                     std::uint32_t* out_shape);
int sc_occt_shell_face(std::uint32_t shape, std::uint32_t face_index,
                       double thickness, std::uint32_t* out_shape);
int sc_occt_shell_selected(std::uint32_t shape, double thickness,
                           ScOcctFacePredicate pred, void* user_data,
                           std::uint32_t* out_shape);
int sc_occt_transform(std::uint32_t shape, double tx, double ty, double tz,
                      double rx_deg, double ry_deg, double rz_deg,
                      double uniform_scale, std::uint32_t* out_shape);
int sc_occt_mirror(std::uint32_t shape, double px, double py, double pz,
                   double nx, double ny, double nz, std::uint32_t* out_shape);
int sc_occt_pipe_bspline(const double* points_xyz, std::uint64_t point_count,
                         double radius, std::uint32_t* out_shape);
int sc_occt_offset_shape(std::uint32_t shape, double offset, std::uint32_t* out_shape);
int sc_occt_slice_plane(std::uint32_t shape, double px, double py, double pz,
                        double nx, double ny, double nz, std::uint32_t* out_shape);
int sc_occt_from_mesh(const double* positions_xyz, std::uint64_t vertex_count,
                      const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
                      double tolerance, std::uint32_t* out_shape);
int sc_occt_make_planar_face(const double* outer_xyz, std::uint64_t outer_count,
                             const double* holes_xyz, const std::uint32_t* hole_counts,
                             std::uint64_t hole_num, std::uint32_t* out_shape);
int sc_occt_make_nurbs_face(std::uint32_t u_count, std::uint32_t v_count,
                            std::uint32_t u_degree, std::uint32_t v_degree,
                            const double* control_pts_xyz, const double* weights,
                            std::uint32_t* out_shape);
int sc_occt_sew_shapes(const std::uint32_t* shapes, std::uint64_t count,
                       double tolerance, std::uint8_t make_solid,
                       std::uint32_t* out_shape);
int sc_occt_from_brep_string(const char* brep_ascii, std::uint64_t byte_len,
                             std::uint32_t* out_shape);

int sc_occt_bevel_mesh_edges(std::uint32_t shape_id, const double* positions,
                             const std::uint32_t* edge_pairs, std::size_t edge_count,
                             double width, int segments, std::uint32_t* out_shape);

int sc_occt_tessellate(std::uint32_t shape, double linear_tolerance,
                       double angular_tolerance, ScOcctMeshBuffer* out_mesh);
int sc_occt_shape_stats(std::uint32_t shape, std::uint32_t* out_solids,
                        std::uint32_t* out_shells, std::uint32_t* out_faces,
                        std::uint32_t* out_edges);
int sc_occt_bounds(std::uint32_t shape, double* out_min_xyz, double* out_max_xyz);
int sc_occt_measure_shape(std::uint32_t shape, double* out_volume, double* out_surface_area);
int sc_occt_tangent_plane_at_point(std::uint32_t shape, double px, double py, double pz,
                                   double* out_px, double* out_py, double* out_pz,
                                   double* out_nx, double* out_ny, double* out_nz);
int sc_occt_export_brep(std::uint32_t shape, const char* file_path);
int sc_occt_import_brep(const char* file_path, std::uint32_t* out_shape);
int sc_occt_export_step(std::uint32_t shape, const char* file_path);
int sc_occt_import_step(const char* file_path, std::uint32_t* out_shape);

int sc_occt_parametric_curve_2d(
    double (*eval_x)(double t, void* user),
    double (*eval_y)(double t, void* user),
    void* user,
    double t_min, double t_max,
    std::uint32_t sample_count, double deflection,
    ScPointListBuffer* out_points_xyz);

int sc_occt_parametric_surface_mesh3(
    double (*eval_x)(double u, double v, void* user),
    double (*eval_y)(double u, double v, void* user),
    double (*eval_z)(double u, double v, void* user),
    void* user,
    double u_min, double u_max,
    double v_min, double v_max,
    std::uint32_t u_samples, std::uint32_t v_samples,
    double deflection,
    ScOcctMeshBuffer* out_mesh);

void sc_occt_release_shape(std::uint32_t shape);
void sc_occt_release_mesh(ScOcctMeshBuffer* mesh);
void sc_occt_release_points(ScPointListBuffer* buf);

}
