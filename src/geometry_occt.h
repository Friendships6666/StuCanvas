#pragma once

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

int sc_occt_extrude_circle(double x, double y, double radius, double height,
                           std::uint32_t* out_shape);
int sc_occt_extrude_rectangle(double min_x, double min_y, double max_x,
                              double max_y, double height, std::uint32_t* out_shape);
int sc_occt_loft_circles(double x0, double y0, double z0, double r0,
                         double x1, double y1, double z1, double r1,
                         std::uint32_t* out_shape);
int sc_occt_loft_rectangles(double min_x0, double min_y0, double max_x0, double max_y0, double z0,
                            double min_x1, double min_y1, double max_x1, double max_y1, double z1,
                            std::uint32_t* out_shape);
int sc_occt_revolve_circle(double x, double y, double radius, double angle_radians,
                           std::uint32_t* out_shape);
int sc_occt_revolve_rectangle(double min_x, double min_y, double max_x,
                              double max_y, double angle_radians,
                              std::uint32_t* out_shape);
int sc_occt_sweep_circle(double x0, double y0, double z0, double x1, double y1,
                         double z1, double radius, std::uint32_t* out_shape);

int sc_occt_boolean(std::uint32_t shape_a, std::uint32_t shape_b,
                    std::uint8_t operation, double fuzzy_tolerance,
                    std::uint32_t* out_shape);
int sc_occt_fillet_all(std::uint32_t shape, double radius,
                       std::uint32_t* out_shape);
int sc_occt_chamfer_all(std::uint32_t shape, double distance,
                        std::uint32_t* out_shape);
int sc_occt_draft_face(std::uint32_t shape, std::uint32_t face_index,
                       double angle_radians, double neutral_z,
                       std::uint32_t* out_shape);
int sc_occt_shell_face(std::uint32_t shape, std::uint32_t face_index,
                       double thickness, std::uint32_t* out_shape);
int sc_occt_transform(std::uint32_t shape, double tx, double ty, double tz,
                      double rx_deg, double ry_deg, double rz_deg,
                      double uniform_scale, std::uint32_t* out_shape);
int sc_occt_mirror(std::uint32_t shape, double px, double py, double pz,
                   double nx, double ny, double nz, std::uint32_t* out_shape);

int sc_occt_tessellate(std::uint32_t shape, double linear_tolerance,
                       double angular_tolerance, ScOcctMeshBuffer* out_mesh);
int sc_occt_shape_stats(std::uint32_t shape, std::uint32_t* out_solids,
                        std::uint32_t* out_shells, std::uint32_t* out_faces,
                        std::uint32_t* out_edges);
int sc_occt_measure_shape(std::uint32_t shape, double* out_volume, double* out_surface_area);
int sc_occt_export_brep(std::uint32_t shape, const char* file_path);

void sc_occt_release_shape(std::uint32_t shape);
void sc_occt_release_mesh(ScOcctMeshBuffer* mesh);

}
