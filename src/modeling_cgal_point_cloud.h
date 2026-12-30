#pragma once

#include <cstdint>

extern "C" {

struct ScPointCloud3Buffer {
    double* points_xyz = nullptr;   // point_count * 3
    double* normals_xyz = nullptr;  // optional: point_count * 3 or nullptr
    std::uint64_t point_count = 0;
};

struct ScPointCloud2Buffer {
    double* points_xy = nullptr;    // point_count * 2
    std::uint64_t point_count = 0;
};

struct ScPointClusterBuffer {
    std::uint32_t* cluster_ids = nullptr; // point_count
    std::uint64_t point_count = 0;
    std::uint32_t cluster_count = 0;
};

struct ScDetectedShape3 {
    std::uint8_t kind = 0;          // 0=Plane, 1=Sphere, 2=Cylinder, 3=Cone, 4=Torus
    std::uint32_t inlier_count = 0;
    double center_xyz[3] = {0.0, 0.0, 0.0};
    double axis_xyz[3] = {0.0, 0.0, 0.0};
    double radius = 0.0;            // sphere radius, cylinder radius, or torus major radius
    double secondary_param = 0.0;   // plane d, cone half-angle rad, or torus minor radius
};

struct ScDetectedShapeListBuffer {
    ScDetectedShape3* shapes = nullptr;
    std::uint64_t shape_count = 0;
};

void sc_cgal_pc3_release(ScPointCloud3Buffer* buf);
void sc_cgal_pc2_release(ScPointCloud2Buffer* buf);
void sc_cgal_pc3_release_clusters(ScPointClusterBuffer* buf);
void sc_cgal_pc3_release_shapes(ScDetectedShapeListBuffer* buf);

int sc_cgal_pc3_remove_outliers(
    const double* points_xyz, std::uint64_t point_count,
    std::uint32_t neighbors, double remove_percent,
    ScPointCloud3Buffer* out);

int sc_cgal_pc3_smooth_jet(
    const double* points_xyz, std::uint64_t point_count,
    std::uint32_t neighbors, std::uint32_t degree_fitting,
    ScPointCloud3Buffer* out);

int sc_cgal_pc3_smooth_bilateral(
    const double* points_xyz, const double* normals_xyz, std::uint64_t point_count,
    std::uint32_t neighbors, double sharpness_angle_deg, std::uint32_t iterations,
    ScPointCloud3Buffer* out);

int sc_cgal_pc3_simplify_grid(
    const double* points_xyz, std::uint64_t point_count,
    double cell_size,
    ScPointCloud3Buffer* out);

int sc_cgal_pc3_simplify_hierarchy(
    const double* points_xyz, std::uint64_t point_count,
    std::uint32_t max_cluster_size, double max_surface_variation,
    ScPointCloud3Buffer* out);

int sc_cgal_pc3_simplify_wlop(
    const double* points_xyz, std::uint64_t point_count,
    double retain_percent, double neighbor_radius,
    ScPointCloud3Buffer* out);

int sc_cgal_pc3_upsample_edge_aware(
    const double* points_xyz, const double* normals_xyz, std::uint64_t point_count,
    double edge_sensitivity, double sharpness_angle_deg,
    double neighbor_radius, std::uint32_t target_point_count,
    ScPointCloud3Buffer* out);

int sc_cgal_pc3_estimate_normals(
    const double* points_xyz, std::uint64_t point_count,
    std::uint32_t neighbors, std::uint8_t use_vcm,
    ScPointCloud3Buffer* out);

int sc_cgal_pc3_average_spacing(
    const double* points_xyz, std::uint64_t point_count,
    std::uint32_t neighbors, double* out_spacing);

int sc_cgal_pc3_bounding_sphere(
    const double* points_xyz, std::uint64_t point_count,
    double out_center_xyz[3], double* out_radius);

int sc_cgal_pc3_cluster(
    const double* points_xyz, std::uint64_t point_count,
    double neighbor_radius,
    ScPointClusterBuffer* out);

int sc_cgal_pc3_detect_shapes(
    const double* points_xyz, const double* normals_xyz, std::uint64_t point_count,
    std::uint32_t min_points, double epsilon, double normal_threshold,
    ScDetectedShapeListBuffer* out);

int sc_cgal_pc2_convex_hull(
    const double* points_xy, std::uint64_t point_count,
    ScPointCloud2Buffer* out);

} // extern "C"
