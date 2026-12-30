#include "modeling_cgal_point_cloud.h"
#include "modeling_cgal_normals.h"
#include <CGAL/Orthogonal_k_neighbor_search.h>
#include <CGAL/Search_traits_3.h>
#include <CGAL/Search_traits_adapter.h>
#include <boost/pending/disjoint_sets.hpp>
#include <boost/property_map/function_property_map.hpp>
#include <numeric>
#include <stdexcept>

#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Min_sphere_of_points_d_traits_3.h>
#include <CGAL/Min_sphere_of_spheres_d.h>
#include <CGAL/Shape_detection/Efficient_RANSAC.h>
#include <CGAL/bilateral_smooth_point_set.h>
#include <CGAL/cluster_point_set.h>
#include <CGAL/compute_average_spacing.h>
#include <CGAL/convex_hull_2.h>
#include <CGAL/edge_aware_upsample_point_set.h>
#include <CGAL/grid_simplify_point_set.h>
#include <CGAL/hierarchy_simplify_point_set.h>
#include <CGAL/jet_smooth_point_set.h>
#include <CGAL/mst_orient_normals.h>
#include <CGAL/pca_estimate_normals.h>
#include <CGAL/property_map.h>
#include <CGAL/remove_outliers.h>
#include <CGAL/vcm_estimate_normals.h>
#include <CGAL/wlop_simplify_and_regularize_point_set.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <new>
#include <utility>
#include <vector>

namespace {

using K = CGAL::Exact_predicates_inexact_constructions_kernel;
using Point3 = K::Point_3;
using Point2 = K::Point_2;
using Vector3 = K::Vector_3;
using PointNormal = std::pair<Point3, Vector3>;

bool readPoints3(const double* xyz, std::uint64_t count, std::vector<Point3>& out) {
    if (!xyz || count == 0U) return false;
    out.clear();
    out.reserve(static_cast<std::size_t>(count));
    for (std::uint64_t i = 0; i < count; ++i) {
        const double x = xyz[i * 3U + 0U];
        const double y = xyz[i * 3U + 1U];
        const double z = xyz[i * 3U + 2U];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return false;
        out.emplace_back(x, y, z);
    }
    return true;
}

bool readPointNormals3(const double* xyz, const double* nxyz, std::uint64_t count,
                       std::vector<PointNormal>& out) {
    if (!xyz || count == 0U) return false;
    out.clear();
    out.reserve(static_cast<std::size_t>(count));
    for (std::uint64_t i = 0; i < count; ++i) {
        const double x = xyz[i * 3U + 0U];
        const double y = xyz[i * 3U + 1U];
        const double z = xyz[i * 3U + 2U];
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return false;
        Vector3 n(0.0, 0.0, 0.0);
        if (nxyz != nullptr) {
            const double nx = nxyz[i * 3U + 0U];
            const double ny = nxyz[i * 3U + 1U];
            const double nz = nxyz[i * 3U + 2U];
            if (!std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz)) return false;
            const double nLen = std::sqrt(nx * nx + ny * ny + nz * nz);
            if (!(nLen > 1e-12)) return false;
            n = Vector3(nx / nLen, ny / nLen, nz / nLen);
        }
        out.emplace_back(Point3(x, y, z), n);
    }
    return true;
}

} // namespace

std::vector<std::vector<std::size_t>> sc_cgal_detail::orientComponents(
    std::vector<Sample>& samples, unsigned neighbors) {
    // CGAL's MST starts at a single seed and partitions its range in place.
    // Split the undirected k-NN graph first and let CGAL reorder only indices.
    auto point = boost::make_function_property_map<std::size_t>(
        [&](std::size_t i) -> const Point3& { return samples[i].first; });
    auto normal = boost::make_function_property_map<std::size_t>(
        [&](std::size_t i) -> Vector3& { return samples[i].second; });
    using Traits = CGAL::Search_traits_adapter<std::size_t, decltype(point), CGAL::Search_traits_3<K>>;
    using Search = CGAL::Orthogonal_k_neighbor_search<Traits>;
    std::vector<std::vector<std::size_t>> parts;
    {
        std::vector<std::size_t> ids(samples.size());
        std::iota(ids.begin(), ids.end(), std::size_t{0});
        Search::Tree tree(ids.begin(), ids.end(), Search::Tree::Splitter(), Traits(point));
        boost::disjoint_sets_with_storage<> sets(ids.size());
        for (auto i : ids) {
            Search query(tree, samples[i].first, neighbors + 1, 0, true, Search::Distance(point));
            for (const auto& hit : query) sets.union_set(i, hit.first);
        }
        std::vector<std::size_t> slot(ids.size(), ids.size());
        for (auto i : ids) {
            auto& index = slot[sets.find_set(i)];
            if (index == ids.size()) {
                index = parts.size();
                parts.emplace_back();
            }
            parts[index].push_back(i);
        }
    }
    for (auto& ids : parts) {
        const auto unresolved = CGAL::mst_orient_normals(
            ids, neighbors, CGAL::parameters::point_map(point).normal_map(normal));
        if (unresolved != ids.end()) {
            throw std::runtime_error("Cannot consistently orient all point normals in a component");
        }
        // Each separate surface needs its own sign and local reference point.
        const auto origin = point[ids.front()];
        Vector3 mean = CGAL::NULL_VECTOR;
        for (auto i : ids) mean = mean + (point[i] - origin);
        mean = mean / static_cast<double>(ids.size());
        double flux = 0;
        for (auto i : ids) flux += ((point[i] - origin) - mean) * normal[i];
        if (flux < 0) {
            for (auto i : ids) normal[i] = -normal[i];
        }
    }
    return parts;
}

namespace {

void ensureNormals(std::vector<PointNormal>& pwn, std::uint32_t neighbors) {
    if (pwn.size() < 4U) return;
    const unsigned int nb = static_cast<unsigned int>(
        std::min<std::size_t>(std::max<std::uint32_t>(3U, neighbors), pwn.size() - 1U));
    CGAL::pca_estimate_normals<CGAL::Sequential_tag>(
        pwn, nb,
        CGAL::parameters::point_map(CGAL::First_of_pair_property_map<PointNormal>())
            .normal_map(CGAL::Second_of_pair_property_map<PointNormal>()));
    sc_cgal_detail::orientComponents(pwn, nb);
}

int exportPoints3(const std::vector<Point3>& pts, ScPointCloud3Buffer* out) {
    if (!out) return 1;
    ScPointCloud3Buffer res{};
    res.point_count = pts.size();
    if (pts.empty()) {
        *out = res;
        return 0;
    }
    res.points_xyz = new (std::nothrow) double[pts.size() * 3U];
    if (!res.points_xyz) return 3;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        res.points_xyz[i * 3U + 0U] = pts[i].x();
        res.points_xyz[i * 3U + 1U] = pts[i].y();
        res.points_xyz[i * 3U + 2U] = pts[i].z();
    }
    *out = res;
    return 0;
}

int exportPointNormals3(const std::vector<PointNormal>& pwn, ScPointCloud3Buffer* out) {
    if (!out) return 1;
    ScPointCloud3Buffer res{};
    res.point_count = pwn.size();
    if (pwn.empty()) {
        *out = res;
        return 0;
    }
    res.points_xyz = new (std::nothrow) double[pwn.size() * 3U];
    res.normals_xyz = new (std::nothrow) double[pwn.size() * 3U];
    if (!res.points_xyz || !res.normals_xyz) {
        delete[] res.points_xyz;
        delete[] res.normals_xyz;
        return 3;
    }
    for (std::size_t i = 0; i < pwn.size(); ++i) {
        res.points_xyz[i * 3U + 0U] = pwn[i].first.x();
        res.points_xyz[i * 3U + 1U] = pwn[i].first.y();
        res.points_xyz[i * 3U + 2U] = pwn[i].first.z();
        res.normals_xyz[i * 3U + 0U] = pwn[i].second.x();
        res.normals_xyz[i * 3U + 1U] = pwn[i].second.y();
        res.normals_xyz[i * 3U + 2U] = pwn[i].second.z();
    }
    *out = res;
    return 0;
}

} // namespace

extern "C" {

void sc_cgal_pc3_release(ScPointCloud3Buffer* buf) {
    if (!buf) return;
    delete[] buf->points_xyz;
    delete[] buf->normals_xyz;
    *buf = ScPointCloud3Buffer{};
}

void sc_cgal_pc2_release(ScPointCloud2Buffer* buf) {
    if (!buf) return;
    delete[] buf->points_xy;
    *buf = ScPointCloud2Buffer{};
}

void sc_cgal_pc3_release_clusters(ScPointClusterBuffer* buf) {
    if (!buf) return;
    delete[] buf->cluster_ids;
    *buf = ScPointClusterBuffer{};
}

void sc_cgal_pc3_release_shapes(ScDetectedShapeListBuffer* buf) {
    if (!buf) return;
    delete[] buf->shapes;
    *buf = ScDetectedShapeListBuffer{};
}

int sc_cgal_pc3_remove_outliers(
    const double* points_xyz, std::uint64_t point_count,
    std::uint32_t neighbors, double remove_percent,
    ScPointCloud3Buffer* out) {
    sc_cgal_pc3_release(out);
    if (!out || !points_xyz || point_count < 4U ||
        neighbors < 2U || !std::isfinite(remove_percent) ||
        !(remove_percent >= 0.0 && remove_percent < 100.0)) {
        return 1;
    }
    try {
        std::vector<Point3> pts;
        if (!readPoints3(points_xyz, point_count, pts)) return 1;
        const unsigned int nb = static_cast<unsigned int>(
            std::min<std::uint64_t>(neighbors, point_count - 1U));
        auto it = CGAL::remove_outliers<CGAL::Sequential_tag>(
            pts, nb,
            CGAL::parameters::threshold_percent(remove_percent));
        pts.erase(it, pts.end());
        return exportPoints3(pts, out);
    } catch (...) {
        sc_cgal_pc3_release(out);
        return 3;
    }
}

int sc_cgal_pc3_smooth_jet(
    const double* points_xyz, std::uint64_t point_count,
    std::uint32_t neighbors, std::uint32_t degree_fitting,
    ScPointCloud3Buffer* out) {
    sc_cgal_pc3_release(out);
    if (!out || !points_xyz || point_count < 6U ||
        neighbors < 3U || degree_fitting < 1U || degree_fitting > 4U) {
        return 1;
    }
    try {
        std::vector<Point3> pts;
        if (!readPoints3(points_xyz, point_count, pts)) return 1;
        const unsigned int nb = static_cast<unsigned int>(
            std::min<std::uint64_t>(neighbors, point_count - 1U));
        // A bivariate jet of degree d has (d+1)(d+2)/2 coefficients.
        // The k-NN query includes the sample itself. CGAL's default Monge
        // degree of two is invalid for a linear fit.
        const unsigned degree = degree_fitting;
        if (nb + 1U < (degree + 1U) * (degree + 2U) / 2U) return 3;
        CGAL::jet_smooth_point_set<CGAL::Sequential_tag>(
            pts, nb, CGAL::parameters::degree_fitting(degree).degree_monge(std::min(degree, 2U)));
        return exportPoints3(pts, out);
    } catch (...) {
        sc_cgal_pc3_release(out);
        return 3;
    }
}

int sc_cgal_pc3_smooth_bilateral(
    const double* points_xyz, const double* normals_xyz, std::uint64_t point_count,
    std::uint32_t neighbors, double sharpness_angle_deg, std::uint32_t iterations,
    ScPointCloud3Buffer* out) {
    sc_cgal_pc3_release(out);
    if (!out || !points_xyz || point_count < 6U ||
        neighbors < 3U || iterations == 0U ||
        !std::isfinite(sharpness_angle_deg) ||
        !(sharpness_angle_deg > 0.0 && sharpness_angle_deg < 90.0)) {
        return 1;
    }
    try {
        std::vector<PointNormal> pwn;
        if (!readPointNormals3(points_xyz, normals_xyz, point_count, pwn)) return 1;
        if (normals_xyz == nullptr) ensureNormals(pwn, neighbors);
        const unsigned int nb = static_cast<unsigned int>(
            std::min<std::uint64_t>(neighbors, pwn.size() - 1U));
        for (std::uint32_t iter = 0; iter < iterations; ++iter) {
            CGAL::bilateral_smooth_point_set<CGAL::Sequential_tag>(
                pwn, nb,
                CGAL::parameters::point_map(CGAL::First_of_pair_property_map<PointNormal>())
                    .normal_map(CGAL::Second_of_pair_property_map<PointNormal>())
                    .sharpness_angle(sharpness_angle_deg));
        }
        return exportPointNormals3(pwn, out);
    } catch (...) {
        sc_cgal_pc3_release(out);
        return 3;
    }
}

int sc_cgal_pc3_simplify_grid(
    const double* points_xyz, std::uint64_t point_count,
    double cell_size,
    ScPointCloud3Buffer* out) {
    sc_cgal_pc3_release(out);
    if (!out || !points_xyz || point_count == 0U ||
        !std::isfinite(cell_size) || !(cell_size > 0.0)) {
        return 1;
    }
    try {
        std::vector<Point3> pts;
        if (!readPoints3(points_xyz, point_count, pts)) return 1;
        auto it = CGAL::grid_simplify_point_set(pts, cell_size);
        pts.erase(it, pts.end());
        return exportPoints3(pts, out);
    } catch (...) {
        sc_cgal_pc3_release(out);
        return 3;
    }
}

int sc_cgal_pc3_simplify_hierarchy(
    const double* points_xyz, std::uint64_t point_count,
    std::uint32_t max_cluster_size, double max_surface_variation,
    ScPointCloud3Buffer* out) {
    sc_cgal_pc3_release(out);
    if (!out || !points_xyz || point_count < 4U ||
        max_cluster_size == 0U ||
        !std::isfinite(max_surface_variation) ||
        !(max_surface_variation > 0.0 && max_surface_variation <= 1.0 / 3.0 + 1e-9)) {
        return 1;
    }
    try {
        std::vector<Point3> pts;
        if (!readPoints3(points_xyz, point_count, pts)) return 1;
        auto it = CGAL::hierarchy_simplify_point_set(
            pts,
            CGAL::parameters::size(static_cast<unsigned int>(max_cluster_size))
                .maximum_variation(std::min(max_surface_variation, 1.0 / 3.0)));
        pts.erase(it, pts.end());
        return exportPoints3(pts, out);
    } catch (...) {
        sc_cgal_pc3_release(out);
        return 3;
    }
}

int sc_cgal_pc3_simplify_wlop(
    const double* points_xyz, std::uint64_t point_count,
    double retain_percent, double neighbor_radius,
    ScPointCloud3Buffer* out) {
    sc_cgal_pc3_release(out);
    if (!out || !points_xyz || point_count < 6U ||
        !std::isfinite(retain_percent) || !(retain_percent > 0.0 && retain_percent <= 100.0) ||
        !std::isfinite(neighbor_radius)) {
        return 1;
    }
    try {
        std::vector<Point3> pts;
        if (!readPoints3(points_xyz, point_count, pts)) return 1;
        double rad = neighbor_radius;
        if (rad <= 0.0) {
            const double spacing = CGAL::compute_average_spacing<CGAL::Sequential_tag>(
                pts, std::min<unsigned int>(6U, static_cast<unsigned int>(pts.size() - 1U)));
            rad = std::max(1e-12, spacing * 4.0);
        }
        std::vector<Point3> resPts;
        CGAL::wlop_simplify_and_regularize_point_set<CGAL::Sequential_tag>(
            pts, std::back_inserter(resPts),
            CGAL::parameters::select_percentage(retain_percent)
                .neighbor_radius(rad));
        return exportPoints3(resPts, out);
    } catch (...) {
        sc_cgal_pc3_release(out);
        return 3;
    }
}

int sc_cgal_pc3_upsample_edge_aware(
    const double* points_xyz, const double* normals_xyz, std::uint64_t point_count,
    double edge_sensitivity, double sharpness_angle_deg,
    double neighbor_radius, std::uint32_t target_point_count,
    ScPointCloud3Buffer* out) {
    sc_cgal_pc3_release(out);
    if (!out || !points_xyz || point_count < 6U ||
        !std::isfinite(edge_sensitivity) || !(edge_sensitivity >= 0.0 && edge_sensitivity <= 1.0) ||
        !std::isfinite(sharpness_angle_deg) || !(sharpness_angle_deg > 0.0 && sharpness_angle_deg < 90.0) ||
        !std::isfinite(neighbor_radius)) {
        return 1;
    }
    try {
        std::vector<PointNormal> pwn;
        if (!readPointNormals3(points_xyz, normals_xyz, point_count, pwn)) return 1;
        if (normals_xyz == nullptr) ensureNormals(pwn, 18U);
        double rad = neighbor_radius;
        if (rad <= 0.0) {
            const double spacing = CGAL::compute_average_spacing<CGAL::Sequential_tag>(
                pwn, std::min<unsigned int>(6U, static_cast<unsigned int>(pwn.size() - 1U)),
                CGAL::parameters::point_map(CGAL::First_of_pair_property_map<PointNormal>()));
            rad = std::max(1e-12, spacing * 3.0);
        }
        const std::size_t targetN = (target_point_count > point_count)
            ? static_cast<std::size_t>(target_point_count)
            : static_cast<std::size_t>(point_count * 2U);
        CGAL::edge_aware_upsample_point_set<CGAL::Sequential_tag>(
            pwn, std::back_inserter(pwn),
            CGAL::parameters::point_map(CGAL::First_of_pair_property_map<PointNormal>())
                .normal_map(CGAL::Second_of_pair_property_map<PointNormal>())
                .edge_sensitivity(edge_sensitivity)
                .sharpness_angle(sharpness_angle_deg)
                .neighbor_radius(rad)
                .number_of_output_points(targetN));
        return exportPointNormals3(pwn, out);
    } catch (...) {
        sc_cgal_pc3_release(out);
        return 3;
    }
}

int sc_cgal_pc3_estimate_normals(
    const double* points_xyz, std::uint64_t point_count,
    std::uint32_t neighbors, std::uint8_t use_vcm,
    ScPointCloud3Buffer* out) {
    sc_cgal_pc3_release(out);
    if (!out || !points_xyz || point_count < 4U || neighbors < 3U) return 1;
    try {
        std::vector<PointNormal> pwn;
        if (!readPointNormals3(points_xyz, nullptr, point_count, pwn)) return 1;
        const unsigned int nb = static_cast<unsigned int>(
            std::min<std::uint64_t>(neighbors, pwn.size() - 1U));
        if (use_vcm != 0U) {
            const double spacing = CGAL::compute_average_spacing<CGAL::Sequential_tag>(
                pwn, std::min<unsigned int>(6U, static_cast<unsigned int>(pwn.size() - 1U)),
                CGAL::parameters::point_map(CGAL::First_of_pair_property_map<PointNormal>()));
            const double offsetR = std::max(1e-12, spacing * 3.0);
            const double convR = std::max(1e-12, spacing * 1.5);
            CGAL::vcm_estimate_normals(
                pwn, offsetR, convR,
                CGAL::parameters::point_map(CGAL::First_of_pair_property_map<PointNormal>())
                    .normal_map(CGAL::Second_of_pair_property_map<PointNormal>()));
            sc_cgal_detail::orientComponents(pwn, nb);
        } else {
            ensureNormals(pwn, nb);
        }
        return exportPointNormals3(pwn, out);
    } catch (...) {
        sc_cgal_pc3_release(out);
        return 3;
    }
}

int sc_cgal_pc3_average_spacing(
    const double* points_xyz, std::uint64_t point_count,
    std::uint32_t neighbors, double* out_spacing) {
    if (!out_spacing || !points_xyz || point_count < 2U || neighbors < 1U) return 1;
    try {
        std::vector<Point3> pts;
        if (!readPoints3(points_xyz, point_count, pts)) return 1;
        const unsigned int nb = static_cast<unsigned int>(
            std::min<std::uint64_t>(neighbors, point_count - 1U));
        *out_spacing = CGAL::compute_average_spacing<CGAL::Sequential_tag>(pts, nb);
        return std::isfinite(*out_spacing) ? 0 : 3;
    } catch (...) {
        return 3;
    }
}

int sc_cgal_pc3_bounding_sphere(
    const double* points_xyz, std::uint64_t point_count,
    double out_center_xyz[3], double* out_radius) {
    if (!out_center_xyz || !out_radius || !points_xyz || point_count == 0U) return 1;
    try {
        std::vector<Point3> pts;
        if (!readPoints3(points_xyz, point_count, pts)) return 1;
        using Traits = CGAL::Min_sphere_of_points_d_traits_3<K, double>;
        using MinSphere = CGAL::Min_sphere_of_spheres_d<Traits>;
        MinSphere ms(pts.begin(), pts.end());
        auto it = ms.center_cartesian_begin();
        out_center_xyz[0] = *it++;
        out_center_xyz[1] = *it++;
        out_center_xyz[2] = *it;
        *out_radius = ms.radius();
        return 0;
    } catch (...) {
        return 3;
    }
}

int sc_cgal_pc3_cluster(
    const double* points_xyz, std::uint64_t point_count,
    double neighbor_radius,
    ScPointClusterBuffer* out) {
    sc_cgal_pc3_release_clusters(out);
    if (!out || !points_xyz || point_count == 0U || !std::isfinite(neighbor_radius) || neighbor_radius < 0.0) return 1;
    try {
        std::vector<Point3> pts;
        if (!readPoints3(points_xyz, point_count, pts)) return 1;
        if (pts.size() < 3U) {
            ScPointClusterBuffer res{};
            res.point_count = pts.size();
            res.cluster_ids = new (std::nothrow) std::uint32_t[pts.size()];
            if (!res.cluster_ids) return 3;
            if (pts.size() == 2U && neighbor_radius > 0.0 &&
                CGAL::squared_distance(pts[0], pts[1]) > neighbor_radius * neighbor_radius) {
                res.cluster_count = 2U;
                res.cluster_ids[0] = 0U;
                res.cluster_ids[1] = 1U;
            } else {
                res.cluster_count = 1U;
                std::fill(res.cluster_ids, res.cluster_ids + pts.size(), 0U);
            }
            *out = res;
            return 0;
        }
        std::vector<std::size_t> indices(pts.size());
        for (std::size_t i = 0; i < pts.size(); ++i) indices[i] = i;
        std::vector<int> clusterIds(pts.size(), -1);
        auto ptMap = boost::make_iterator_property_map(pts.begin(), boost::typed_identity_property_map<std::size_t>());
        auto clMap = boost::make_iterator_property_map(clusterIds.begin(), boost::typed_identity_property_map<std::size_t>());

        const std::size_t nClusters = CGAL::cluster_point_set(
            indices, clMap,
            CGAL::parameters::point_map(ptMap)
                .neighbor_radius(neighbor_radius));

        ScPointClusterBuffer res{};
        res.point_count = pts.size();
        res.cluster_count = static_cast<std::uint32_t>(nClusters);
        res.cluster_ids = new (std::nothrow) std::uint32_t[pts.size()];
        if (!res.cluster_ids) return 3;
        for (std::size_t i = 0; i < pts.size(); ++i) {
            res.cluster_ids[i] = (clusterIds[i] >= 0) ? static_cast<std::uint32_t>(clusterIds[i]) : 0U;
        }
        *out = res;
        return 0;
    } catch (...) {
        sc_cgal_pc3_release_clusters(out);
        return 3;
    }
}

int sc_cgal_pc3_detect_shapes(
    const double* points_xyz, const double* normals_xyz, std::uint64_t point_count,
    std::uint32_t min_points, double epsilon, double normal_threshold,
    ScDetectedShapeListBuffer* out) {
    sc_cgal_pc3_release_shapes(out);
    if (!out || !points_xyz || point_count < 10U || min_points < 3U ||
        !std::isfinite(epsilon) || epsilon < 0.0 || !std::isfinite(normal_threshold) ||
        !(normal_threshold > 0.0 && normal_threshold <= 1.0)) {
        return 1;
    }
    try {
        std::vector<PointNormal> pwn;
        if (!readPointNormals3(points_xyz, normals_xyz, point_count, pwn)) return 1;
        if (normals_xyz == nullptr) ensureNormals(pwn, 18U);

        using PointMap = CGAL::First_of_pair_property_map<PointNormal>;
        using NormalMap = CGAL::Second_of_pair_property_map<PointNormal>;
        using Traits = CGAL::Shape_detection::Efficient_RANSAC_traits<K, std::vector<PointNormal>, PointMap, NormalMap>;
        using Ransac = CGAL::Shape_detection::Efficient_RANSAC<Traits>;
        using PlaneShape = CGAL::Shape_detection::Plane<Traits>;
        using SphereShape = CGAL::Shape_detection::Sphere<Traits>;
        using CylinderShape = CGAL::Shape_detection::Cylinder<Traits>;
        using ConeShape = CGAL::Shape_detection::Cone<Traits>;
        using TorusShape = CGAL::Shape_detection::Torus<Traits>;

        Ransac ransac;
        ransac.set_input(pwn);
        ransac.add_shape_factory<PlaneShape>();
        ransac.add_shape_factory<SphereShape>();
        ransac.add_shape_factory<CylinderShape>();
        ransac.add_shape_factory<ConeShape>();
        ransac.add_shape_factory<TorusShape>();

        Ransac::Parameters params;
        params.probability = 0.05;
        params.min_points = static_cast<std::size_t>(min_points);
        params.normal_threshold = normal_threshold;
        if (epsilon > 0.0) {
            params.epsilon = epsilon;
            params.cluster_epsilon = epsilon * 4.0;
        }
        ransac.detect(params);

        std::vector<ScDetectedShape3> detected;
        for (const auto& shape : ransac.shapes()) {
            ScDetectedShape3 s{};
            s.inlier_count = static_cast<std::uint32_t>(shape->indices_of_assigned_points().size());
            if (const auto* pl = dynamic_cast<const PlaneShape*>(shape.get())) {
                s.kind = 0U;
                const Vector3 n = pl->plane_normal();
                s.axis_xyz[0] = n.x(); s.axis_xyz[1] = n.y(); s.axis_xyz[2] = n.z();
                s.secondary_param = pl->d();
                detected.push_back(s);
            } else if (const auto* sp = dynamic_cast<const SphereShape*>(shape.get())) {
                s.kind = 1U;
                const Point3 c = sp->center();
                s.center_xyz[0] = c.x(); s.center_xyz[1] = c.y(); s.center_xyz[2] = c.z();
                s.radius = sp->radius();
                detected.push_back(s);
            } else if (const auto* cy = dynamic_cast<const CylinderShape*>(shape.get())) {
                s.kind = 2U;
                const auto ax = cy->axis();
                const Point3 p = ax.point(0);
                const Vector3 vRaw = ax.to_vector();
                const double vLen = std::sqrt(vRaw.squared_length());
                const Vector3 v = (vLen > 1e-12) ? (vRaw / vLen) : Vector3(0.0, 0.0, 1.0);
                s.center_xyz[0] = p.x(); s.center_xyz[1] = p.y(); s.center_xyz[2] = p.z();
                s.axis_xyz[0] = v.x(); s.axis_xyz[1] = v.y(); s.axis_xyz[2] = v.z();
                s.radius = cy->radius();
                detected.push_back(s);
            } else if (const auto* co = dynamic_cast<const ConeShape*>(shape.get())) {
                s.kind = 3U;
                const Point3 a = co->apex();
                const Vector3 vRaw = co->axis();
                const double vLen = std::sqrt(vRaw.squared_length());
                const Vector3 v = (vLen > 1e-12) ? (vRaw / vLen) : Vector3(0.0, 0.0, 1.0);
                s.center_xyz[0] = a.x(); s.center_xyz[1] = a.y(); s.center_xyz[2] = a.z();
                s.axis_xyz[0] = v.x(); s.axis_xyz[1] = v.y(); s.axis_xyz[2] = v.z();
                s.secondary_param = co->angle();
                detected.push_back(s);
            } else if (const auto* to = dynamic_cast<const TorusShape*>(shape.get())) {
                s.kind = 4U;
                const Point3 c = to->center();
                const Vector3 vRaw = to->axis();
                const double vLen = std::sqrt(vRaw.squared_length());
                const Vector3 v = (vLen > 1e-12) ? (vRaw / vLen) : Vector3(0.0, 0.0, 1.0);
                s.center_xyz[0] = c.x(); s.center_xyz[1] = c.y(); s.center_xyz[2] = c.z();
                s.axis_xyz[0] = v.x(); s.axis_xyz[1] = v.y(); s.axis_xyz[2] = v.z();
                s.radius = to->major_radius();
                s.secondary_param = to->minor_radius();
                detected.push_back(s);
            }
        }

        ScDetectedShapeListBuffer res{};
        res.shape_count = detected.size();
        if (!detected.empty()) {
            res.shapes = new (std::nothrow) ScDetectedShape3[detected.size()];
            if (!res.shapes) return 3;
            std::copy(detected.begin(), detected.end(), res.shapes);
        }
        *out = res;
        return 0;
    } catch (...) {
        sc_cgal_pc3_release_shapes(out);
        return 3;
    }
}

int sc_cgal_pc2_convex_hull(
    const double* points_xy, std::uint64_t point_count,
    ScPointCloud2Buffer* out) {
    sc_cgal_pc2_release(out);
    if (!out || !points_xy || point_count < 3U) return 1;
    try {
        std::vector<Point2> pts;
        pts.reserve(static_cast<std::size_t>(point_count));
        for (std::uint64_t i = 0; i < point_count; ++i) {
            const double x = points_xy[i * 2U + 0U];
            const double y = points_xy[i * 2U + 1U];
            if (!std::isfinite(x) || !std::isfinite(y)) return 1;
            pts.emplace_back(x, y);
        }
        std::vector<Point2> hull;
        CGAL::convex_hull_2(pts.begin(), pts.end(), std::back_inserter(hull));
        ScPointCloud2Buffer res{};
        res.point_count = hull.size();
        if (!hull.empty()) {
            res.points_xy = new (std::nothrow) double[hull.size() * 2U];
            if (!res.points_xy) return 3;
            for (std::size_t i = 0; i < hull.size(); ++i) {
                res.points_xy[i * 2U + 0U] = hull[i].x();
                res.points_xy[i * 2U + 1U] = hull[i].y();
            }
        }
        *out = res;
        return 0;
    } catch (...) {
        sc_cgal_pc2_release(out);
        return 3;
    }
}

} // extern "C"
