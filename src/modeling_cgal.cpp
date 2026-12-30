#include "modeling_cgal.h"

#include <CGAL/AABB_face_graph_triangle_primitive.h>
#include <CGAL/AABB_traits_3.h>
#include <CGAL/AABB_tree.h>
#include <CGAL/AABB_triangle_primitive_3.h>
#include <CGAL/Advancing_front_surface_reconstruction.h>
#include <CGAL/Exact_predicates_exact_constructions_kernel.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Heat_method_3/Surface_mesh_geodesic_distances_3.h>
#include <CGAL/Optimal_bounding_box/oriented_bounding_box.h>
#include <CGAL/Side_of_triangle_mesh.h>
#include <CGAL/Subdivision_method_3/subdivision_methods_3.h>
#include <CGAL/alpha_wrap_3.h>
#include <CGAL/extract_mean_curvature_flow_skeleton.h>
#include <CGAL/mesh_segmentation.h>
#include <manifold/manifold.h>
#include <CGAL/IO/OBJ.h>
#include <CGAL/IO/OFF.h>
#include <CGAL/IO/PLY.h>
#include <CGAL/IO/STL.h>
#include <CGAL/Polygon_mesh_processing/angle_and_area_smoothing.h>
#include <CGAL/Polygon_mesh_processing/bbox.h>
#include <CGAL/Polygon_mesh_processing/clip.h>
#include <CGAL/Polygon_mesh_processing/connected_components.h>
#include <CGAL/Polygon_mesh_processing/corefinement.h>
#include <CGAL/Polygon_mesh_processing/distance.h>
#include <CGAL/Polygon_mesh_processing/measure.h>
#include <CGAL/Polygon_mesh_processing/orient_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/orientation.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/remesh.h>
#include <CGAL/Polygon_mesh_processing/repair.h>
#include <CGAL/Polygon_mesh_processing/repair_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/self_intersections.h>
#include <CGAL/Polygon_mesh_processing/stitch_borders.h>
#include <CGAL/Polygon_mesh_processing/tangential_relaxation.h>
#include <CGAL/Polygon_mesh_processing/triangulate_faces.h>
#include <CGAL/Polygon_mesh_processing/triangulate_hole.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Surface_mesh_simplification/Policies/Edge_collapse/Edge_count_ratio_stop_predicate.h>
#include <CGAL/Surface_mesh_simplification/edge_collapse.h>
#include <CGAL/boost/graph/helpers.h>
#include <CGAL/boost/graph/split_graph_into_polylines.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <new>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using Kernel = CGAL::Exact_predicates_exact_constructions_kernel;
using Point = Kernel::Point_3;
using Mesh = CGAL::Surface_mesh<Point>;
using EpickKernel = CGAL::Exact_predicates_inexact_constructions_kernel;
using EpickPoint = EpickKernel::Point_3;
using EpickMesh = CGAL::Surface_mesh<EpickPoint>;
namespace PMP = CGAL::Polygon_mesh_processing;

struct MeshInput {
    std::vector<double> positions;
    std::vector<std::uint32_t> indices;
};

MeshInput copyInput(const double* positions, std::uint64_t vertexCount,
                    const std::uint32_t* indices, std::uint64_t triangleCount) {
    if ((vertexCount != 0 && positions == nullptr) ||
        (triangleCount != 0 && indices == nullptr)) {
        throw std::invalid_argument("null mesh input");
    }
    if (vertexCount > std::numeric_limits<std::uint32_t>::max() ||
        triangleCount > std::numeric_limits<std::size_t>::max() / 3) {
        throw std::length_error("mesh exceeds supported range");
    }
    MeshInput result;
    if (vertexCount != 0) {
        result.positions.assign(positions, positions + vertexCount * 3);
        for (const double coord : result.positions) {
            if (!std::isfinite(coord)) throw std::invalid_argument("mesh coordinates must be finite");
        }
    }
    if (triangleCount != 0) result.indices.assign(indices, indices + triangleCount * 3);
    for (const auto index : result.indices) {
        if (index >= vertexCount) throw std::out_of_range("mesh index out of range");
    }
    return result;
}

template <class MeshT>
MeshT makeMesh(const MeshInput& input) {
    MeshT mesh;
    using PointT = typename MeshT::Point;
    std::vector<typename MeshT::Vertex_index> vertices;
    vertices.reserve(input.positions.size() / 3);
    for (std::size_t i = 0; i < input.positions.size(); i += 3) {
        vertices.push_back(mesh.add_vertex(PointT(input.positions[i], input.positions[i + 1],
                                                  input.positions[i + 2])));
    }
    for (std::size_t i = 0; i < input.indices.size(); i += 3) {
        const auto face = mesh.add_face(vertices[input.indices[i]],
                                        vertices[input.indices[i + 1]],
                                        vertices[input.indices[i + 2]]);
        if (face == MeshT::null_face()) throw std::invalid_argument("invalid oriented triangle mesh");
    }
    return mesh;
}

// Flat shading and UV seams can split one shell into disconnected faces.
// Restore only matching, oppositely directed borders before topology operations.
// Index-addressed queries must keep the original vertex numbering.
template <class MeshT>
void stitchSeams(MeshT& mesh) {
    if (!CGAL::is_closed(mesh)) {
        PMP::stitch_borders(mesh);
        mesh.collect_garbage();
    }
}

template <class MeshT>
int exportMesh(const MeshT& mesh, ScMeshBuffer* out) {
    if (out == nullptr) return 1;
    const auto vertexCount = static_cast<std::uint64_t>(mesh.number_of_vertices());
    const auto triangleCount = static_cast<std::uint64_t>(mesh.number_of_faces());
    if (vertexCount > std::numeric_limits<std::uint32_t>::max()) return 2;

    ScMeshBuffer result{};
    result.vertex_count = vertexCount;
    result.triangle_count = triangleCount;
    result.positions_xyz = new (std::nothrow) double[static_cast<std::size_t>(vertexCount) * 3];
    if (vertexCount != 0 && result.positions_xyz == nullptr) return 3;
    result.triangle_indices = new (std::nothrow) std::uint32_t[static_cast<std::size_t>(triangleCount) * 3];
    if (triangleCount != 0 && result.triangle_indices == nullptr) {
        delete[] result.positions_xyz;
        return 3;
    }

    std::vector<std::uint32_t> vertexMap(
        static_cast<std::size_t>(mesh.number_of_vertices() + mesh.number_of_removed_vertices()),
        std::numeric_limits<std::uint32_t>::max());
    std::uint32_t nextVertex = 0;
    for (const auto vertex : vertices(mesh)) {
        const auto point = mesh.point(vertex);
        const auto index = nextVertex++;
        const auto rawIdx = static_cast<std::size_t>(vertex.idx());
        if (rawIdx >= vertexMap.size()) {
            delete[] result.positions_xyz;
            delete[] result.triangle_indices;
            return 4;
        }
        vertexMap[rawIdx] = index;
        result.positions_xyz[static_cast<std::size_t>(index) * 3 + 0] = CGAL::to_double(point.x());
        result.positions_xyz[static_cast<std::size_t>(index) * 3 + 1] = CGAL::to_double(point.y());
        result.positions_xyz[static_cast<std::size_t>(index) * 3 + 2] = CGAL::to_double(point.z());
    }

    std::uint64_t nextTriangle = 0;
    for (const auto face : faces(mesh)) {
        std::size_t offset = static_cast<std::size_t>(nextTriangle++) * 3;
        std::size_t corner = 0;
        for (const auto vertex : vertices_around_face(mesh.halfedge(face), mesh)) {
            if (corner >= 3) {
                delete[] result.positions_xyz;
                delete[] result.triangle_indices;
                return 4;
            }
            const auto rawIdx = static_cast<std::size_t>(vertex.idx());
            if (rawIdx >= vertexMap.size() || vertexMap[rawIdx] == std::numeric_limits<std::uint32_t>::max()) {
                delete[] result.positions_xyz;
                delete[] result.triangle_indices;
                return 4;
            }
            result.triangle_indices[offset + corner++] = vertexMap[rawIdx];
        }
        if (corner != 3) {
            delete[] result.positions_xyz;
            delete[] result.triangle_indices;
            return 4;
        }
    }
    *out = result;
    return 0;
}

void clearOutput(ScMeshBuffer* mesh) {
    if (mesh == nullptr) return;
    delete[] mesh->positions_xyz;
    delete[] mesh->triangle_indices;
    *mesh = ScMeshBuffer{};
}

} // namespace

extern "C" int sc_cgal_epeck_boolean_mesh3(
    const double* aPositions, std::uint64_t aVertexCount,
    const std::uint32_t* aIndices, std::uint64_t aTriangleCount,
    const double* bPositions, std::uint64_t bVertexCount,
    const std::uint32_t* bIndices, std::uint64_t bTriangleCount,
    std::uint8_t operation, ScMeshBuffer* outMesh) {
    if (outMesh == nullptr || operation > 2) return 1;
    *outMesh = ScMeshBuffer{};
    try {
        Mesh a = makeMesh<Mesh>(copyInput(aPositions, aVertexCount, aIndices, aTriangleCount));
        Mesh b = makeMesh<Mesh>(copyInput(bPositions, bVertexCount, bIndices, bTriangleCount));
        stitchSeams(a);
        stitchSeams(b);
        if (!CGAL::is_closed(a) || !CGAL::is_closed(b) ||
            PMP::does_self_intersect(a) || PMP::does_self_intersect(b)) return 2;
        Mesh result;
        bool success = false;
        if (operation == 0) {
            success = PMP::corefine_and_compute_union(a, b, result);
        } else if (operation == 1) {
            success = PMP::corefine_and_compute_difference(a, b, result);
        } else {
            success = PMP::corefine_and_compute_intersection(a, b, result);
        }
        if (!success) return 2;
        return exportMesh(result, outMesh);
    } catch (...) {
        clearOutput(outMesh);
        return 3;
    }
}

extern "C" int sc_cgal_epeck_validate_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    std::uint8_t* isClosed, std::uint8_t* isSelfIntersecting) {
    if (isClosed == nullptr || isSelfIntersecting == nullptr) return 1;
    *isClosed = 0;
    *isSelfIntersecting = 0;
    try {
        const Mesh mesh = makeMesh<Mesh>(copyInput(positions, vertexCount, indices, triangleCount));
        *isClosed = static_cast<std::uint8_t>(CGAL::is_closed(mesh));
        *isSelfIntersecting = static_cast<std::uint8_t>(PMP::does_self_intersect(mesh));
        return CGAL::is_valid_polygon_mesh(mesh) ? 0 : 2;
    } catch (...) {
        return 3;
    }
}

extern "C" int sc_cgal_remesh_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    double targetEdgeLength, std::uint32_t iterations,
    ScMeshBuffer* outMesh) {
    if (outMesh == nullptr || !std::isfinite(targetEdgeLength) || targetEdgeLength <= 0.0 || iterations == 0) {
        return 1;
    }
    *outMesh = ScMeshBuffer{};
    try {
        EpickMesh mesh = makeMesh<EpickMesh>(copyInput(positions, vertexCount, indices, triangleCount));
        stitchSeams(mesh);
        if (!CGAL::is_valid_polygon_mesh(mesh)) return 2;
        PMP::isotropic_remeshing(faces(mesh), targetEdgeLength, mesh,
                                 CGAL::parameters::number_of_iterations(iterations));
        mesh.collect_garbage();
        return exportMesh(mesh, outMesh);
    } catch (...) {
        clearOutput(outMesh);
        return 3;
    }
}

extern "C" int sc_cgal_smooth_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    double timeStep, std::uint32_t iterations,
    ScMeshBuffer* outMesh) {
    if (outMesh == nullptr || !std::isfinite(timeStep) || timeStep <= 0.0 || iterations == 0) {
        return 1;
    }
    *outMesh = ScMeshBuffer{};
    try {
        EpickMesh mesh = makeMesh<EpickMesh>(copyInput(positions, vertexCount, indices, triangleCount));
        stitchSeams(mesh);
        if (!CGAL::is_valid_polygon_mesh(mesh)) return 2;
        const std::uint32_t scaledIters = static_cast<std::uint32_t>(
            std::max<double>(1.0, std::round(static_cast<double>(iterations) * std::clamp(timeStep, 0.05, 10.0))));
        PMP::angle_and_area_smoothing(
            mesh, CGAL::parameters::number_of_iterations(scaledIters).use_safety_constraints(true));
        mesh.collect_garbage();
        return exportMesh(mesh, outMesh);
    } catch (...) {
        clearOutput(outMesh);
        return 3;
    }
}

extern "C" int sc_cgal_repair_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    ScMeshBuffer* outMesh) {
    if (outMesh == nullptr) return 1;
    *outMesh = ScMeshBuffer{};
    try {
        const MeshInput input = copyInput(positions, vertexCount, indices, triangleCount);
        std::vector<EpickPoint> points;
        points.reserve(input.positions.size() / 3);
        for (std::size_t i = 0; i < input.positions.size(); i += 3) {
            points.emplace_back(input.positions[i], input.positions[i + 1], input.positions[i + 2]);
        }
        std::vector<std::vector<std::size_t>> polygons;
        polygons.reserve(input.indices.size() / 3);
        for (std::size_t i = 0; i < input.indices.size(); i += 3) {
            polygons.push_back({input.indices[i], input.indices[i + 1], input.indices[i + 2]});
        }
        PMP::repair_polygon_soup(points, polygons);
        PMP::orient_polygon_soup(points, polygons);
        EpickMesh mesh;
        PMP::polygon_soup_to_polygon_mesh(points, polygons, mesh);
        PMP::stitch_borders(mesh);
        PMP::remove_isolated_vertices(mesh);
        if (CGAL::is_closed(mesh)) PMP::orient_to_bound_a_volume(mesh);
        mesh.collect_garbage();
        if (!CGAL::is_valid_polygon_mesh(mesh)) return 2;
        return exportMesh(mesh, outMesh);
    } catch (...) {
        clearOutput(outMesh);
        return 3;
    }
}

extern "C" int sc_cgal_simplify_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    double targetEdgeRatio, ScMeshBuffer* outMesh) {
    if (outMesh == nullptr || !std::isfinite(targetEdgeRatio) ||
        targetEdgeRatio <= 0.0 || targetEdgeRatio >= 1.0) {
        return 1;
    }
    *outMesh = ScMeshBuffer{};
    try {
        EpickMesh mesh = makeMesh<EpickMesh>(copyInput(positions, vertexCount, indices, triangleCount));
        stitchSeams(mesh);
        if (!CGAL::is_valid_polygon_mesh(mesh)) return 2;
        CGAL::Surface_mesh_simplification::Edge_count_ratio_stop_predicate<EpickMesh> stop(targetEdgeRatio);
        CGAL::Surface_mesh_simplification::edge_collapse(mesh, stop);
        mesh.collect_garbage();
        if (!CGAL::is_valid_polygon_mesh(mesh)) return 2;
        return exportMesh(mesh, outMesh);
    } catch (...) {
        clearOutput(outMesh);
        return 3;
    }
}

extern "C" int sc_cgal_fill_holes_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    ScMeshBuffer* outMesh) {
    if (outMesh == nullptr) return 1;
    *outMesh = ScMeshBuffer{};
    try {
        EpickMesh mesh = makeMesh<EpickMesh>(copyInput(positions, vertexCount, indices, triangleCount));
        stitchSeams(mesh);
        if (!CGAL::is_valid_polygon_mesh(mesh)) return 2;
        for (const auto h : halfedges(mesh)) {
            if (is_border(h, mesh)) {
                std::vector<EpickMesh::Face_index> patchFacets;
                PMP::triangulate_hole(
                    mesh, h, CGAL::parameters::face_output_iterator(std::back_inserter(patchFacets)));
            }
        }
        mesh.collect_garbage();
        if (!CGAL::is_valid_polygon_mesh(mesh)) return 2;
        return exportMesh(mesh, outMesh);
    } catch (...) {
        clearOutput(outMesh);
        return 3;
    }
}

extern "C" int sc_cgal_keep_largest_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    ScMeshBuffer* outMesh) {
    if (outMesh == nullptr) return 1;
    *outMesh = ScMeshBuffer{};
    try {
        EpickMesh mesh = makeMesh<EpickMesh>(copyInput(positions, vertexCount, indices, triangleCount));
        stitchSeams(mesh);
        if (!CGAL::is_valid_polygon_mesh(mesh)) return 2;
        PMP::keep_largest_connected_components(mesh, 1);
        mesh.collect_garbage();
        if (!CGAL::is_valid_polygon_mesh(mesh)) return 2;
        return exportMesh(mesh, outMesh);
    } catch (...) {
        clearOutput(outMesh);
        return 3;
    }
}

extern "C" int sc_cgal_measure_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    double* outVolume, double* outSurfaceArea) {
    if (outVolume == nullptr || outSurfaceArea == nullptr) return 1;
    try {
        EpickMesh mesh = makeMesh<EpickMesh>(copyInput(positions, vertexCount, indices, triangleCount));
        stitchSeams(mesh);
        if (!CGAL::is_valid_polygon_mesh(mesh)) return 2;
        *outSurfaceArea = PMP::area(mesh);
        *outVolume = CGAL::is_closed(mesh) ? PMP::volume(mesh) : 0.0;
        return 0;
    } catch (...) {
        return 3;
    }
}

extern "C" int sc_cgal_export_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    const char* filePath, std::uint8_t format) {
    if (filePath == nullptr || filePath[0] == '\0' || format < 1 || format > 4) return 1;
    try {
        const EpickMesh mesh = makeMesh<EpickMesh>(copyInput(positions, vertexCount, indices, triangleCount));
        const std::string path(filePath);
        bool ok = false;
        if (format == 1) ok = CGAL::IO::write_OFF(path, mesh);
        else if (format == 2) ok = CGAL::IO::write_STL(path, mesh);
        else if (format == 3) ok = CGAL::IO::write_OBJ(path, mesh);
        else ok = CGAL::IO::write_PLY(path, mesh);
        return ok ? 0 : 2;
    } catch (...) {
        return 3;
    }
}

namespace {
thread_local char g_geomLastErrBuf[1024]{};
}

extern "C" void sc_geometry_set_last_error(const char* backend, const char* detail) {
    std::string msg;
    if (backend && backend[0] != '\0') {
        msg.append("[");
        msg.append(backend);
        msg.append("] ");
    }
    if (detail && detail[0] != '\0') {
        msg.append(detail);
    }
    const std::size_t n = std::min(msg.size(), sizeof(g_geomLastErrBuf) - 1);
    std::memcpy(g_geomLastErrBuf, msg.data(), n);
    g_geomLastErrBuf[n] = '\0';
}

extern "C" const char* sc_geometry_last_error() {
    return g_geomLastErrBuf;
}

extern "C" void sc_cgal_epeck_release_mesh(ScMeshBuffer* mesh) {
    clearOutput(mesh);
}

extern "C" int sc_cgal_subdivide_loop_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    std::uint32_t iterations, ScMeshBuffer* outMesh) {
    if (outMesh == nullptr || iterations == 0U || iterations > 4U) return 1;
    *outMesh = ScMeshBuffer{};
    try {
        EpickMesh mesh = makeMesh<EpickMesh>(copyInput(positions, vertexCount, indices, triangleCount));
        stitchSeams(mesh);
        if (!CGAL::is_valid_polygon_mesh(mesh)) return 2;
        CGAL::Subdivision_method_3::Loop_subdivision(
            mesh, CGAL::parameters::number_of_iterations(static_cast<unsigned int>(iterations)));
        mesh.collect_garbage();
        return exportMesh(mesh, outMesh);
    } catch (...) {
        clearOutput(outMesh);
        return 3;
    }
}

namespace {

using EpickTriangle = CGAL::Triangle_3<CGAL::Epick>;
using TriIter = std::vector<EpickTriangle>::const_iterator;
using TriPrim = CGAL::AABB_triangle_primitive_3<CGAL::Epick, TriIter>;
using TriTraits = CGAL::AABB_traits_3<CGAL::Epick, TriPrim>;
using TriTree = CGAL::AABB_tree<TriTraits>;

using FacePrim = CGAL::AABB_face_graph_triangle_primitive<EpickMesh>;
using FaceTraits = CGAL::AABB_traits_3<CGAL::Epick, FacePrim>;
using FaceTree = CGAL::AABB_tree<FaceTraits>;

struct MorphOperand {
    EpickMesh mesh;
    std::vector<EpickTriangle> triangles;
    std::unique_ptr<FaceTree> faceTree;
    std::unique_ptr<CGAL::Side_of_triangle_mesh<EpickMesh, CGAL::Epick>> sideTest;
    std::unique_ptr<TriTree> triTree;
    bool isClosedManifold{false};
    CGAL::Bbox_3 bbox;
};

bool buildMorphOperand(const double* pos, std::uint64_t vCnt,
                       const std::uint32_t* idx, std::uint64_t tCnt,
                       MorphOperand& op) {
    bool builtManifold = false;
    try {
        op.mesh = makeMesh<EpickMesh>(copyInput(pos, vCnt, idx, tCnt));
        stitchSeams(op.mesh);
        builtManifold = CGAL::is_valid_polygon_mesh(op.mesh) && CGAL::is_closed(op.mesh);
    } catch (const std::invalid_argument&) {
        builtManifold = false;
    }
    if (builtManifold) {
        // Degenerate primitives violate the AABB distance query preconditions.
        for (auto f:op.mesh.faces()) {
            const auto h=op.mesh.halfedge(f);
            if (CGAL::collinear(op.mesh.point(op.mesh.source(h)),op.mesh.point(op.mesh.target(h)),
                                op.mesh.point(op.mesh.target(op.mesh.next(h))))) return false;
        }
        op.isClosedManifold = true;
        op.faceTree = std::make_unique<FaceTree>(faces(op.mesh).first, faces(op.mesh).second, op.mesh);
        op.faceTree->accelerate_distance_queries();
        op.sideTest = std::make_unique<CGAL::Side_of_triangle_mesh<EpickMesh, CGAL::Epick>>(*op.faceTree);
        op.bbox = op.faceTree->bbox();
    } else {
        op.mesh.clear();
        op.triangles.reserve(static_cast<std::size_t>(tCnt));
        for (std::uint64_t ti = 0; ti < tCnt; ++ti) {
            const std::uint32_t i0 = idx[ti * 3U + 0];
            const std::uint32_t i1 = idx[ti * 3U + 1];
            const std::uint32_t i2 = idx[ti * 3U + 2];
            if (i0 >= vCnt || i1 >= vCnt || i2 >= vCnt) continue;
            const EpickPoint p0(pos[i0 * 3U + 0], pos[i0 * 3U + 1], pos[i0 * 3U + 2]);
            const EpickPoint p1(pos[i1 * 3U + 0], pos[i1 * 3U + 1], pos[i1 * 3U + 2]);
            const EpickPoint p2(pos[i2 * 3U + 0], pos[i2 * 3U + 1], pos[i2 * 3U + 2]);
            const EpickTriangle tri(p0, p1, p2);
            if (!tri.is_degenerate()) {
                op.triangles.push_back(tri);
            }
        }
        if (op.triangles.empty()) {
            return false;
        }

        op.triTree = std::make_unique<TriTree>(op.triangles.begin(), op.triangles.end());
        op.triTree->accelerate_distance_queries();
        op.bbox = op.triTree->bbox();
    }
    return true;
}

} // namespace

extern "C" int sc_cgal_morph_mesh3(
    const double* aPositions, std::uint64_t aVertexCount,
    const std::uint32_t* aIndices, std::uint64_t aTriangleCount,
    const double* bPositions, std::uint64_t bVertexCount,
    const std::uint32_t* bIndices, std::uint64_t bTriangleCount,
    double t, double voxelEdgeLength, ScMeshBuffer* outMesh) {
    if (outMesh == nullptr || !aPositions || !aIndices || !bPositions || !bIndices ||
        aVertexCount == 0 || aTriangleCount == 0 || bVertexCount == 0 || bTriangleCount == 0 ||
        !std::isfinite(t) || !std::isfinite(voxelEdgeLength) || voxelEdgeLength < 0.0) {
        return 1;
    }
    *outMesh = ScMeshBuffer{};
    const double alpha = std::clamp(t, 0.0, 1.0);

    try {
        // Fast exact path when A and B share identical vertex count and triangle connectivity.
        const bool sameTopo =
            (aVertexCount == bVertexCount && aTriangleCount == bTriangleCount &&
             std::memcmp(aIndices, bIndices, static_cast<std::size_t>(aTriangleCount) * 3U * sizeof(std::uint32_t)) == 0);
        if (sameTopo) {
            std::vector<double> pos(static_cast<std::size_t>(aVertexCount) * 3U);
            for (std::size_t i = 0; i < pos.size(); ++i) {
                pos[i] = (1.0 - alpha) * aPositions[i] + alpha * bPositions[i];
            }
            outMesh->positions_xyz = new double[pos.size()];
            outMesh->triangle_indices = new std::uint32_t[static_cast<std::size_t>(aTriangleCount) * 3U];
            std::copy(pos.begin(), pos.end(), outMesh->positions_xyz);
            std::copy(aIndices, aIndices + static_cast<std::size_t>(aTriangleCount) * 3U, outMesh->triangle_indices);
            outMesh->vertex_count = aVertexCount;
            outMesh->triangle_count = aTriangleCount;
            return 0;
        }

        // General topology-independent SDF + Manifold LevelSet morph:
        // - Closed valid 2-manifolds use exact signed distance (+d inside, -d outside)
        // - Open shells, non-manifold meshes, or polygon soups use thickened UDF (tau - d)
        //   over a CGAL AABB_triangle_primitive_3 tree so any arbitrary mesh morphs cleanly.
        MorphOperand opA{};
        MorphOperand opB{};
        if (!buildMorphOperand(aPositions, aVertexCount, aIndices, aTriangleCount, opA) ||
            !buildMorphOperand(bPositions, bVertexCount, bIndices, bTriangleCount, opB)) {
            sc_geometry_set_last_error("CGAL", "MorphMesh3 input contains no non-degenerate triangles");
            return 2;
        }

        const auto extent=[](const CGAL::Bbox_3& b) {
            return std::max({b.xmax()-b.xmin(),b.ymax()-b.ymin(),b.zmax()-b.zmin()});
        };
        // Sample resolution and open-surface thickness depend on object size,
        // never on the empty distance between the operands.
        const double maxExtent=std::max({extent(opA.bbox),extent(opB.bbox),1e-4});
        const double edgeLen=voxelEdgeLength>0 ? voxelEdgeLength : maxExtent/42.0;
        const double openShellHalfThick=std::max(edgeLen*1.35,maxExtent*0.015);
        auto support=[&](const MorphOperand& op) {
            const auto& b=op.bbox;
            const double r=op.isClosedManifold ? 0 : openShellHalfThick;
            return CGAL::Bbox_3(b.xmin()-r,b.ymin()-r,b.zmin()-r,b.xmax()+r,b.ymax()+r,b.zmax()+r);
        };
        const auto a=support(opA), b=support(opB);
        // The SDF is non-positive outside each support. Within either box
        // the other field is at most -gap. Bound the possible positive term
        // by the inradius of the box before allocating the level-set grid.
        const double gap=std::max({0.,a.xmin()-b.xmax(),b.xmin()-a.xmax(),
            a.ymin()-b.ymax(),b.ymin()-a.ymax(),a.zmin()-b.zmax(),b.zmin()-a.zmax()});
        const auto inradius=[](const CGAL::Bbox_3& box) {
            return 0.5*std::min({box.xmax()-box.xmin(),box.ymax()-box.ymin(),box.zmax()-box.zmin()});
        };
        const bool useA=(1-alpha)*inradius(a)>alpha*gap;
        const bool useB=alpha*inradius(b)>(1-alpha)*gap;
        if (!useA && !useB) return 0;
        const auto domain=useA && useB ? a+b : (useA ? a : b);
        const double pad=edgeLen*2.5;
        manifold::Box bounds(
            manifold::vec3(domain.xmin()-pad,domain.ymin()-pad,domain.zmin()-pad),
            manifold::vec3(domain.xmax()+pad,domain.ymax()+pad,domain.zmax()+pad));

        auto evalSignedDist = [openShellHalfThick](const MorphOperand& op, const EpickPoint& q) -> double {
            if (op.isClosedManifold) {
                const double d = std::sqrt(std::max(0.0, op.faceTree->squared_distance(q)));
                const auto side = (*op.sideTest)(q);
                return (side == CGAL::ON_BOUNDED_SIDE || side == CGAL::ON_BOUNDARY) ? d : -d;
            }
            // Open / non-manifold / polygon soup: thickened volumetric shell around surface
            const double d = std::sqrt(std::max(0.0, op.triTree->squared_distance(q)));
            return openShellHalfThick - d;
        };

        manifold::Manifold morphed = manifold::Manifold::LevelSet(
            [&](manifold::vec3 p) -> double {
                const EpickPoint q(p.x, p.y, p.z);
                const double sA = evalSignedDist(opA, q);
                const double sB = evalSignedDist(opB, q);
                return (1.0 - alpha) * sA + alpha * sB;
            },
            bounds, edgeLen, 0.0, -1.0, true);

        if (morphed.Status() != manifold::Manifold::Error::NoError) return 3;
        if (morphed.IsEmpty()) return 0;
        const manifold::MeshGL64 mgl = morphed.GetMeshGL64();
        const std::size_t vCount = mgl.NumVert();
        const std::size_t tCount = mgl.NumTri();
        outMesh->positions_xyz = new double[vCount * 3U];
        outMesh->triangle_indices = new std::uint32_t[tCount * 3U];
        for (std::size_t v = 0; v < vCount; ++v) {
            outMesh->positions_xyz[v * 3U + 0] = mgl.vertProperties[v * mgl.numProp + 0];
            outMesh->positions_xyz[v * 3U + 1] = mgl.vertProperties[v * mgl.numProp + 1];
            outMesh->positions_xyz[v * 3U + 2] = mgl.vertProperties[v * mgl.numProp + 2];
        }
        for (std::size_t ti = 0; ti < tCount * 3U; ++ti) {
            outMesh->triangle_indices[ti] = static_cast<std::uint32_t>(mgl.triVerts[ti]);
        }
        outMesh->vertex_count = static_cast<std::uint64_t>(vCount);
        outMesh->triangle_count = static_cast<std::uint64_t>(tCount);
        return 0;
    } catch (...) {
        clearOutput(outMesh);
        return 4;
    }
}

extern "C" int sc_cgal_offset_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    double offset, double voxelEdgeLength, ScMeshBuffer* outMesh) {
    if (!outMesh || !positions || vertexCount < 3 || !indices || triangleCount == 0 ||
        !std::isfinite(offset)) {
        return 1;
    }
    *outMesh = ScMeshBuffer{};
    try {
        MorphOperand op{};
        if (!buildMorphOperand(positions, vertexCount, indices, triangleCount, op)) {
            return 2;
        }
        const auto bb = op.isClosedManifold ? op.faceTree->bbox() : op.triTree->bbox();
        const double maxExtent = std::max({bb.xmax() - bb.xmin(), bb.ymax() - bb.ymin(), bb.zmax() - bb.zmin(), 1e-4});
        const double edgeLen = (voxelEdgeLength > 0.0) ? voxelEdgeLength : (maxExtent / 42.0);
        const double openShellHalfThick = std::max(edgeLen * 1.35, maxExtent * 0.015);
        const double radius=op.isClosedManifold
            ? 0.5*std::min({bb.xmax()-bb.xmin(),bb.ymax()-bb.ymin(),bb.zmax()-bb.zmin()})
            : openShellHalfThick;
        if (offset<=-radius) return 0;
        const double pad=std::max(0.,offset)+edgeLen*2.5+(op.isClosedManifold ? 0 : openShellHalfThick);

        manifold::Box bounds(
            manifold::vec3(bb.xmin() - pad, bb.ymin() - pad, bb.zmin() - pad),
            manifold::vec3(bb.xmax() + pad, bb.ymax() + pad, bb.zmax() + pad));

        manifold::Manifold res = manifold::Manifold::LevelSet(
            [&](manifold::vec3 p) -> double {
                const EpickPoint q(p.x, p.y, p.z);
                if (op.isClosedManifold) {
                    const double d = std::sqrt(std::max(0.0, op.faceTree->squared_distance(q)));
                    const auto side = (*op.sideTest)(q);
                    const double s = (side == CGAL::ON_BOUNDED_SIDE || side == CGAL::ON_BOUNDARY) ? d : -d;
                    return s + offset;
                }
                const double d = std::sqrt(std::max(0.0, op.triTree->squared_distance(q)));
                return (openShellHalfThick + offset) - d;
            },
            bounds, edgeLen, 0.0, -1.0, true);

        if (res.Status() != manifold::Manifold::Error::NoError) return 3;
        if (res.IsEmpty()) return 0;
        const manifold::MeshGL64 mgl = res.GetMeshGL64();
        const std::size_t vCount = mgl.NumVert();
        const std::size_t tCount = mgl.NumTri();
        outMesh->positions_xyz = new double[vCount * 3U];
        outMesh->triangle_indices = new std::uint32_t[tCount * 3U];
        for (std::size_t v = 0; v < vCount; ++v) {
            outMesh->positions_xyz[v * 3U + 0] = mgl.vertProperties[v * mgl.numProp + 0];
            outMesh->positions_xyz[v * 3U + 1] = mgl.vertProperties[v * mgl.numProp + 1];
            outMesh->positions_xyz[v * 3U + 2] = mgl.vertProperties[v * mgl.numProp + 2];
        }
        for (std::size_t ti = 0; ti < tCount * 3U; ++ti) {
            outMesh->triangle_indices[ti] = static_cast<std::uint32_t>(mgl.triVerts[ti]);
        }
        outMesh->vertex_count = static_cast<std::uint64_t>(vCount);
        outMesh->triangle_count = static_cast<std::uint64_t>(tCount);
        return 0;
    } catch (...) {
        clearOutput(outMesh);
        return 4;
    }
}

extern "C" int sc_cgal_shell_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    double thickness, double voxelEdgeLength, ScMeshBuffer* outMesh) {
    if (!outMesh || !positions || vertexCount < 3 || !indices || triangleCount == 0 ||
        !std::isfinite(thickness) || thickness <= 0.0) {
        return 1;
    }
    *outMesh = ScMeshBuffer{};
    try {
        MorphOperand op{};
        if (!buildMorphOperand(positions, vertexCount, indices, triangleCount, op)) {
            return 2;
        }
        const auto bb = op.isClosedManifold ? op.faceTree->bbox() : op.triTree->bbox();
        const double maxExtent = std::max({bb.xmax() - bb.xmin(), bb.ymax() - bb.ymin(), bb.zmax() - bb.zmin(), 1e-4});
        const double edgeLen = (voxelEdgeLength > 0.0) ? voxelEdgeLength : (maxExtent / 44.0);
        // For a solid, extract only the eroded core. Sampling both surfaces
        // in one field can miss the whole wall when thickness < voxel size.
        // Keep the original outer boundary and subtract the core afterwards.
        manifold::Manifold outer;
        if (op.isClosedManifold) {
            if (PMP::does_self_intersect(op.mesh)) return 2;
            PMP::orient_to_bound_a_volume(op.mesh);
            if (thickness>=0.5*std::min({bb.xmax()-bb.xmin(),bb.ymax()-bb.ymin(),bb.zmax()-bb.zmin()}))
                return exportMesh(op.mesh,outMesh);
            manifold::MeshGL64 gl;
            gl.numProp=3;
            gl.vertProperties.reserve(3*op.mesh.number_of_vertices());
            gl.triVerts.reserve(3*op.mesh.number_of_faces());
            for (auto v:op.mesh.vertices()) {
                const auto& p=op.mesh.point(v);
                gl.vertProperties.insert(gl.vertProperties.end(),{p.x(),p.y(),p.z()});
            }
            for (auto f:op.mesh.faces())
                for (auto v:CGAL::vertices_around_face(op.mesh.halfedge(f),op.mesh))
                    gl.triVerts.push_back(v.idx());
            outer=manifold::Manifold(gl);
            if (outer.Status()!=manifold::Manifold::Error::NoError) return 2;
        }
        const double pad=(op.isClosedManifold ? 0 : thickness*0.5)+edgeLen*2.5;

        manifold::Box bounds(
            manifold::vec3(bb.xmin() - pad, bb.ymin() - pad, bb.zmin() - pad),
            manifold::vec3(bb.xmax() + pad, bb.ymax() + pad, bb.zmax() + pad));

        manifold::Manifold res = manifold::Manifold::LevelSet(
            [&](manifold::vec3 p) -> double {
                const EpickPoint q(p.x, p.y, p.z);
                if (op.isClosedManifold) {
                    const double d = std::sqrt(std::max(0.0, op.faceTree->squared_distance(q)));
                    const auto side = (*op.sideTest)(q);
                    const double s = (side == CGAL::ON_BOUNDED_SIDE || side == CGAL::ON_BOUNDARY) ? d : -d;
                    return s-thickness;
                }
                const double d = std::sqrt(std::max(0.0, op.triTree->squared_distance(q)));
                return (0.5 * thickness) - d;
            },
            bounds, edgeLen, 0.0, -1.0, true);

        if (res.Status()!=manifold::Manifold::Error::NoError) return 3;
        if (op.isClosedManifold) {
            if (res.IsEmpty()) return exportMesh(op.mesh,outMesh);
            res=outer-res;
        }
        if (res.Status() != manifold::Manifold::Error::NoError || res.NumTri() == 0) {
            return 3;
        }
        const manifold::MeshGL64 mgl = res.GetMeshGL64();
        const std::size_t vCount = mgl.NumVert();
        const std::size_t tCount = mgl.NumTri();
        outMesh->positions_xyz = new double[vCount * 3U];
        outMesh->triangle_indices = new std::uint32_t[tCount * 3U];
        for (std::size_t v = 0; v < vCount; ++v) {
            outMesh->positions_xyz[v * 3U + 0] = mgl.vertProperties[v * mgl.numProp + 0];
            outMesh->positions_xyz[v * 3U + 1] = mgl.vertProperties[v * mgl.numProp + 1];
            outMesh->positions_xyz[v * 3U + 2] = mgl.vertProperties[v * mgl.numProp + 2];
        }
        for (std::size_t ti = 0; ti < tCount * 3U; ++ti) {
            outMesh->triangle_indices[ti] = static_cast<std::uint32_t>(mgl.triVerts[ti]);
        }
        outMesh->vertex_count = static_cast<std::uint64_t>(vCount);
        outMesh->triangle_count = static_cast<std::uint64_t>(tCount);
        return 0;
    } catch (...) {
        clearOutput(outMesh);
        return 4;
    }
}

extern "C" int sc_cgal_closest_point_normal_mesh3(
    const double* positions, std::uint64_t vertexCount,
    const std::uint32_t* indices, std::uint64_t triangleCount,
    double px, double py, double pz,
    double* outPx, double* outPy, double* outPz,
    double* outNx, double* outNy, double* outNz) {
    if (!positions || vertexCount < 3 || !indices || triangleCount == 0 ||
        !outPx || !outPy || !outPz || !outNx || !outNy || !outNz) {
        return 1;
    }
    try {
        MorphOperand op{};
        if (!buildMorphOperand(positions, vertexCount, indices, triangleCount, op)) {
            return 2;
        }
        const EpickPoint q(px, py, pz);
        if (op.isClosedManifold && op.faceTree) {
            const auto res = op.faceTree->closest_point_and_primitive(q);
            *outPx = res.first.x();
            *outPy = res.first.y();
            *outPz = res.first.z();
            const auto n = CGAL::Polygon_mesh_processing::compute_face_normal(res.second, op.mesh);
            const double len = std::sqrt(n.squared_length());
            if (len > 1e-12) {
                *outNx = n.x() / len;
                *outNy = n.y() / len;
                *outNz = n.z() / len;
            } else {
                *outNx = 0.0; *outNy = 0.0; *outNz = 1.0;
            }
            return 0;
        }
        const auto res = op.triTree->closest_point_and_primitive(q);
        *outPx = res.first.x();
        *outPy = res.first.y();
        *outPz = res.first.z();
        const EpickTriangle& tri = *res.second;
        const auto n = CGAL::cross_product(tri[1] - tri[0], tri[2] - tri[0]);
        const double len = std::sqrt(n.squared_length());
        if (len > 1e-12) {
            *outNx = n.x() / len;
            *outNy = n.y() / len;
            *outNz = n.z() / len;
        } else {
            *outNx = 0.0; *outNy = 0.0; *outNz = 1.0;
        }
        return 0;
    } catch (...) {
        return 3;
    }
}

extern "C" int sc_cgal_platonic_mesh3(
    std::uint8_t kind, double radius,
    double cx, double cy, double cz,
    ScMeshBuffer* outMesh) {
    if (!outMesh || !std::isfinite(radius) || radius <= 0.0 ||
        !std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(cz)) {
        return 1;
    }
    *outMesh = ScMeshBuffer{};
    try {
        EpickMesh sm;
        const double r = radius;
        if (kind == 0) {
            // Tetrahedron
            const double s = r / std::sqrt(3.0);
            CGAL::make_tetrahedron(
                EpickPoint(cx + s, cy + s, cz + s),
                EpickPoint(cx - s, cy - s, cz + s),
                EpickPoint(cx - s, cy + s, cz - s),
                EpickPoint(cx + s, cy - s, cz - s), sm);
        } else if (kind == 1) {
            // Hexahedron (Cube) via CGAL::Bbox_3 overload (guarantees exact CGAL vertex ordering)
            const double s = r / std::sqrt(3.0);
            CGAL::make_hexahedron(
                CGAL::Bbox_3(cx - s, cy - s, cz - s, cx + s, cy + s, cz + s), sm);
        } else if (kind == 2) {
            // Octahedron via CGAL::make_regular_prism? No, clean 6-vertex octahedron via Surface_mesh
            const auto v0 = sm.add_vertex(EpickPoint(cx + r, cy, cz));
            const auto v1 = sm.add_vertex(EpickPoint(cx - r, cy, cz));
            const auto v2 = sm.add_vertex(EpickPoint(cx, cy + r, cz));
            const auto v3 = sm.add_vertex(EpickPoint(cx, cy - r, cz));
            const auto v4 = sm.add_vertex(EpickPoint(cx, cy, cz + r));
            const auto v5 = sm.add_vertex(EpickPoint(cx, cy, cz - r));
            sm.add_face(v0, v2, v4); sm.add_face(v2, v1, v4);
            sm.add_face(v1, v3, v4); sm.add_face(v3, v0, v4);
            sm.add_face(v2, v0, v5); sm.add_face(v1, v2, v5);
            sm.add_face(v3, v1, v5); sm.add_face(v0, v3, v5);
        } else if (kind == 3) {
            // Dodecahedron (12 pentagonal faces -> triangulated by CGAL PMP)
            const double phi = 0.5 * (1.0 + std::sqrt(5.0));
            const double invPhi = 1.0 / phi;
            const double s = r / std::sqrt(3.0);
            const std::array<std::array<double, 3>, 20> raw{{
                {-1,-1,-1}, {1,-1,-1}, {1,1,-1}, {-1,1,-1},
                {-1,-1, 1}, {1,-1, 1}, {1,1, 1}, {-1,1, 1},
                {0,-invPhi,-phi}, {0,invPhi,-phi}, {0,-invPhi,phi}, {0,invPhi,phi},
                {-invPhi,-phi,0}, {invPhi,-phi,0}, {invPhi,phi,0}, {-invPhi,phi,0},
                {-phi,0,-invPhi}, {-phi,0,invPhi}, {phi,0,invPhi}, {phi,0,-invPhi}
            }};
            std::vector<EpickMesh::Vertex_index> v(20);
            for (std::size_t i = 0; i < 20; ++i) {
                v[i] = sm.add_vertex(EpickPoint(cx + raw[i][0] * s, cy + raw[i][1] * s, cz + raw[i][2] * s));
            }
            const std::array<std::array<int, 5>, 12> faces{{
                {0, 8, 9, 3, 16}, {0, 16, 17, 4, 12}, {0, 12, 13, 1, 8},
                {1, 13, 5, 18, 19}, {1, 19, 2, 9, 8}, {2, 19, 18, 6, 14},
                {2, 14, 15, 3, 9}, {3, 15, 7, 17, 16}, {4, 17, 7, 11, 10},
                {4, 10, 5, 13, 12}, {5, 10, 11, 6, 18}, {6, 11, 7, 15, 14}
            }};
            for (const auto& f : faces) {
                const std::array<EpickMesh::Vertex_index, 5> poly{
                    v[static_cast<std::size_t>(f[0])], v[static_cast<std::size_t>(f[1])],
                    v[static_cast<std::size_t>(f[2])], v[static_cast<std::size_t>(f[3])],
                    v[static_cast<std::size_t>(f[4])]};
                sm.add_face(poly);
            }
            CGAL::Polygon_mesh_processing::orient(sm);
        } else if (kind == 4) {
            // Icosahedron via CGAL::make_icosahedron
            CGAL::make_icosahedron(sm, EpickPoint(cx, cy, cz), r);
        } else {
            return 2;
        }
        CGAL::Polygon_mesh_processing::triangulate_faces(sm);
        if (CGAL::is_closed(sm)) {
            CGAL::Polygon_mesh_processing::orient_to_bound_a_volume(sm);
        }
        sm.collect_garbage();
        return exportMesh(sm, outMesh);
    } catch (...) {
        clearOutput(outMesh);
        return 3;
    }
}

namespace {

double computeBboxDiag(const std::vector<EpickPoint>& pts) {
    if (pts.empty()) return 1.0;
    const auto bb = CGAL::bbox_3(pts.begin(), pts.end());
    const double dx = bb.xmax() - bb.xmin();
    const double dy = bb.ymax() - bb.ymin();
    const double dz = bb.zmax() - bb.zmin();
    const double diag = std::sqrt(dx * dx + dy * dy + dz * dz);
    return (diag > 1e-9) ? diag : 1.0;
}

EpickMesh makeCleanEpickMesh(const MeshInput& input) {
    try {
        EpickMesh sm = makeMesh<EpickMesh>(input);
        if (!CGAL::is_triangle_mesh(sm)) PMP::triangulate_faces(sm);
        return sm;
    } catch (...) {
        std::vector<EpickPoint> pts;
        pts.reserve(input.positions.size() / 3);
        for (std::size_t i = 0; i < input.positions.size(); i += 3) {
            pts.emplace_back(input.positions[i], input.positions[i + 1], input.positions[i + 2]);
        }
        std::vector<std::array<std::size_t, 3>> faces;
        faces.reserve(input.indices.size() / 3);
        for (std::size_t i = 0; i < input.indices.size(); i += 3) {
            faces.push_back({input.indices[i], input.indices[i + 1], input.indices[i + 2]});
        }
        PMP::repair_polygon_soup(pts, faces);
        PMP::orient_polygon_soup(pts, faces);
        EpickMesh sm;
        PMP::polygon_soup_to_polygon_mesh(pts, faces, sm);
        if (!CGAL::is_triangle_mesh(sm)) PMP::triangulate_faces(sm);
        return sm;
    }
}

} // namespace

extern "C" int sc_cgal_alpha_wrap_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double relative_alpha, double relative_offset,
    ScMeshBuffer* out_mesh) {
    clearOutput(out_mesh);
    if (out_mesh == nullptr || vertex_count == 0 || triangle_count == 0 ||
        !std::isfinite(relative_alpha) || !std::isfinite(relative_offset) ||
        !(relative_alpha > 0.0) || !(relative_offset > 0.0)) return 1;
    try {
        const auto input = copyInput(positions_xyz, vertex_count, triangle_indices, triangle_count);
        std::vector<EpickPoint> pts;
        pts.reserve(input.positions.size() / 3);
        for (std::size_t i = 0; i < input.positions.size(); i += 3) {
            pts.emplace_back(input.positions[i], input.positions[i + 1], input.positions[i + 2]);
        }
        std::vector<std::array<std::size_t, 3>> faces;
        faces.reserve(input.indices.size() / 3);
        for (std::size_t i = 0; i < input.indices.size(); i += 3) {
            faces.push_back({input.indices[i], input.indices[i + 1], input.indices[i + 2]});
        }
        const double diag = computeBboxDiag(pts);
        const double alpha = diag / std::max(relative_alpha, 1.0);
        const double offset = diag / std::max(relative_offset, 2.0);
        EpickMesh wrap;
        CGAL::alpha_wrap_3(pts, faces, alpha, offset, wrap);
        if (wrap.is_empty()) return 3;
        return exportMesh(wrap, out_mesh);
    } catch (...) {
        clearOutput(out_mesh);
        return 3;
    }
}

extern "C" int sc_cgal_alpha_wrap_points3(
    const double* points_xyz, std::uint64_t point_count,
    double relative_alpha, double relative_offset,
    ScMeshBuffer* out_mesh) {
    clearOutput(out_mesh);
    if (out_mesh == nullptr || points_xyz == nullptr || point_count < 4) return 1;
    try {
        std::vector<EpickPoint> pts;
        pts.reserve(static_cast<std::size_t>(point_count));
        for (std::uint64_t i = 0; i < point_count; ++i) {
            const double x = points_xyz[i * 3 + 0];
            const double y = points_xyz[i * 3 + 1];
            const double z = points_xyz[i * 3 + 2];
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return 1;
            pts.emplace_back(x, y, z);
        }
        const double diag = computeBboxDiag(pts);
        const double alpha = diag / std::max(relative_alpha, 1.0);
        const double offset = diag / std::max(relative_offset, 2.0);
        EpickMesh wrap;
        CGAL::alpha_wrap_3(pts, alpha, offset, wrap);
        if (wrap.is_empty()) return 3;
        return exportMesh(wrap, out_mesh);
    } catch (...) {
        clearOutput(out_mesh);
        return 3;
    }
}

extern "C" int sc_cgal_advancing_front_points3(
    const double* points_xyz, std::uint64_t point_count,
    double radius_ratio_bound, double beta,
    ScMeshBuffer* out_mesh) {
    clearOutput(out_mesh);
    if (out_mesh == nullptr || points_xyz == nullptr || point_count < 3) return 1;
    try {
        std::vector<EpickPoint> pts;
        pts.reserve(static_cast<std::size_t>(point_count));
        for (std::uint64_t i = 0; i < point_count; ++i) {
            const double x = points_xyz[i * 3 + 0];
            const double y = points_xyz[i * 3 + 1];
            const double z = points_xyz[i * 3 + 2];
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) return 1;
            pts.emplace_back(x, y, z);
        }
        std::vector<std::array<std::size_t, 3>> facets;
        CGAL::advancing_front_surface_reconstruction(
            pts.begin(), pts.end(), std::back_inserter(facets),
            std::max(radius_ratio_bound, 1.0), std::clamp(beta, 0.05, 1.5));
        if (facets.empty()) return 3;
        PMP::repair_polygon_soup(pts, facets);
        PMP::orient_polygon_soup(pts, facets);
        EpickMesh sm;
        PMP::polygon_soup_to_polygon_mesh(pts, facets, sm);
        if (sm.is_empty()) return 3;
        if (!CGAL::is_triangle_mesh(sm)) PMP::triangulate_faces(sm);
        return exportMesh(sm, out_mesh);
    } catch (...) {
        clearOutput(out_mesh);
        return 3;
    }
}

extern "C" int sc_cgal_clip_plane_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double ox, double oy, double oz,
    double nx, double ny, double nz,
    std::uint8_t close_clip,
    ScMeshBuffer* out_mesh) {
    clearOutput(out_mesh);
    if (out_mesh == nullptr || vertex_count == 0 || triangle_count == 0 ||
        !std::isfinite(ox) || !std::isfinite(oy) || !std::isfinite(oz) ||
        !std::isfinite(nx) || !std::isfinite(ny) || !std::isfinite(nz)) return 1;
    const double nlen = std::sqrt(nx * nx + ny * ny + nz * nz);
    if (!(nlen > 1e-12)) return 1;
    try {
        const auto input = copyInput(positions_xyz, vertex_count, triangle_indices, triangle_count);
        Mesh sm = makeMesh<Mesh>(input);
        stitchSeams(sm);
        if (PMP::does_self_intersect(sm)) return 2;
        const Kernel::Plane_3 plane(
            Point(ox, oy, oz),
            Kernel::Vector_3(nx / nlen, ny / nlen, nz / nlen));
        const bool ok = PMP::clip(
            sm, plane,
            CGAL::parameters::clip_volume(close_clip != 0U)
                .use_compact_clipper(true));
        if (!ok) return 3;
        if (sm.number_of_faces()==0) return 0;
        sm.collect_garbage();
        if (!CGAL::is_triangle_mesh(sm)) PMP::triangulate_faces(sm);
        if (close_clip != 0U && CGAL::is_closed(sm)) {
            PMP::orient_to_bound_a_volume(sm);
        }
        return exportMesh(sm, out_mesh);
    } catch (...) {
        clearOutput(out_mesh);
        return 3;
    }
}

extern "C" int sc_cgal_clip_mesh_by_mesh3(
    const double* a_positions_xyz, std::uint64_t a_vertex_count,
    const std::uint32_t* a_triangle_indices, std::uint64_t a_triangle_count,
    const double* b_positions_xyz, std::uint64_t b_vertex_count,
    const std::uint32_t* b_triangle_indices, std::uint64_t b_triangle_count,
    std::uint8_t close_clip,
    ScMeshBuffer* out_mesh) {
    clearOutput(out_mesh);
    if (out_mesh == nullptr || a_vertex_count == 0 || a_triangle_count == 0 ||
        b_vertex_count == 0 || b_triangle_count == 0) return 1;
    try {
        const auto inA = copyInput(a_positions_xyz, a_vertex_count, a_triangle_indices, a_triangle_count);
        const auto inB = copyInput(b_positions_xyz, b_vertex_count, b_triangle_indices, b_triangle_count);
        Mesh smA = makeMesh<Mesh>(inA);
        Mesh smB = makeMesh<Mesh>(inB);
        stitchSeams(smA);
        stitchSeams(smB);
        if (!CGAL::is_closed(smB) || PMP::does_self_intersect(smA) ||
            PMP::does_self_intersect(smB)) return 2;
        const bool ok = PMP::clip(
            smA, smB,
            CGAL::parameters::clip_volume(close_clip != 0U));
        if (!ok) return 3;
        if (smA.number_of_faces()==0) return 0;
        smA.collect_garbage();
        if (!CGAL::is_triangle_mesh(smA)) PMP::triangulate_faces(smA);
        if (close_clip != 0U && CGAL::is_closed(smA)) {
            PMP::orient_to_bound_a_volume(smA);
        }
        return exportMesh(smA, out_mesh);
    } catch (...) {
        clearOutput(out_mesh);
        return 3;
    }
}

extern "C" int sc_cgal_orient_outward_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh) {
    clearOutput(out_mesh);
    if (out_mesh == nullptr || vertex_count == 0 || triangle_count == 0) return 1;
    try {
        const auto input = copyInput(positions_xyz, vertex_count, triangle_indices, triangle_count);
        EpickMesh sm = makeCleanEpickMesh(input);
        stitchSeams(sm);
        if (!CGAL::is_valid_polygon_mesh(sm) || !CGAL::is_closed(sm)) return 2;
        PMP::orient_to_bound_a_volume(sm);
        sm.collect_garbage();
        return exportMesh(sm, out_mesh);
    } catch (...) {
        clearOutput(out_mesh);
        return 3;
    }
}

extern "C" int sc_cgal_tangential_relax_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t iterations,
    ScMeshBuffer* out_mesh) {
    clearOutput(out_mesh);
    if (out_mesh == nullptr || vertex_count == 0 || triangle_count == 0) return 1;
    try {
        const auto input = copyInput(positions_xyz, vertex_count, triangle_indices, triangle_count);
        EpickMesh sm = makeCleanEpickMesh(input);
        stitchSeams(sm);
        PMP::tangential_relaxation(
            sm, CGAL::parameters::number_of_iterations(std::max<std::uint32_t>(1U, iterations)));
        return exportMesh(sm, out_mesh);
    } catch (...) {
        clearOutput(out_mesh);
        return 3;
    }
}

extern "C" int sc_cgal_optimal_bounding_box_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshBuffer* out_mesh) {
    clearOutput(out_mesh);
    if (out_mesh == nullptr || vertex_count < 4 || triangle_count == 0) return 1;
    try {
        const auto input = copyInput(positions_xyz, vertex_count, triangle_indices, triangle_count);
        EpickMesh sm = makeCleanEpickMesh(input);
        EpickMesh obb;
        CGAL::oriented_bounding_box(sm, obb, CGAL::parameters::use_convex_hull(true));
        if (obb.is_empty()) return 3;
        if (!CGAL::is_triangle_mesh(obb)) PMP::triangulate_faces(obb);
        return exportMesh(obb, out_mesh);
    } catch (...) {
        clearOutput(out_mesh);
        return 3;
    }
}

extern "C" int sc_cgal_signed_distance_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double px, double py, double pz,
    std::uint8_t* out_inside, double* out_signed_distance) {
    if (vertex_count == 0 || triangle_count == 0 ||
        !std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) return 1;
    try {
        const auto input = copyInput(positions_xyz, vertex_count, triangle_indices, triangle_count);
        EpickMesh sm = makeCleanEpickMesh(input);
        stitchSeams(sm);
        using Primitive = CGAL::AABB_face_graph_triangle_primitive<EpickMesh>;
        using Traits = CGAL::AABB_traits_3<EpickKernel, Primitive>;
        using Tree = CGAL::AABB_tree<Traits>;
        Tree tree(faces(sm).first, faces(sm).second, sm);
        tree.accelerate_distance_queries();
        const EpickPoint q(px, py, pz);
        const double dist = std::sqrt(CGAL::to_double(tree.squared_distance(q)));
        bool inside = false;
        if (CGAL::is_closed(sm)) {
            CGAL::Side_of_triangle_mesh<EpickMesh, EpickKernel> side(tree);
            const auto res = side(q);
            inside = (res == CGAL::ON_BOUNDED_SIDE || res == CGAL::ON_BOUNDARY);
        }
        if (out_inside != nullptr) *out_inside = inside ? 1U : 0U;
        if (out_signed_distance != nullptr) *out_signed_distance = inside ? -dist : dist;
        return 0;
    } catch (...) {
        return 3;
    }
}

extern "C" int sc_cgal_hausdorff_distance_mesh3(
    const double* a_positions_xyz, std::uint64_t a_vertex_count,
    const std::uint32_t* a_triangle_indices, std::uint64_t a_triangle_count,
    const double* b_positions_xyz, std::uint64_t b_vertex_count,
    const std::uint32_t* b_triangle_indices, std::uint64_t b_triangle_count,
    double* out_distance) {
    if (out_distance == nullptr || a_vertex_count == 0 || a_triangle_count == 0 ||
        b_vertex_count == 0 || b_triangle_count == 0) return 1;
    try {
        const auto inA = copyInput(a_positions_xyz, a_vertex_count, a_triangle_indices, a_triangle_count);
        const auto inB = copyInput(b_positions_xyz, b_vertex_count, b_triangle_indices, b_triangle_count);
        EpickMesh smA = makeCleanEpickMesh(inA);
        EpickMesh smB = makeCleanEpickMesh(inB);
        *out_distance = PMP::approximate_symmetric_Hausdorff_distance<CGAL::Sequential_tag>(
            smA, smB, CGAL::parameters::number_of_points_per_area_unit(400.0));
        return 0;
    } catch (...) {
        return 3;
    }
}

extern "C" int sc_cgal_geodesic_distances_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    double sx, double sy, double sz,
    float* out_distances) {
    if (out_distances == nullptr || vertex_count == 0 || triangle_count == 0 ||
        !std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(sz)) return 1;
    try {
        const auto input = copyInput(positions_xyz, vertex_count, triangle_indices, triangle_count);
        EpickMesh sm = makeMesh<EpickMesh>(input);
        auto vdist = sm.add_property_map<EpickMesh::Vertex_index, double>("v:dist", 0.0).first;
        // Pick the vertex closest to (sx, sy, sz) as the heat source.
        EpickMesh::Vertex_index bestV = *sm.vertices_begin();
        double bestD2 = std::numeric_limits<double>::max();
        for (const auto vh : sm.vertices()) {
            const auto& p = sm.point(vh);
            const double dx = p.x() - sx;
            const double dy = p.y() - sy;
            const double dz = p.z() - sz;
            const double d2 = dx * dx + dy * dy + dz * dz;
            if (d2 < bestD2) {
                bestD2 = d2;
                bestV = vh;
            }
        }
        CGAL::Heat_method_3::estimate_geodesic_distances(sm, vdist, bestV);
        for (std::uint64_t i = 0; i < vertex_count; ++i) {
            const auto vh = EpickMesh::Vertex_index(static_cast<std::uint32_t>(i));
            const double d = get(vdist, vh);
            out_distances[i] = std::isfinite(d) ? static_cast<float>(std::max(0.0, d)) : 0.0f;
        }
        return 0;
    } catch (...) {
        return 3;
    }
}

extern "C" int sc_cgal_sdf_segmentation_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    std::uint32_t clusters, double smoothing_lambda,
    float* out_vertex_segments, std::uint32_t* out_num_segments) {
    if (out_vertex_segments == nullptr || vertex_count == 0 || triangle_count == 0) return 1;
    try {
        const auto input = copyInput(positions_xyz, vertex_count, triangle_indices, triangle_count);
        EpickMesh sm = makeMesh<EpickMesh>(input);
        auto sdfMap = sm.add_property_map<EpickMesh::Face_index, double>("f:sdf", 0.0).first;
        auto segMap = sm.add_property_map<EpickMesh::Face_index, std::size_t>("f:seg", 0U).first;
        CGAL::sdf_values(sm, sdfMap);
        const std::size_t nSegs = CGAL::segmentation_from_sdf_values(
            sm, sdfMap, segMap,
            static_cast<std::size_t>(std::max<std::uint32_t>(1U, clusters)),
            std::max(0.0, smoothing_lambda));
        if (out_num_segments != nullptr) *out_num_segments = static_cast<std::uint32_t>(nSegs);
        // Project face segment IDs onto incident vertices (lowest incident face ID for determinism).
        std::vector<std::uint32_t> vSeg(static_cast<std::size_t>(vertex_count), std::numeric_limits<std::uint32_t>::max());
        for (const auto fh : sm.faces()) {
            const auto sid = static_cast<std::uint32_t>(get(segMap, fh));
            for (const auto vh : CGAL::vertices_around_face(sm.halfedge(fh), sm)) {
                const auto idx = static_cast<std::size_t>(vh.idx());
                if (idx < vSeg.size() && sid < vSeg[idx]) vSeg[idx] = sid;
            }
        }
        for (std::size_t i = 0; i < vSeg.size(); ++i) {
            out_vertex_segments[i] = (vSeg[i] == std::numeric_limits<std::uint32_t>::max())
                ? 0.0f : static_cast<float>(vSeg[i]);
        }
        return 0;
    } catch (...) {
        return 3;
    }
}

extern "C" int sc_cgal_split_components_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScMeshListBuffer* out_list) {
    if (out_list == nullptr) return 1;
    out_list->meshes = nullptr;
    out_list->count = 0;
    if (vertex_count == 0 || triangle_count == 0) return 0;
    try {
        const auto input = copyInput(positions_xyz, vertex_count, triangle_indices, triangle_count);
        EpickMesh sm = makeCleanEpickMesh(input);
        stitchSeams(sm);
        std::vector<EpickMesh> parts;
        PMP::split_connected_components(sm, parts);
        if (parts.empty()) return 0;
        out_list->meshes = new (std::nothrow) ScMeshBuffer[parts.size()]();
        if (out_list->meshes == nullptr) return 3;
        out_list->count = static_cast<std::uint64_t>(parts.size());
        for (std::size_t i = 0; i < parts.size(); ++i) {
            if (exportMesh(parts[i], &out_list->meshes[i]) != 0) {
                sc_cgal_release_mesh_list(out_list);
                return 3;
            }
        }
        return 0;
    } catch (...) {
        sc_cgal_release_mesh_list(out_list);
        return 3;
    }
}

extern "C" void sc_cgal_release_mesh_list(ScMeshListBuffer* list) {
    if (list == nullptr) return;
    if (list->meshes != nullptr) {
        for (std::uint64_t i = 0; i < list->count; ++i) {
            sc_cgal_epeck_release_mesh(&list->meshes[i]);
        }
        delete[] list->meshes;
    }
    list->meshes = nullptr;
    list->count = 0;
}

extern "C" int sc_cgal_extract_skeleton_mesh3(
    const double* positions_xyz, std::uint64_t vertex_count,
    const std::uint32_t* triangle_indices, std::uint64_t triangle_count,
    ScPolylineListBuffer* out_polylines) {
    if (out_polylines == nullptr) return 1;
    out_polylines->points_xyz = nullptr;
    out_polylines->polyline_offsets = nullptr;
    out_polylines->polyline_count = 0;
    if (vertex_count == 0 || triangle_count == 0) return 1;
    try {
        const auto input = copyInput(positions_xyz, vertex_count, triangle_indices, triangle_count);
        EpickMesh sm = makeCleanEpickMesh(input);
        if (!CGAL::is_closed(sm)) return 2;
        using Skeletonization = CGAL::Mean_curvature_flow_skeletonization<EpickMesh>;
        using Skeleton = Skeletonization::Skeleton;
        Skeleton skeleton;
        CGAL::extract_mean_curvature_flow_skeleton(sm, skeleton);

        struct PolylineCollector {
            const Skeleton& skel;
            std::vector<std::vector<EpickPoint>> polylines;
            void start_new_polyline() { polylines.emplace_back(); }
            void add_node(Skeleton::vertex_descriptor v) { polylines.back().push_back(skel[v].point); }
            void end_polyline() {}
        };
        PolylineCollector collector{skeleton, {}};
        CGAL::split_graph_into_polylines(skeleton, collector);

        std::size_t totalPts = 0;
        std::size_t validLines = 0;
        for (const auto& pl : collector.polylines) {
            if (pl.size() >= 2U) {
                totalPts += pl.size();
                ++validLines;
            }
        }
        if (validLines == 0U) return 0;
        out_polylines->points_xyz = new (std::nothrow) double[totalPts * 3U];
        out_polylines->polyline_offsets = new (std::nothrow) std::uint64_t[validLines + 1U];
        if (out_polylines->points_xyz == nullptr || out_polylines->polyline_offsets == nullptr) {
            sc_cgal_release_polyline_list(out_polylines);
            return 3;
        }
        out_polylines->polyline_count = static_cast<std::uint64_t>(validLines);
        std::size_t ptCursor = 0;
        std::size_t lineIdx = 0;
        out_polylines->polyline_offsets[0] = 0;
        for (const auto& pl : collector.polylines) {
            if (pl.size() < 2U) continue;
            for (const auto& p : pl) {
                out_polylines->points_xyz[ptCursor * 3U + 0] = p.x();
                out_polylines->points_xyz[ptCursor * 3U + 1] = p.y();
                out_polylines->points_xyz[ptCursor * 3U + 2] = p.z();
                ++ptCursor;
            }
            out_polylines->polyline_offsets[++lineIdx] = static_cast<std::uint64_t>(ptCursor);
        }
        return 0;
    } catch (...) {
        sc_cgal_release_polyline_list(out_polylines);
        return 3;
    }
}

extern "C" void sc_cgal_release_polyline_list(ScPolylineListBuffer* list) {
    if (list == nullptr) return;
    delete[] list->points_xyz;
    delete[] list->polyline_offsets;
    list->points_xyz = nullptr;
    list->polyline_offsets = nullptr;
    list->polyline_count = 0;
}
