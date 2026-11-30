#include "geometry_cgal_ops.h"

#include <CGAL/Exact_predicates_exact_constructions_kernel.h>
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/IO/OBJ.h>
#include <CGAL/IO/OFF.h>
#include <CGAL/IO/PLY.h>
#include <CGAL/IO/STL.h>
#include <CGAL/Polygon_mesh_processing/angle_and_area_smoothing.h>
#include <CGAL/Polygon_mesh_processing/connected_components.h>
#include <CGAL/Polygon_mesh_processing/corefinement.h>
#include <CGAL/Polygon_mesh_processing/measure.h>
#include <CGAL/Polygon_mesh_processing/orient_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/orientation.h>
#include <CGAL/Polygon_mesh_processing/polygon_soup_to_polygon_mesh.h>
#include <CGAL/Polygon_mesh_processing/remesh.h>
#include <CGAL/Polygon_mesh_processing/repair.h>
#include <CGAL/Polygon_mesh_processing/repair_polygon_soup.h>
#include <CGAL/Polygon_mesh_processing/self_intersections.h>
#include <CGAL/Polygon_mesh_processing/stitch_borders.h>
#include <CGAL/Polygon_mesh_processing/triangulate_hole.h>
#include <CGAL/Surface_mesh.h>
#include <CGAL/Surface_mesh_simplification/Policies/Edge_collapse/Edge_count_ratio_stop_predicate.h>
#include <CGAL/Surface_mesh_simplification/edge_collapse.h>
#include <CGAL/boost/graph/helpers.h>

#include <algorithm>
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

template <class MeshT>
int exportMesh(const MeshT& mesh, ScMeshBuffer* out) {
    if (out == nullptr) return 1;
    const auto vertexCount = static_cast<std::uint64_t>(num_vertices(mesh));
    const auto triangleCount = static_cast<std::uint64_t>(num_faces(mesh));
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
        const EpickMesh mesh = makeMesh<EpickMesh>(copyInput(positions, vertexCount, indices, triangleCount));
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

extern "C" void sc_cgal_epeck_release_mesh(ScMeshBuffer* mesh) {
    clearOutput(mesh);
}
