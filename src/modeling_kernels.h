#pragma once

#include <cstdint>

extern "C" {

struct ScMeshBuffer {
    double* positions_xyz;
    std::uint32_t* triangle_indices;
    std::uint64_t vertex_count;
    std::uint64_t triangle_count;
};

struct ScPointListBuffer {
    double* coords;
    std::uint64_t count;
};

struct ScTetMeshBuffer {
    double* node_positions_xyz;
    std::uint32_t* tet_indices;
    std::uint32_t* surface_tri_indices;
    std::uint64_t node_count;
    std::uint64_t tet_count;
    std::uint64_t surface_tri_count;
};

int sc_cgal_tetmesh_from_surface(const double* positions_xyz,
                                 std::uint64_t vertex_count,
                                 const std::uint32_t* triangle_indices,
                                 std::uint64_t triangle_count,
                                 double cell_size_meters,
                                 double facet_size_meters,
                                 ScTetMeshBuffer* out_tet);
void sc_cgal_release_tetmesh(ScTetMeshBuffer* tet);

void sc_geometry_set_last_error(const char* backend, const char* detail);
const char* sc_geometry_last_error();

}
