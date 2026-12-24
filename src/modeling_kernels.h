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

void sc_geometry_set_last_error(const char* backend, const char* detail);
const char* sc_geometry_last_error();

}
