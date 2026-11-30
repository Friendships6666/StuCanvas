#pragma once

#include <cstdint>

extern "C" {

struct ScMeshBuffer {
    double* positions_xyz;
    std::uint32_t* triangle_indices;
    std::uint64_t vertex_count;
    std::uint64_t triangle_count;
};

}
