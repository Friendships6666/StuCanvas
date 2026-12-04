#include "../src/cycles_graph_wire.h"

#include <iostream>

namespace {
using namespace stucanvas::cycles_graph;

void require(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

void expectInvalid(auto&& operation) {
    try {
        operation();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error("invalid graph accepted");
}

void run() {
    // The wire test exercises every value alternative independently of Cycles node schemas.
    Graph graph;
    const auto texture = graph.addNode({.type = "image_texture", .inputs = {
        {.socket = "bool", .value = true}, {.socket = "int", .value = std::int32_t{-42}},
        {.socket = "uint", .value = std::uint32_t{42}}, {.socket = "u64", .value = std::uint64_t{1} << 40U},
        {.socket = "float", .value = 0.25f}, {.socket = "point2", .value = std::array{1.0f, -2.0f}},
        {.socket = "vector", .value = std::array{1.0f, -2.0f, 3.0f}},
        {.socket = "transform", .value = std::array<float, 12>{1, 0, 0, 2, 0, 1, 0, 3, 0, 0, 1, 4}},
        {.socket = "text", .value = std::string("A<&\"\nB")},
        {.socket = "curve", .value = std::vector<float>{0.0f, 0.25f, 1.0f}},
        {.socket = "ramp", .value = std::vector{std::array{1.0f, 0.0f, 0.0f}, std::array{0.0f, 0.0f, 1.0f}}},
    }, .textureId = 700U});
    const auto surface = graph.addNode({.type = "emission"});
    graph.connect({.fromNode = texture, .output = "Color", .toNode = surface, .input = "Color"});
    graph.connect({.fromNode = surface, .output = "Emission", .input = "Surface"});
    const auto bytes = encode(graph);
    require(decode(bytes) == graph, "typed graph round trip changed data");

    auto remapped = decode(encode(graph, [](std::uint32_t id) {
        require(id == 700U, "unexpected texture ID");
        return 2U;
    }));
    require(remapped.nodes[texture - 1U].textureId == 2U && remapped.nodes[surface - 1U].textureId == 0U,
        "texture remapping changed an unbound node or failed to bind a texture");

    for (std::size_t size = 0; size < bytes.size(); ++size) {
        expectInvalid([&] { static_cast<void>(decode(std::string_view(bytes).substr(0, size))); });
    }
    expectInvalid([&] { static_cast<void>(decode(bytes + 'x')); });
    graph.setInput(texture, "float", std::numeric_limits<float>::infinity());
    expectInvalid([&] { static_cast<void>(encode(graph)); });
}
} // namespace

int main() {
    try {
        run();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
