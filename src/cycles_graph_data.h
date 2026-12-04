#pragma once

#include <array>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

namespace stucanvas::cycles_graph {

// The 12-float alternative is a 3x4 affine transform in row-major order.
using Value = std::variant<bool, std::int32_t, std::uint32_t, std::uint64_t, float,
    std::array<float, 2>, std::array<float, 3>, std::array<float, 12>, std::string,
    std::vector<float>, std::vector<std::array<float, 3>>>;

struct Input {
    std::string socket{};
    Value value{0.0f};
    bool operator==(const Input&) const = default;
};

struct Node {
    std::string type{};
    std::vector<Input> inputs{};
    std::uint32_t textureId{0};
    bool operator==(const Node&) const = default;
};

struct Link {
    std::uint32_t fromNode{0};
    std::string output{};
    std::uint32_t toNode{0};
    std::string input{};
    bool operator==(const Link&) const = default;
};

struct Graph {
    static constexpr std::uint32_t outputNode = 0;
    std::vector<Node> nodes{};
    std::vector<Link> links{};
    bool operator==(const Graph&) const = default;

    [[nodiscard]] std::uint32_t addNode(Node node) {
        if (nodes.size() == std::numeric_limits<std::uint32_t>::max()) {
            throw std::length_error("Cycles shader graph: node ID overflow");
        }
        nodes.push_back(std::move(node));
        return static_cast<std::uint32_t>(nodes.size());
    }

    void setInput(std::uint32_t node, std::string socket, Value value) {
        if (node == outputNode || node > nodes.size()) throw std::out_of_range("Cycles shader graph: invalid node ID");
        auto& inputs = nodes[node - 1U].inputs;
        for (auto& input : inputs) {
            if (input.socket == socket) {
                input.value = std::move(value);
                return;
            }
        }
        inputs.push_back(Input{.socket = std::move(socket), .value = std::move(value)});
    }

    void connect(Link link) { links.push_back(std::move(link)); }
};

} // namespace stucanvas::cycles_graph
