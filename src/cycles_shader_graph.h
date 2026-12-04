#pragma once

#include "cycles_graph_data.h"
#include "scene/shader_graph.h"
#include "scene/shader_nodes.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

namespace stucanvas::cycles_ipc {
namespace native_shader_detail {

[[noreturn]] inline void fail(std::string message) {
    throw std::invalid_argument("Cycles native shader: " + std::move(message));
}

// Review resource-bearing or renderer-internal nodes before making them available here.
inline bool supportedType(std::string_view name) noexcept {
    constexpr std::string_view types[]{
        "sky_texture", "gradient_texture", "noise_texture", "gabor_texture", "voronoi_texture",
        "white_noise_texture", "wave_texture", "magic_texture", "checker_texture", "brick_texture",
        "normal", "mapping", "rgb_to_bw", "metallic_bsdf", "glossy_bsdf", "glass_bsdf",
        "refraction_bsdf", "toon_bsdf", "sheen_bsdf", "diffuse_bsdf", "principled_bsdf",
        "translucent_bsdf", "transparent_bsdf", "ray_portal_bsdf", "subsurface_scattering",
        "emission", "background_shader", "holdout", "ambient_occlusion", "absorption_volume",
        "scatter_volume", "volume_coefficients", "principled_volume", "principled_hair_bsdf",
        "hair_bsdf", "geometry", "texture_coordinate", "uvmap", "light_path", "light_falloff",
        "object_info", "particle_info", "hair_info", "point_info", "volume_info", "vertex_color",
        "value", "color", "add_closure", "mix_closure", "invert", "mix", "mix_color", "mix_float",
        "mix_vector", "mix_vector_non_uniform", "combine_color", "combine_xyz", "gamma",
        "brightness_contrast", "separate_color", "separate_xyz", "get_vector_component", "hsv",
        "attribute", "camera_info", "fresnel", "layer_weight", "wireframe", "wavelength", "blackbody",
        "map_range", "vector_map_range", "clamp", "math", "boolean_math", "integer_math", "vector_math",
        "vector_rotate", "vector_transform", "bump", "rgb_curves", "vector_curves", "float_curve",
        "rgb_ramp", "set_normal", "normal_map", "radial_tiling", "tangent", "bevel", "displacement",
        "vector_displacement", "raycast", "scene_time", "aov_output",
    };
    for (const auto type : types) if (type == name) return true;
    return false;
}

inline const ccl::SocketType* findSocket(const ccl::ShaderNode& node,
                                         std::string_view name, bool output) {
    if (name.empty() || name.size() > 128U) fail("invalid socket name length");
    const auto& sockets = output ? node.type->outputs : node.type->inputs;
    const ccl::SocketType* labelMatch = nullptr;
    bool ambiguous = false;
    for (const auto& socket : sockets) {
        if (!socket.name.empty() && name == socket.name.c_str()) return &socket;
        if (!socket.ui_name.empty() && name == socket.ui_name.c_str()) {
            ambiguous |= (labelMatch != nullptr);
            labelMatch = &socket;
        }
    }
    if (!labelMatch || ambiguous) fail("unknown or ambiguous socket '" + std::string(name) + "'");
    return labelMatch;
}

template<class T>
inline const T& typedValue(const cycles_graph::Value& value) {
    const auto* typed = std::get_if<T>(&value);
    if (!typed) fail("value type does not match the socket");
    return *typed;
}

inline float finite(float v) {
    if (!std::isfinite(v)) fail("non-finite socket value");
    return v;
}

inline ccl::float3 float3(const std::array<float, 3>& v) {
    return ccl::make_float3(finite(v[0]), finite(v[1]), finite(v[2]));
}

inline void setSocket(ccl::ShaderNode& node, const ccl::SocketType& socket, const cycles_graph::Value& value) {
    using Type = ccl::SocketType;
    if ((socket.flags & Type::INTERNAL) != 0 || socket.struct_offset < 0) fail("socket is internal or read-only");
    switch (socket.type) {
    case Type::BOOLEAN:
        node.set(socket, typedValue<bool>(value));
        break;
    case Type::INT:
        node.set(socket, typedValue<std::int32_t>(value));
        break;
    case Type::UINT:
        node.set(socket, typedValue<std::uint32_t>(value));
        break;
    case Type::UINT64:
        node.set(socket, typedValue<std::uint64_t>(value));
        break;
    case Type::FLOAT:
        node.set(socket, finite(typedValue<float>(value)));
        break;
    case Type::POINT2: {
        const auto& v = typedValue<std::array<float, 2>>(value);
        node.set(socket, ccl::make_float2(finite(v[0]), finite(v[1])));
        break;
    }
    case Type::COLOR:
    case Type::VECTOR:
    case Type::POINT:
    case Type::NORMAL:
        node.set(socket, float3(typedValue<std::array<float, 3>>(value)));
        break;
    case Type::ENUM: {
        if (!socket.enum_values) fail("invalid enum socket");
        if (const auto* i = std::get_if<std::int32_t>(&value)) {
            if (!socket.enum_values->exists(*i)) fail("unknown enum value " + std::to_string(*i));
            node.set(socket, *i);
        } else {
            const auto& label = typedValue<std::string>(value);
            if (label.size() > 128U || label.find('\0') != std::string::npos) fail("invalid enum name");
            const auto found = std::find_if(socket.enum_values->begin(), socket.enum_values->end(),
                [&](const auto& entry) { return label == entry.first.c_str(); });
            if (found == socket.enum_values->end()) fail("unknown enum value '" + label + "'");
            node.set(socket, found->second);
        }
        break;
    }
    case Type::STRING: {
        // Asset IDs carry texture resources. Never turn shader strings into paths.
        const std::string_view name(socket.name.c_str());
        const auto& text = typedValue<std::string>(value);
        if (!(name == "attribute" || name == "layer_name" || name == "density_attribute" ||
              name == "color_attribute" || name == "temperature_attribute" || name == "name" || name == "aov_name") ||
            text.size() > 128U || text.find('\0') != std::string::npos) {
            fail("string property is not an allowed attribute or AOV selector");
        }
        node.set(socket, ccl::ustring(text));
        break;
    }
    case Type::TRANSFORM: {
        auto rows = typedValue<std::array<float, 12>>(value);
        for (float& v : rows) v = finite(v);
        node.set(socket, ccl::make_transform(rows[0], rows[1], rows[2], rows[3],
                                              rows[4], rows[5], rows[6], rows[7],
                                              rows[8], rows[9], rows[10], rows[11]));
        break;
    }
    case Type::FLOAT_ARRAY: {
        const auto& v = typedValue<std::vector<float>>(value);
        if (v.size() > 1024U) fail("too many values for numeric socket");
        ccl::array<float> samples(v.size());
        for (std::size_t i = 0; i < v.size(); ++i) samples[i] = finite(v[i]);
        node.set(socket, samples);
        break;
    }
    case Type::COLOR_ARRAY:
    case Type::VECTOR_ARRAY:
    case Type::POINT_ARRAY:
    case Type::NORMAL_ARRAY: {
        const auto& v = typedValue<std::vector<std::array<float, 3>>>(value);
        if (v.size() > 1024U) fail("too many values for numeric socket");
        ccl::array<ccl::packed_float3> samples(v.size());
        for (std::size_t i = 0; i < v.size(); ++i) samples[i] = float3(v[i]);
        node.set(socket, samples);
        break;
    }
    default:
        fail("unsupported literal socket type; closures must be linked");
    }
}

inline void validateSampleTables(const ccl::ShaderNode& node, std::string_view type) {
    const auto slot = [&](const char* name) -> const ccl::SocketType& {
        return *node.type->find_input(ccl::ustring(name));
    };
    if (type == "rgb_ramp") {
        const auto count = node.get_float3_array(slot("ramp")).size();
        if (count < 2U || count != node.get_float_array(slot("ramp_alpha")).size()) {
            fail("rgb_ramp requires at least two samples and equally sized ramp and ramp_alpha tables");
        }
    } else if (type == "rgb_curves" || type == "vector_curves" || type == "float_curve") {
        const auto count = type == "float_curve" ? node.get_float_array(slot("curve")).size()
                                                  : node.get_float3_array(slot("curves")).size();
        if (count < 2U || !(node.get_float(slot("max_x")) > node.get_float(slot("min_x")))) {
            fail("curves require at least two samples and max_x greater than min_x");
        }
    }
}

inline bool compatible(ccl::SocketType::Type from, ccl::SocketType::Type to) noexcept {
    using Type = ccl::SocketType;
    if (from == to) return true;
    const auto convertible = [](Type::Type type) {
        return type == Type::FLOAT || type == Type::INT || type == Type::COLOR ||
               type == Type::VECTOR || type == Type::POINT || type == Type::NORMAL;
    };
    return convertible(from) && convertible(to);
}

} // namespace native_shader_detail

// Only graph data crosses IPC; native Cycles nodes are constructed in the worker.

inline std::unique_ptr<ccl::ShaderGraph> buildNativeShaderGraph(
    const cycles_graph::Graph& data,
    const std::function<ccl::ImageHandle(std::uint32_t, const ccl::ImageParams&)>& resolveTexture) {
    using namespace native_shader_detail;
    auto graph = std::make_unique<ccl::ShaderGraph>();
    std::vector<ccl::ShaderNode*> nodes;
    nodes.reserve(data.nodes.size() + 1U);
    nodes.push_back(graph->output());
    for (const auto& desc : data.nodes) {
        const auto id = nodes.size();
        const bool image = desc.type == "image_texture" || desc.type == "environment_texture";
        ccl::ShaderNode* node = nullptr;
        try {
            if (!image && desc.textureId != 0U) fail("only image nodes accept a texture reference");
            if (desc.type == "osl") fail("OSL is unavailable: CPU shading is disabled");
            if (!image && !supportedType(desc.type)) fail("unsupported node type '" + desc.type + "'");
            const auto* nodeType = ccl::NodeType::find(ccl::ustring(desc.type));
            if (!nodeType || nodeType->type != ccl::NodeType::SHADER || !nodeType->create) {
                fail("node type '" + desc.type + "' is unavailable in this Cycles build");
            }
            node = graph->create_node(nodeType);
            std::unordered_set<const ccl::SocketType*> assigned;
            for (const auto& input : desc.inputs) {
                try {
                    const auto* socket = findSocket(*node, input.socket, false);
                    if (!assigned.insert(socket).second) fail("duplicate socket assignment");
                    setSocket(*node, *socket, input.value);
                } catch (const std::invalid_argument& e) {
                    fail("input '" + input.socket + "': " + e.what());
                }
            }
            validateSampleTables(*node, desc.type);
            if (image) {
                if (!resolveTexture || desc.textureId == 0U) fail("image node requires a texture reference");
                const auto params = desc.type == "image_texture"
                    ? static_cast<ccl::ImageTextureNode*>(node)->image_params()
                    : static_cast<ccl::EnvironmentTextureNode*>(node)->image_params();
                if (params.animated) fail("image assets contain a single image and cannot be animated");
                auto handle = resolveTexture(desc.textureId, params);
                if (handle.empty()) fail("could not resolve image texture " + std::to_string(desc.textureId));
                static_cast<ccl::ImageSlotTextureNode*>(node)->handle = std::move(handle);
            }
        } catch (const std::exception& e) {
            fail("node " + std::to_string(id) + ": " + e.what());
        }
        nodes.push_back(node);
    }

    struct Link { ccl::ShaderOutput* from; ccl::ShaderInput* to; };
    std::vector<Link> links;
    std::vector<std::vector<std::size_t>> adjacency(nodes.size());
    std::vector<std::size_t> inDegree(nodes.size(), 0U);
    std::unordered_set<ccl::ShaderInput*> linkedInputs;
    for (const auto& link : data.links) {
        const auto from = link.fromNode;
        const auto to = link.toNode;
        if (from == 0U || from >= nodes.size() || to >= nodes.size()) fail("invalid link endpoint");
        auto& source = *nodes[from];
        auto& target = *nodes[to];
        ccl::ShaderOutput* sourceSocket = nullptr;
        const auto* output = findSocket(source, link.output, true);
        for (auto* candidate : source.outputs) if (&candidate->socket_type == output) sourceSocket = candidate;
        const auto* input = findSocket(target, link.input, false);
        if (!sourceSocket || (input->flags & ccl::SocketType::LINKABLE) == 0 ||
            ((input->flags | sourceSocket->socket_type.flags) & ccl::SocketType::INTERNAL) != 0 ||
            !compatible(sourceSocket->type(), input->type)) {
            fail("invalid link from node " + std::to_string(from) + " output '" + link.output +
                "' to node " + std::to_string(to) + " input '" + link.input + "'");
        }
        ccl::ShaderInput* targetSocket = nullptr;
        for (auto* candidate : target.inputs) if (&candidate->socket_type == input) targetSocket = candidate;
        if (!targetSocket || !linkedInputs.insert(targetSocket).second) {
            fail("invalid or multiply linked input '" + link.input + "' on node " + std::to_string(to));
        }
        links.push_back(Link{.from = sourceSocket, .to = targetSocket});
        adjacency[from].push_back(to);
        ++inDegree[to];
    }
    if (inDegree[0] == 0U) fail("no link to the output node (0)");
    std::vector<std::size_t> ready;
    for (std::size_t i = 0; i < inDegree.size(); ++i) if (inDegree[i] == 0U) ready.push_back(i);
    for (std::size_t i = 0; i < ready.size(); ++i) {
        for (const auto next : adjacency[ready[i]]) if (--inDegree[next] == 0U) ready.push_back(next);
    }
    if (ready.size() != nodes.size()) fail("shader graph contains a cycle");
    for (const auto& link : links) graph->connect(link.from, link.to);
    return graph;
}


} // namespace stucanvas::cycles_ipc
