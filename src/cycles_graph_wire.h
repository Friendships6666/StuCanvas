#pragma once

#include "cycles_graph_data.h"

#include <bit>
#include <cmath>
#include <cstring>
#include <string_view>
#include <type_traits>

namespace stucanvas::cycles_graph {

inline constexpr std::size_t maxGraphBytes = 16U * 1024U * 1024U;
inline constexpr std::uint32_t maxGraphNodes = 65536U;
inline constexpr std::uint32_t maxGraphLinks = 262144U;

namespace wire_detail {
static_assert(std::endian::native == std::endian::little && sizeof(float) == 4 &&
    std::numeric_limits<float>::is_iec559);

struct Writer {
    std::string bytes;
    void raw(std::string_view value) {
        if (value.size() > maxGraphBytes - bytes.size()) throw std::length_error("Cycles shader graph exceeds 16 MiB");
        bytes.append(value);
    }
    template<class T> void pod(T value) {
        raw({reinterpret_cast<const char*>(&value), sizeof(value)});
    }
    void count(std::size_t size, std::size_t max) {
        if (size > max) throw std::length_error("Cycles shader graph exceeds a record count limit");
        pod(static_cast<std::uint32_t>(size));
    }
    void text(std::string_view value) {
        if (value.find('\0') != std::string_view::npos) throw std::invalid_argument("Cycles shader graph text contains NUL");
        count(value.size(), maxGraphBytes);
        raw(value);
    }
    void number(float value) {
        if (!std::isfinite(value)) throw std::invalid_argument("Cycles shader graph value is not finite");
        pod(value == 0.0f ? 0.0f : value);
    }
};

struct Reader {
    std::string_view bytes;
    std::string_view take(std::size_t size) {
        if (size > bytes.size()) throw std::invalid_argument("truncated Cycles shader graph");
        auto result = bytes.substr(0, size);
        bytes.remove_prefix(size);
        return result;
    }
    template<class T> T pod() {
        T value{};
        std::memcpy(&value, take(sizeof(value)).data(), sizeof(value));
        return value;
    }
    std::uint32_t count(std::size_t recordBytes, std::size_t max) {
        const auto size = pod<std::uint32_t>();
        if (size > max || size > bytes.size() / recordBytes) throw std::invalid_argument("invalid Cycles shader graph record count");
        return size;
    }
    std::string text() {
        const auto text = take(pod<std::uint32_t>());
        if (text.find('\0') != std::string_view::npos) throw std::invalid_argument("Cycles shader graph text contains NUL");
        return std::string(text);
    }
    float number() {
        const auto value = pod<float>();
        if (!std::isfinite(value)) throw std::invalid_argument("Cycles shader graph value is not finite");
        return value;
    }
    template<std::size_t N> std::array<float, N> numbers() {
        std::array<float, N> result{};
        for (auto& value : result) value = number();
        return result;
    }
};

inline Value readValue(Reader& reader) {
    switch (reader.pod<std::uint8_t>()) {
    case 0: {
        const auto value = reader.pod<std::uint8_t>();
        if (value > 1) throw std::invalid_argument("invalid Cycles shader graph boolean");
        return value != 0;
    }
    case 1: return reader.pod<std::int32_t>();
    case 2: return reader.pod<std::uint32_t>();
    case 3: return reader.pod<std::uint64_t>();
    case 4: return reader.number();
    case 5: return reader.numbers<2>();
    case 6: return reader.numbers<3>();
    case 7: return reader.numbers<12>();
    case 8: return reader.text();
    case 9: {
        std::vector<float> result(reader.count(sizeof(float), 1024));
        for (auto& item : result) item = reader.number();
        return result;
    }
    case 10: {
        std::vector<std::array<float, 3>> result(reader.count(3U * sizeof(float), 1024));
        for (auto& item : result) item = reader.numbers<3>();
        return result;
    }
    default: throw std::invalid_argument("invalid Cycles shader graph value type");
    }
}
} // namespace wire_detail

template<class RemapTexture>
inline std::string encode(const Graph& graph, RemapTexture remapTexture) {
    wire_detail::Writer writer;
    writer.count(graph.nodes.size(), maxGraphNodes);
    for (const auto& node : graph.nodes) {
        writer.text(node.type);
        writer.pod(node.textureId == 0 ? 0U : remapTexture(node.textureId));
        writer.count(node.inputs.size(), 1024);
        for (const auto& input : node.inputs) {
            writer.text(input.socket);
            writer.pod(static_cast<std::uint8_t>(input.value.index()));
            std::visit([&]<class T>(const T& value) {
                if constexpr (std::is_same_v<T, bool>) writer.pod(static_cast<std::uint8_t>(value));
                else if constexpr (std::is_same_v<T, float>) writer.number(value);
                else if constexpr (std::is_integral_v<T>) writer.pod(value);
                else if constexpr (std::is_same_v<T, std::string>) writer.text(value);
                else if constexpr (std::is_same_v<T, std::vector<std::array<float, 3>>>) {
                    writer.count(value.size(), 1024);
                    for (const auto& sample : value) for (float component : sample) writer.number(component);
                } else {
                    if constexpr (std::is_same_v<T, std::vector<float>>) writer.count(value.size(), 1024);
                    for (float component : value) writer.number(component);
                }
            }, input.value);
        }
    }
    writer.count(graph.links.size(), maxGraphLinks);
    for (const auto& link : graph.links) {
        writer.pod(link.fromNode);
        writer.text(link.output);
        writer.pod(link.toNode);
        writer.text(link.input);
    }
    return std::move(writer.bytes);
}

inline std::string encode(const Graph& graph) {
    return encode(graph, [](std::uint32_t id) { return id; });
}

inline Graph decode(std::string_view bytes) {
    if (bytes.size() > maxGraphBytes) throw std::length_error("Cycles shader graph exceeds 16 MiB");
    wire_detail::Reader reader{.bytes = bytes};
    Graph graph;
    const auto nodeCount = reader.count(12, maxGraphNodes);
    graph.nodes.reserve(nodeCount);
    for (std::uint32_t i = 0; i < nodeCount; ++i) {
        Node node{.type = reader.text(), .textureId = reader.pod<std::uint32_t>()};
        const auto inputCount = reader.count(6, 1024);
        node.inputs.reserve(inputCount);
        for (std::uint32_t j = 0; j < inputCount; ++j) {
            node.inputs.push_back(Input{.socket = reader.text(), .value = wire_detail::readValue(reader)});
        }
        graph.nodes.push_back(std::move(node));
    }
    const auto linkCount = reader.count(16, maxGraphLinks);
    graph.links.reserve(linkCount);
    for (std::uint32_t i = 0; i < linkCount; ++i) {
        graph.links.push_back(Link{.fromNode = reader.pod<std::uint32_t>(), .output = reader.text(),
            .toNode = reader.pod<std::uint32_t>(), .input = reader.text()});
    }
    if (!reader.bytes.empty()) throw std::invalid_argument("unexpected trailing Cycles shader graph bytes");
    return graph;
}

} // namespace stucanvas::cycles_graph
