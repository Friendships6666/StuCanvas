#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

import stucanvas;

namespace {

using namespace stucanvas::art;
using Input = decltype(CyclesShaderNode::inputs)::value_type;
using CyclesValue = decltype(Input::value);
using stucanvas::geometry::GeoArtDag;
using stucanvas::geometry::Mesh3Desc;
using stucanvas::graphics::CyclesPassKind;
using stucanvas::graphics::CyclesRenderConfig;
using stucanvas::graphics::DrawItem;
using stucanvas::graphics::DrawRequest;
using stucanvas::graphics::GraphicsHub;
using stucanvas::graphics::GraphicsHubConfig;

constexpr std::uint32_t kWidth = 128;
constexpr std::uint32_t kHeight = 128;
constexpr std::uint32_t kSamples = 16;
constexpr std::uint32_t kBounces = 4;

struct MeshData {
    std::string name;
    std::vector<double> positions;
    std::vector<std::uint32_t> indices;
    std::vector<float> uvs;
    std::uint32_t nodeId{0};
};

MeshData makeCubeMesh(GeoArtDag& dag, std::string name, double halfSize, double cx, double cy, double cz) {
    MeshData m;
    m.name = std::move(name);
    const double h = halfSize;
    struct Face {
        std::array<std::array<double, 3>, 4> v;
    };
    const Face faces[6]{
        {{{ {cx-h, cy-h, cz+h}, {cx+h, cy-h, cz+h}, {cx+h, cy+h, cz+h}, {cx-h, cy+h, cz+h} }}}, // +Z
        {{{ {cx+h, cy-h, cz-h}, {cx-h, cy-h, cz-h}, {cx-h, cy+h, cz-h}, {cx+h, cy+h, cz-h} }}}, // -Z
        {{{ {cx+h, cy-h, cz+h}, {cx+h, cy-h, cz-h}, {cx+h, cy+h, cz-h}, {cx+h, cy+h, cz+h} }}}, // +X
        {{{ {cx-h, cy-h, cz-h}, {cx-h, cy-h, cz+h}, {cx-h, cy+h, cz+h}, {cx-h, cy+h, cz-h} }}}, // -X
        {{{ {cx-h, cy+h, cz+h}, {cx+h, cy+h, cz+h}, {cx+h, cy+h, cz-h}, {cx-h, cy+h, cz-h} }}}, // +Y
        {{{ {cx-h, cy-h, cz-h}, {cx+h, cy-h, cz-h}, {cx+h, cy-h, cz+h}, {cx-h, cy-h, cz+h} }}}, // -Y
    };
    const std::array<std::array<float, 2>, 4> fuv{{{0.0f, 0.0f}, {1.0f, 0.0f}, {1.0f, 1.0f}, {0.0f, 1.0f}}};
    for (std::size_t f = 0; f < 6; ++f) {
        const auto base = static_cast<std::uint32_t>(m.positions.size() / 3U);
        for (std::size_t k = 0; k < 4; ++k) {
            m.positions.push_back(faces[f].v[k][0]);
            m.positions.push_back(faces[f].v[k][1]);
            m.positions.push_back(faces[f].v[k][2]);
            m.uvs.push_back(fuv[k][0]);
            m.uvs.push_back(fuv[k][1]);
        }
        m.indices.push_back(base + 0);
        m.indices.push_back(base + 1);
        m.indices.push_back(base + 2);
        m.indices.push_back(base + 0);
        m.indices.push_back(base + 2);
        m.indices.push_back(base + 3);
    }
    m.nodeId = dag.createMesh3(Mesh3Desc{
        .positions = m.positions.data(),
        .vertexCount = m.positions.size() / 3U,
        .indices = m.indices.data(),
        .triangleCount = m.indices.size() / 3U,
    });
    return m;
}

MeshData makeSphereMesh(GeoArtDag& dag, std::string name, double radius, int rings, int segs) {
    MeshData m;
    m.name = std::move(name);
    constexpr double kPi = 3.14159265358979323846;
    for (int r = 0; r <= rings; ++r) {
        const double v = static_cast<double>(r) / rings;
        const double theta = v * kPi;
        const double sinT = std::sin(theta);
        const double cosT = std::cos(theta);
        for (int s = 0; s <= segs; ++s) {
            const double u = static_cast<double>(s) / segs;
            const double phi = u * 2.0 * kPi;
            const double x = radius * sinT * std::cos(phi);
            const double y = radius * cosT;
            const double z = radius * sinT * std::sin(phi);
            m.positions.push_back(x);
            m.positions.push_back(y);
            m.positions.push_back(z);
            m.uvs.push_back(static_cast<float>(u));
            m.uvs.push_back(static_cast<float>(1.0 - v));
        }
    }
    const int stride = segs + 1;
    for (int r = 0; r < rings; ++r) {
        for (int s = 0; s < segs; ++s) {
            const auto i0 = static_cast<std::uint32_t>(r * stride + s);
            const auto i1 = static_cast<std::uint32_t>(i0 + 1);
            const auto i2 = static_cast<std::uint32_t>((r + 1) * stride + s);
            const auto i3 = static_cast<std::uint32_t>(i2 + 1);
            if (r > 0) {
                m.indices.push_back(i0);
                m.indices.push_back(i1);
                m.indices.push_back(i2);
            }
            if (r + 1 < rings) {
                m.indices.push_back(i1);
                m.indices.push_back(i3);
                m.indices.push_back(i2);
            }
        }
    }
    m.nodeId = dag.createMesh3(Mesh3Desc{
        .positions = m.positions.data(),
        .vertexCount = m.positions.size() / 3U,
        .indices = m.indices.data(),
        .triangleCount = m.indices.size() / 3U,
    });
    return m;
}

MeshData makeQuadMesh(GeoArtDag& dag,
                      std::string name,
                      std::array<double, 3> p0,
                      std::array<double, 3> p1,
                      std::array<double, 3> p2,
                      std::array<double, 3> p3) {
    MeshData m;
    m.name = std::move(name);
    m.positions = {
        p0[0], p0[1], p0[2],
        p1[0], p1[1], p1[2],
        p2[0], p2[1], p2[2],
        p3[0], p3[1], p3[2],
    };
    m.uvs = {0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 1.0f};
    m.indices = {0, 1, 2, 0, 2, 3};
    m.nodeId = dag.createMesh3(Mesh3Desc{
        .positions = m.positions.data(),
        .vertexCount = 4U,
        .indices = m.indices.data(),
        .triangleCount = 2U,
    });
    return m;
}

std::string jsonEscape(std::string_view s) {
    std::string out = "\"";
    for (char c : s) {
        if (c == '\\') out += "\\\\";
        else if (c == '"') out += "\\\"";
        else if (c == '\n') out += "\\n";
        else out += c;
    }
    out += '"';
    return out;
}

std::string serializeValue(const CyclesValue& v) {
    return std::visit([](const auto& val) -> std::string {
        using T = std::decay_t<decltype(val)>;
        std::ostringstream os;
        if constexpr (std::is_same_v<T, bool>) {
            os << "{\"type\":\"bool\",\"v\":" << (val ? "true" : "false") << "}";
        } else if constexpr (std::is_same_v<T, int>) {
            os << "{\"type\":\"int\",\"v\":" << val << "}";
        } else if constexpr (std::is_same_v<T, float>) {
            os << "{\"type\":\"float\",\"v\":" << std::setprecision(9) << val << "}";
        } else if constexpr (std::is_same_v<T, std::array<float, 2>>) {
            os << "{\"type\":\"float2\",\"v\":[" << val[0] << "," << val[1] << "]}";
        } else if constexpr (std::is_same_v<T, std::array<float, 3>>) {
            os << "{\"type\":\"float3\",\"v\":[" << val[0] << "," << val[1] << "," << val[2] << "]}";
        } else if constexpr (std::is_same_v<T, std::array<float, 4>>) {
            os << "{\"type\":\"float4\",\"v\":[" << val[0] << "," << val[1] << "," << val[2] << "," << val[3] << "]}";
        } else if constexpr (std::is_same_v<T, std::string>) {
            os << "{\"type\":\"string\",\"v\":" << jsonEscape(val) << "}";
        } else if constexpr (std::is_same_v<T, std::vector<float>>) {
            os << "{\"type\":\"float_vec\",\"v\":[";
            for (std::size_t i = 0; i < val.size(); ++i) {
                if (i) os << ",";
                os << val[i];
            }
            os << "]}";
        } else if constexpr (std::is_same_v<T, std::vector<std::array<float, 3>>>) {
            os << "{\"type\":\"float3_vec\",\"v\":[";
            for (std::size_t i = 0; i < val.size(); ++i) {
                if (i) os << ",";
                os << "[" << val[i][0] << "," << val[i][1] << "," << val[i][2] << "]";
            }
            os << "]}";
        }
        return os.str();
    }, v);
}

std::string serializeGraph(const CyclesShaderGraph& g) {
    std::ostringstream os;
    os << "{\"nodes\":[";
    for (std::size_t i = 0; i < g.nodes.size(); ++i) {
        if (i) os << ",";
        const auto& n = g.nodes[i];
        os << "{\"id\":" << (i + 1U)
           << ",\"type\":" << jsonEscape(n.type)
           << ",\"textureId\":" << n.textureId
           << ",\"inputs\":[";
        for (std::size_t j = 0; j < n.inputs.size(); ++j) {
            if (j) os << ",";
            os << "{\"socket\":" << jsonEscape(n.inputs[j].socket)
               << ",\"value\":" << serializeValue(n.inputs[j].value) << "}";
        }
        os << "]}";
    }
    os << "],\"links\":[";
    for (std::size_t i = 0; i < g.links.size(); ++i) {
        if (i) os << ",";
        const auto& l = g.links[i];
        os << "{\"fromNode\":" << l.fromNode
           << ",\"output\":" << jsonEscape(l.output)
           << ",\"toNode\":" << l.toNode
           << ",\"input\":" << jsonEscape(l.input) << "}";
    }
    os << "]}";
    return os.str();
}

struct ParityCase {
    std::string nodeType;
    std::string meshName{"cube"};
    bool withLight{false};
    bool withBackdrop{false};
    bool transparentFilm{false};
    CyclesPassKind passKind{CyclesPassKind::Combined};
    std::string aovName{};
    float sceneTime{0.0f};
    float sceneFrame{0.0f};
    std::array<float, 4> objectColor{1.0f, 1.0f, 1.0f, 1.0f};
    std::uint32_t objectPassId{0U};
    std::int32_t materialPassId{0};
    CyclesShaderGraph matGraph{};
    CyclesShaderGraph worldGraph{};
    std::string note{};
};

std::uint32_t wireEmission(CyclesShaderGraph& g, std::uint32_t colorFromNode, std::string_view colorOut) {
    const auto em = g.addNode({.type = "emission", .inputs = {{.socket = "Strength", .value = 1.0f}}});
    g.connect({.fromNode = colorFromNode, .output = std::string(colorOut), .toNode = em, .input = "Color"});
    g.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
    return em;
}

CyclesShaderGraph makeDefaultWorldGraph(std::array<float, 3> col = {0.12f, 0.12f, 0.12f}) {
    CyclesShaderGraph wg;
    const auto bg = wg.addNode({.type = "background_shader", .inputs = {
        {.socket = "Color", .value = col},
        {.socket = "Strength", .value = 1.0f},
    }});
    wg.connect({.fromNode = bg, .output = "Background", .toNode = 0, .input = "Surface"});
    return wg;
}

struct TextureExport {
    std::uint32_t id;
    std::uint32_t width;
    std::uint32_t height;
    std::vector<std::uint8_t> rgba;
};

}  // namespace

int main(int argc, char** argv) {
    const std::filesystem::path outDir = (argc > 1 && std::string_view(argv[1]) != "--verify-1e30")
        ? std::filesystem::path(argv[1])
        : std::filesystem::path("cycles_parity_output");
    bool verify1e30 = false;
    for (int a = 1; a < argc; ++a) {
        if (std::string_view(argv[a]) == "--verify-1e30") verify1e30 = true;
    }
    std::filesystem::create_directories(outDir);

    GraphicsHub hub{GraphicsHubConfig{.enableValidation = false}};
    GeoArtDag dag;

    const MeshData cubeMesh = makeCubeMesh(dag, "cube", 0.7, 0.0, 0.0, 0.0);
    const MeshData sphereMesh = makeSphereMesh(dag, "sphere", 0.85, 24, 48);
    const MeshData lightMesh = makeQuadMesh(
        dag, "light_panel",
        {1.8, 1.8, 2.2}, {2.8, 1.8, 2.2}, {2.8, 2.8, 2.2}, {1.8, 2.8, 2.2});
    const MeshData backdropMesh = makeQuadMesh(
        dag, "backdrop",
        {-2.2, -2.2, -1.6}, {2.2, -2.2, -1.6}, {2.2, 2.2, -1.6}, {-2.2, 2.2, -1.6});
    const MeshData hiddenMesh = makeCubeMesh(dag, "hidden_dummy", 0.01, 0.0, 0.0, 10.0);

    // Light panel material
    CyclesMaterialNode lightMat;
    const auto lightEm = lightMat.graph.addNode({.type = "emission", .inputs = {
        {.socket = "Color", .value = std::array<float, 3>{1.0f, 1.0f, 1.0f}},
        {.socket = "Strength", .value = 30.0f},
    }});
    lightMat.graph.connect({.fromNode = lightEm, .output = "Emission", .toNode = 0, .input = "Surface"});
    const auto lightArtId = dag.createArt(ArtPayload{std::move(lightMat)});
    dag.modifyArt(lightMesh.nodeId, lightArtId);
    dag.modifyArt(hiddenMesh.nodeId, lightArtId);

    // Backdrop checker material
    CyclesMaterialNode backMat;
    const auto backChk = backMat.graph.addNode({.type = "checker_texture", .inputs = {
        {.socket = "Color1", .value = std::array<float, 3>{0.85f, 0.25f, 0.15f}},
        {.socket = "Color2", .value = std::array<float, 3>{0.15f, 0.35f, 0.85f}},
        {.socket = "scale", .value = 6.0f},
    }});
    wireEmission(backMat.graph, backChk, "Color");
    const auto backArtId = dag.createArt(ArtPayload{std::move(backMat)});
    dag.modifyArt(backdropMesh.nodeId, backArtId);

    // Shared test textures
    std::vector<TextureExport> exportedTextures;
    std::vector<std::uint8_t> tex4x4 = {
        220, 40, 40, 255,   40, 220, 40, 255,   40, 40, 220, 255,   220, 220, 40, 255,
        220, 40, 220, 255,  40, 220, 220, 255,  240, 140, 40, 255,  200, 200, 200, 255,
        80, 20, 20, 255,    20, 80, 20, 255,    20, 20, 80, 255,    120, 120, 120, 255,
        255, 255, 255, 255, 180, 90, 220, 255,  90, 180, 220, 255,  30, 30, 30, 255,
    };
    const auto texImgId = dag.art().addTextureRgba8(4, 4, tex4x4, false);
    exportedTextures.push_back({texImgId, 4, 4, tex4x4});

    std::vector<std::uint8_t> env4x2 = {
        30, 60, 180, 255,   60, 120, 220, 255,  180, 120, 60, 255,  220, 80, 40, 255,
        200, 220, 255, 255, 240, 240, 200, 255, 255, 200, 140, 255, 255, 160, 120, 255,
    };
    const auto texEnvId = dag.art().addTextureRgba8(4, 2, env4x2, false);
    exportedTextures.push_back({texEnvId, 4, 2, env4x2});

    std::vector<ParityCase> cases;

    // 1. sky_texture (world)
    {
        ParityCase c{.nodeType = "sky_texture", .meshName = "none"};
        const auto sky = c.worldGraph.addNode({.type = "sky_texture", .inputs = {
            {.socket = "sky_type", .value = std::string("multiple_scattering")},
            {.socket = "Sun Elevation", .value = 0.45f},
            {.socket = "Sun Rotation", .value = 0.8f},
        }});
        const auto bg = c.worldGraph.addNode({.type = "background_shader", .inputs = {{.socket = "Strength", .value = 1.0f}}});
        c.worldGraph.connect({.fromNode = sky, .output = "Color", .toNode = bg, .input = "Color"});
        c.worldGraph.connect({.fromNode = bg, .output = "Background", .toNode = 0, .input = "Surface"});
        cases.push_back(std::move(c));
    }
    // 2. environment_texture (world)
    {
        ParityCase c{.nodeType = "environment_texture", .meshName = "none"};
        const auto env = c.worldGraph.addNode({.type = "environment_texture", .textureId = texEnvId});
        const auto bg = c.worldGraph.addNode({.type = "background_shader", .inputs = {{.socket = "Strength", .value = 1.0f}}});
        c.worldGraph.connect({.fromNode = env, .output = "Color", .toNode = bg, .input = "Color"});
        c.worldGraph.connect({.fromNode = bg, .output = "Background", .toNode = 0, .input = "Surface"});
        cases.push_back(std::move(c));
    }
    // 3. image_texture
    {
        ParityCase c{.nodeType = "image_texture"};
        const auto n = c.matGraph.addNode({.type = "image_texture", .inputs = {{.socket = "Interpolation", .value = std::string("closest")}}, .textureId = texImgId});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    // 4. gradient_texture
    {
        ParityCase c{.nodeType = "gradient_texture"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "gradient_texture", .inputs = {{.socket = "gradient_type", .value = std::string("spherical")}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    // 5. noise_texture
    {
        ParityCase c{.nodeType = "noise_texture"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "noise_texture", .inputs = {{.socket = "scale", .value = 4.0f}, {.socket = "Detail", .value = 3.0f}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    // 6. gabor_texture
    {
        ParityCase c{.nodeType = "gabor_texture"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "gabor_texture", .inputs = {{.socket = "scale", .value = 6.0f}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Value");
        cases.push_back(std::move(c));
    }
    // 7. voronoi_texture
    {
        ParityCase c{.nodeType = "voronoi_texture"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "voronoi_texture", .inputs = {{.socket = "scale", .value = 4.0f}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    // 8. white_noise_texture
    {
        ParityCase c{.nodeType = "white_noise_texture"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        // White Noise hashes float bits. Use exact grid coordinates so tiny camera/UV
        // roundoff differences don't compare entirely different hash inputs.
        const auto snap = c.matGraph.addNode({.type = "vector_math", .inputs = {
            {.socket = "Type", .value = std::string("snap")},
            {.socket = "Vector2", .value = std::array{0.125f, 0.125f, 0.125f}},
        }});
        const auto n = c.matGraph.addNode({.type = "white_noise_texture"});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = snap, .input = "Vector1"});
        c.matGraph.connect({.fromNode = snap, .output = "Vector", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    // 9. wave_texture
    {
        ParityCase c{.nodeType = "wave_texture"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "wave_texture", .inputs = {{.socket = "scale", .value = 3.0f}, {.socket = "Distortion", .value = 2.0f}, {.socket = "Detail Scale", .value = 1.0f}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    // 10. magic_texture
    {
        ParityCase c{.nodeType = "magic_texture"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "magic_texture", .inputs = {{.socket = "scale", .value = 3.0f}, {.socket = "Depth", .value = 3}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    // 11. checker_texture
    {
        ParityCase c{.nodeType = "checker_texture"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "checker_texture", .inputs = {
            {.socket = "Color1", .value = std::array<float, 3>{0.9f, 0.25f, 0.1f}},
            {.socket = "Color2", .value = std::array<float, 3>{0.1f, 0.35f, 0.9f}},
            {.socket = "scale", .value = 5.0f},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    // 12. brick_texture
    {
        ParityCase c{.nodeType = "brick_texture"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "brick_texture", .inputs = {
            {.socket = "Color1", .value = std::array<float, 3>{0.85f, 0.25f, 0.15f}},
            {.socket = "Color2", .value = std::array<float, 3>{0.45f, 0.15f, 0.10f}},
            {.socket = "Mortar", .value = std::array<float, 3>{0.85f, 0.85f, 0.85f}},
            {.socket = "scale", .value = 4.0f},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }

    // 13..28 BSDFs & Surface Shaders
    auto addBsdfCase = [&](std::string name, std::vector<Input> inputs, bool backdrop = false) {
        ParityCase c{.nodeType = name, .meshName = "sphere", .withLight = true, .withBackdrop = backdrop};
        const auto n = c.matGraph.addNode({.type = std::move(name), .inputs = std::move(inputs)});
        c.matGraph.connect({.fromNode = n, .output = "BSDF", .toNode = 0, .input = "Surface"});
        cases.push_back(std::move(c));
    };
    addBsdfCase("diffuse_bsdf", {{.socket = "Color", .value = std::array<float, 3>{0.8f, 0.25f, 0.15f}}, {.socket = "Roughness", .value = 0.4f}});
    addBsdfCase("glossy_bsdf", {{.socket = "Color", .value = std::array<float, 3>{0.9f, 0.85f, 0.75f}}, {.socket = "Roughness", .value = 0.15f}});
    addBsdfCase("metallic_bsdf", {{.socket = "Base Color", .value = std::array<float, 3>{0.95f, 0.75f, 0.35f}}, {.socket = "Roughness", .value = 0.2f}});
    addBsdfCase("glass_bsdf", {{.socket = "Color", .value = std::array{1.0f, 1.0f, 1.0f}}, {.socket = "Distribution", .value = std::string("ggx")}, {.socket = "IOR", .value = 1.45f}, {.socket = "Roughness", .value = 0.05f}}, true);
    addBsdfCase("refraction_bsdf", {{.socket = "Color", .value = std::array{1.0f, 1.0f, 1.0f}}, {.socket = "Distribution", .value = std::string("ggx")}, {.socket = "IOR", .value = 1.45f}, {.socket = "Roughness", .value = 0.05f}}, true);
    addBsdfCase("toon_bsdf", {{.socket = "Color", .value = std::array<float, 3>{0.2f, 0.65f, 0.9f}}, {.socket = "Size", .value = 0.5f}, {.socket = "Smooth", .value = 0.1f}});
    addBsdfCase("sheen_bsdf", {{.socket = "Color", .value = std::array<float, 3>{0.85f, 0.2f, 0.55f}}, {.socket = "Roughness", .value = 0.5f}});
    addBsdfCase("principled_bsdf", {
        {.socket = "Base Color", .value = std::array<float, 3>{0.2f, 0.55f, 0.85f}},
        {.socket = "Metallic", .value = 0.3f},
        {.socket = "Roughness", .value = 0.25f},
        {.socket = "Coat Weight", .value = 0.5f},
    });
    addBsdfCase("translucent_bsdf", {{.socket = "Color", .value = std::array<float, 3>{0.9f, 0.4f, 0.2f}}}, true);
    addBsdfCase("transparent_bsdf", {{.socket = "Color", .value = std::array<float, 3>{0.7f, 0.9f, 0.7f}}}, true);
    addBsdfCase("ray_portal_bsdf", {
        {.socket = "Position", .value = std::array<float, 3>{0.0f, 0.0f, -1.2f}},
        {.socket = "Direction", .value = std::array<float, 3>{0.0f, 0.0f, -1.0f}},
    }, true);
    // subsurface_scattering
    {
        ParityCase c{.nodeType = "subsurface_scattering", .meshName = "sphere", .withLight = true};
        const auto n = c.matGraph.addNode({.type = "subsurface_scattering", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.9f, 0.35f, 0.25f}},
            {.socket = "Scale", .value = 0.25f},
        }});
        c.matGraph.connect({.fromNode = n, .output = "BSSRDF", .toNode = 0, .input = "Surface"});
        cases.push_back(std::move(c));
    }
    // emission
    {
        ParityCase c{.nodeType = "emission", .meshName = "sphere"};
        const auto n = c.matGraph.addNode({.type = "emission", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.95f, 0.45f, 0.1f}},
            {.socket = "Strength", .value = 1.2f},
        }});
        c.matGraph.connect({.fromNode = n, .output = "Emission", .toNode = 0, .input = "Surface"});
        cases.push_back(std::move(c));
    }
    // background_shader
    {
        ParityCase c{.nodeType = "background_shader", .meshName = "none"};
        c.worldGraph = makeDefaultWorldGraph({0.2f, 0.55f, 0.85f});
        cases.push_back(std::move(c));
    }
    // holdout
    {
        ParityCase c{.nodeType = "holdout", .meshName = "sphere", .withBackdrop = true, .transparentFilm = true};
        const auto n = c.matGraph.addNode({.type = "holdout"});
        c.matGraph.connect({.fromNode = n, .output = "Holdout", .toNode = 0, .input = "Surface"});
        cases.push_back(std::move(c));
    }
    // ambient_occlusion
    {
        ParityCase c{.nodeType = "ambient_occlusion", .withBackdrop = true};
        const auto n = c.matGraph.addNode({.type = "ambient_occlusion", .inputs = {{.socket = "Distance", .value = 1.5f}}});
        wireEmission(c.matGraph, n, "AO");
        cases.push_back(std::move(c));
    }

    // 29..30 Closures
    {
        ParityCase c{.nodeType = "add_closure", .meshName = "sphere", .withLight = true};
        const auto d = c.matGraph.addNode({.type = "diffuse_bsdf", .inputs = {{.socket = "Color", .value = std::array<float, 3>{0.6f, 0.15f, 0.1f}}}});
        const auto g = c.matGraph.addNode({.type = "glossy_bsdf", .inputs = {{.socket = "Color", .value = std::array<float, 3>{0.5f, 0.5f, 0.8f}}, {.socket = "Roughness", .value = 0.15f}}});
        const auto add = c.matGraph.addNode({.type = "add_closure"});
        c.matGraph.connect({.fromNode = d, .output = "BSDF", .toNode = add, .input = "Closure1"});
        c.matGraph.connect({.fromNode = g, .output = "BSDF", .toNode = add, .input = "Closure2"});
        c.matGraph.connect({.fromNode = add, .output = "Closure", .toNode = 0, .input = "Surface"});
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "mix_closure", .meshName = "sphere", .withLight = true};
        const auto d = c.matGraph.addNode({.type = "diffuse_bsdf", .inputs = {{.socket = "Color", .value = std::array<float, 3>{0.1f, 0.3f, 0.8f}}}});
        const auto e = c.matGraph.addNode({.type = "emission", .inputs = {{.socket = "Color", .value = std::array<float, 3>{0.9f, 0.4f, 0.1f}}, {.socket = "Strength", .value = 0.6f}}});
        const auto mix = c.matGraph.addNode({.type = "mix_closure", .inputs = {{.socket = "Fac", .value = 0.5f}}});
        c.matGraph.connect({.fromNode = d, .output = "BSDF", .toNode = mix, .input = "Closure1"});
        c.matGraph.connect({.fromNode = e, .output = "Emission", .toNode = mix, .input = "Closure2"});
        c.matGraph.connect({.fromNode = mix, .output = "Closure", .toNode = 0, .input = "Surface"});
        cases.push_back(std::move(c));
    }

    // 31..45 Geometry / Input / Info
    {
        ParityCase c{.nodeType = "geometry", .meshName = "sphere"};
        const auto n = c.matGraph.addNode({.type = "geometry"});
        wireEmission(c.matGraph, n, "Normal");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "texture_coordinate"};
        const auto n = c.matGraph.addNode({.type = "texture_coordinate"});
        wireEmission(c.matGraph, n, "Generated");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "uvmap"};
        const auto n = c.matGraph.addNode({.type = "uvmap"});
        wireEmission(c.matGraph, n, "UV");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "light_path"};
        const auto n = c.matGraph.addNode({.type = "light_path"});
        wireEmission(c.matGraph, n, "Is Camera Ray");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "light_falloff"};
        const auto lf = c.matGraph.addNode({.type = "light_falloff", .inputs = {{.socket = "Strength", .value = 1.5f}, {.socket = "Smooth", .value = 0.2f}}});
        const auto em = c.matGraph.addNode({.type = "emission", .inputs = {{.socket = "Color", .value = std::array<float, 3>{0.2f, 0.8f, 0.4f}}}});
        c.matGraph.connect({.fromNode = lf, .output = "Linear", .toNode = em, .input = "Strength"});
        c.matGraph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "object_info", .objectColor = {0.25f, 0.85f, 0.45f, 1.0f}, .objectPassId = 3U, .materialPassId = 7};
        const auto n = c.matGraph.addNode({.type = "object_info"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "camera_info", .meshName = "sphere"};
        const auto ci = c.matGraph.addNode({.type = "camera_info"});
        const auto m = c.matGraph.addNode({.type = "math", .inputs = {{.socket = "Type", .value = std::string("multiply")}, {.socket = "Value2", .value = 0.25f}}});
        c.matGraph.connect({.fromNode = ci, .output = "View Z Depth", .toNode = m, .input = "Value1"});
        wireEmission(c.matGraph, m, "Value");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "fresnel", .meshName = "sphere"};
        const auto n = c.matGraph.addNode({.type = "fresnel", .inputs = {{.socket = "IOR", .value = 1.45f}}});
        wireEmission(c.matGraph, n, "Fac");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "layer_weight", .meshName = "sphere"};
        const auto n = c.matGraph.addNode({.type = "layer_weight", .inputs = {{.socket = "Blend", .value = 0.35f}}});
        wireEmission(c.matGraph, n, "Facing");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "wireframe"};
        const auto n = c.matGraph.addNode({.type = "wireframe", .inputs = {{.socket = "Size", .value = 0.05f}}});
        wireEmission(c.matGraph, n, "Fac");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "tangent", .meshName = "sphere"};
        const auto n = c.matGraph.addNode({.type = "tangent", .inputs = {{.socket = "Axis", .value = std::string("z")}}});
        wireEmission(c.matGraph, n, "Tangent");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "bevel"};
        const auto n = c.matGraph.addNode({.type = "bevel", .inputs = {{.socket = "Radius", .value = 0.1f}}});
        wireEmission(c.matGraph, n, "Normal");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "scene_time", .sceneTime = 0.6f, .sceneFrame = 18.0f};
        const auto n = c.matGraph.addNode({.type = "scene_time"});
        wireEmission(c.matGraph, n, "Seconds");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "raycast", .withBackdrop = true};
        const auto dir = c.matGraph.addNode({.type = "combine_xyz", .inputs = {{.socket = "Z", .value = -1.0f}}});
        const auto n = c.matGraph.addNode({.type = "raycast", .inputs = {
            {.socket = "Length", .value = 5.0f},
        }});
        c.matGraph.connect({.fromNode = dir, .output = "Vector", .toNode = n, .input = "Direction"});
        wireEmission(c.matGraph, n, "Is Hit");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "attribute"};
        const auto n = c.matGraph.addNode({.type = "attribute", .inputs = {{.socket = "Attribute", .value = std::string("UVMap")}}});
        wireEmission(c.matGraph, n, "Vector");
        cases.push_back(std::move(c));
    }

    // 46..86 Color / Math / Vector / Curves / Bump / Displacement / AOV
    {
        ParityCase c{.nodeType = "value"};
        const auto n = c.matGraph.addNode({.type = "value", .inputs = {{.socket = "Value", .value = 0.65f}}});
        wireEmission(c.matGraph, n, "Value");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "color"};
        const auto n = c.matGraph.addNode({.type = "color", .inputs = {{.socket = "Value", .value = std::array<float, 3>{0.2f, 0.75f, 0.4f}}}});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "rgb_to_bw"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "rgb_to_bw"});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Color"});
        wireEmission(c.matGraph, n, "Val");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "invert"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "invert", .inputs = {{.socket = "Fac", .value = 1.0f}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Color"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "mix"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "mix", .inputs = {
            {.socket = "Fac", .value = 0.5f},
            {.socket = "Color2", .value = std::array<float, 3>{0.9f, 0.2f, 0.1f}},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Color1"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "mix_color"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "mix_color", .inputs = {
            {.socket = "Type", .value = std::string("mix")},
            {.socket = "Factor", .value = 0.5f},
            {.socket = "B", .value = std::array<float, 3>{0.1f, 0.8f, 0.3f}},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "A"});
        wireEmission(c.matGraph, n, "Result");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "mix_float"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto sep = c.matGraph.addNode({.type = "separate_xyz"});
        const auto n = c.matGraph.addNode({.type = "mix_float", .inputs = {{.socket = "A", .value = 0.1f}, {.socket = "B", .value = 0.9f}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = sep, .input = "Vector"});
        c.matGraph.connect({.fromNode = sep, .output = "X", .toNode = n, .input = "Factor"});
        wireEmission(c.matGraph, n, "Result");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "mix_vector"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "mix_vector", .inputs = {
            {.socket = "Factor", .value = 0.5f},
            {.socket = "B", .value = std::array<float, 3>{0.2f, 0.8f, 0.5f}},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "A"});
        wireEmission(c.matGraph, n, "Result");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "mix_vector_non_uniform"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "mix_vector_non_uniform", .inputs = {
            {.socket = "Factor", .value = std::array<float, 3>{0.2f, 0.5f, 0.8f}},
            {.socket = "B", .value = std::array<float, 3>{0.9f, 0.1f, 0.6f}},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "A"});
        wireEmission(c.matGraph, n, "Result");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "combine_color"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto sep = c.matGraph.addNode({.type = "separate_xyz"});
        const auto n = c.matGraph.addNode({.type = "combine_color", .inputs = {
            {.socket = "Type", .value = std::string("hsv")},
            {.socket = "Green", .value = 0.85f},
            {.socket = "Blue", .value = 0.85f},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = sep, .input = "Vector"});
        c.matGraph.connect({.fromNode = sep, .output = "X", .toNode = n, .input = "Red"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "combine_xyz"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto sep = c.matGraph.addNode({.type = "separate_xyz"});
        const auto n = c.matGraph.addNode({.type = "combine_xyz", .inputs = {{.socket = "Z", .value = 0.4f}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = sep, .input = "Vector"});
        c.matGraph.connect({.fromNode = sep, .output = "X", .toNode = n, .input = "X"});
        c.matGraph.connect({.fromNode = sep, .output = "Y", .toNode = n, .input = "Y"});
        wireEmission(c.matGraph, n, "Vector");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "separate_color"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "separate_color"});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Color"});
        wireEmission(c.matGraph, n, "Red");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "separate_xyz"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "separate_xyz"});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Y");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "get_vector_component"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "get_vector_component", .inputs = {{.socket = "Index", .value = 0}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Value");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "gamma"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "gamma", .inputs = {{.socket = "Gamma", .value = 2.2f}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Color"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "brightness_contrast"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "brightness_contrast", .inputs = {{.socket = "Bright", .value = 0.15f}, {.socket = "Contrast", .value = 0.4f}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Color"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "hsv"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "hsv", .inputs = {
            {.socket = "Hue", .value = 0.65f},
            {.socket = "Saturation", .value = 0.9f},
            {.socket = "Value", .value = 0.85f},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Color"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "wavelength"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto sep = c.matGraph.addNode({.type = "separate_xyz"});
        const auto mr = c.matGraph.addNode({.type = "map_range", .inputs = {
            {.socket = "From Min", .value = 0.0f}, {.socket = "From Max", .value = 1.0f},
            {.socket = "To Min", .value = 400.0f}, {.socket = "To Max", .value = 700.0f},
        }});
        const auto n = c.matGraph.addNode({.type = "wavelength"});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = sep, .input = "Vector"});
        c.matGraph.connect({.fromNode = sep, .output = "X", .toNode = mr, .input = "Value"});
        c.matGraph.connect({.fromNode = mr, .output = "Result", .toNode = n, .input = "Wavelength"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "blackbody"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto sep = c.matGraph.addNode({.type = "separate_xyz"});
        const auto mr = c.matGraph.addNode({.type = "map_range", .inputs = {
            {.socket = "From Min", .value = 0.0f}, {.socket = "From Max", .value = 1.0f},
            {.socket = "To Min", .value = 1500.0f}, {.socket = "To Max", .value = 9000.0f},
        }});
        const auto n = c.matGraph.addNode({.type = "blackbody"});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = sep, .input = "Vector"});
        c.matGraph.connect({.fromNode = sep, .output = "X", .toNode = mr, .input = "Value"});
        c.matGraph.connect({.fromNode = mr, .output = "Result", .toNode = n, .input = "Temperature"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "map_range"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto sep = c.matGraph.addNode({.type = "separate_xyz"});
        const auto n = c.matGraph.addNode({.type = "map_range", .inputs = {
            {.socket = "From Min", .value = 0.25f}, {.socket = "From Max", .value = 0.75f},
            {.socket = "To Min", .value = 0.0f}, {.socket = "To Max", .value = 1.0f},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = sep, .input = "Vector"});
        c.matGraph.connect({.fromNode = sep, .output = "X", .toNode = n, .input = "Value"});
        wireEmission(c.matGraph, n, "Result");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "vector_map_range"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "vector_map_range", .inputs = {
            {.socket = "From_Min_FLOAT3", .value = std::array<float, 3>{0.2f, 0.2f, 0.0f}},
            {.socket = "From_Max_FLOAT3", .value = std::array<float, 3>{0.8f, 0.8f, 1.0f}},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Vector");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "clamp"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto sep = c.matGraph.addNode({.type = "separate_xyz"});
        const auto n = c.matGraph.addNode({.type = "clamp", .inputs = {{.socket = "Min", .value = 0.25f}, {.socket = "Max", .value = 0.75f}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = sep, .input = "Vector"});
        c.matGraph.connect({.fromNode = sep, .output = "X", .toNode = n, .input = "Value"});
        wireEmission(c.matGraph, n, "Result");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "math"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto sep = c.matGraph.addNode({.type = "separate_xyz"});
        const auto mul = c.matGraph.addNode({.type = "math", .inputs = {{.socket = "Type", .value = std::string("multiply")}, {.socket = "Value2", .value = 6.283185f}}});
        const auto n = c.matGraph.addNode({.type = "math", .inputs = {{.socket = "Type", .value = std::string("sine")}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = sep, .input = "Vector"});
        c.matGraph.connect({.fromNode = sep, .output = "X", .toNode = mul, .input = "Value1"});
        c.matGraph.connect({.fromNode = mul, .output = "Value", .toNode = n, .input = "Value1"});
        wireEmission(c.matGraph, n, "Value");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "boolean_math"};
        const auto n = c.matGraph.addNode({.type = "boolean_math", .inputs = {{.socket = "Type", .value = std::string("and")}, {.socket = "Boolean1", .value = 1}, {.socket = "Boolean2", .value = 1}}});
        wireEmission(c.matGraph, n, "Boolean");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "integer_math"};
        const auto n = c.matGraph.addNode({.type = "integer_math", .inputs = {{.socket = "Type", .value = std::string("modulo")}, {.socket = "Value1", .value = 7}, {.socket = "Value2", .value = 3}}});
        const auto div = c.matGraph.addNode({.type = "math", .inputs = {{.socket = "Type", .value = std::string("multiply")}, {.socket = "Value2", .value = 0.5f}}});
        c.matGraph.connect({.fromNode = n, .output = "Value", .toNode = div, .input = "Value1"});
        wireEmission(c.matGraph, div, "Value");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "vector_math"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "vector_math", .inputs = {
            {.socket = "Type", .value = std::string("distance")},
            {.socket = "Vector2", .value = std::array<float, 3>{0.5f, 0.5f, 0.0f}},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector1"});
        wireEmission(c.matGraph, n, "Value");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "vector_rotate"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "vector_rotate", .inputs = {
            {.socket = "Type", .value = std::string("z_axis")},
            {.socket = "Center", .value = std::array<float, 3>{0.5f, 0.5f, 0.0f}},
            {.socket = "Angle", .value = 0.785398f},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Vector");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "vector_transform", .meshName = "sphere"};
        const auto geo = c.matGraph.addNode({.type = "geometry"});
        const auto n = c.matGraph.addNode({.type = "vector_transform", .inputs = {
            {.socket = "Type", .value = std::string("normal")},
            {.socket = "Convert From", .value = std::string("object")},
            {.socket = "Convert To", .value = std::string("camera")},
        }});
        c.matGraph.connect({.fromNode = geo, .output = "Normal", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Vector");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "normal", .meshName = "sphere"};
        const auto geo = c.matGraph.addNode({.type = "geometry"});
        const auto n = c.matGraph.addNode({.type = "normal", .inputs = {{.socket = "direction", .value = std::array<float, 3>{0.0f, 0.0f, 1.0f}}}});
        c.matGraph.connect({.fromNode = geo, .output = "Normal", .toNode = n, .input = "Normal"});
        wireEmission(c.matGraph, n, "Dot");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "mapping"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto m = c.matGraph.addNode({.type = "mapping", .inputs = {
            {.socket = "Location", .value = std::array<float, 3>{0.2f, 0.1f, 0.0f}},
            {.socket = "Rotation", .value = std::array<float, 3>{0.0f, 0.0f, 0.5f}},
            {.socket = "Scale", .value = std::array<float, 3>{2.0f, 2.0f, 1.0f}},
        }});
        const auto chk = c.matGraph.addNode({.type = "checker_texture", .inputs = {
            {.socket = "Color1", .value = std::array<float, 3>{0.9f, 0.85f, 0.2f}},
            {.socket = "Color2", .value = std::array<float, 3>{0.15f, 0.25f, 0.85f}},
            {.socket = "scale", .value = 4.0f},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = m, .input = "Vector"});
        c.matGraph.connect({.fromNode = m, .output = "Vector", .toNode = chk, .input = "Vector"});
        wireEmission(c.matGraph, chk, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "bump", .meshName = "sphere", .withLight = true};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto ns = c.matGraph.addNode({.type = "noise_texture", .inputs = {{.socket = "scale", .value = 8.0f}}});
        const auto b = c.matGraph.addNode({.type = "bump", .inputs = {{.socket = "Distance", .value = 0.2f}, {.socket = "Strength", .value = 0.8f}}});
        const auto d = c.matGraph.addNode({.type = "diffuse_bsdf", .inputs = {{.socket = "Color", .value = std::array<float, 3>{0.75f, 0.65f, 0.5f}}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = ns, .input = "Vector"});
        c.matGraph.connect({.fromNode = ns, .output = "Fac", .toNode = b, .input = "Height"});
        c.matGraph.connect({.fromNode = b, .output = "Normal", .toNode = d, .input = "Normal"});
        c.matGraph.connect({.fromNode = d, .output = "BSDF", .toNode = 0, .input = "Surface"});
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "set_normal", .meshName = "sphere", .withLight = true};
        const auto sn = c.matGraph.addNode({.type = "set_normal", .inputs = {{.socket = "Direction", .value = std::array<float, 3>{0.0f, 0.707f, 0.707f}}}});
        const auto d = c.matGraph.addNode({.type = "diffuse_bsdf", .inputs = {{.socket = "Color", .value = std::array<float, 3>{0.8f, 0.7f, 0.4f}}}});
        c.matGraph.connect({.fromNode = sn, .output = "Normal", .toNode = d, .input = "Normal"});
        c.matGraph.connect({.fromNode = d, .output = "BSDF", .toNode = 0, .input = "Surface"});
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "normal_map", .meshName = "sphere", .withLight = true};
        const auto nm = c.matGraph.addNode({.type = "normal_map", .inputs = {
            {.socket = "Space", .value = std::string("tangent")},
            {.socket = "Color", .value = std::array<float, 3>{0.2f, 0.8f, 0.9f}},
        }});
        const auto d = c.matGraph.addNode({.type = "diffuse_bsdf", .inputs = {{.socket = "Color", .value = std::array<float, 3>{0.75f, 0.75f, 0.85f}}}});
        c.matGraph.connect({.fromNode = nm, .output = "Normal", .toNode = d, .input = "Normal"});
        c.matGraph.connect({.fromNode = d, .output = "BSDF", .toNode = 0, .input = "Surface"});
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "radial_tiling"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto n = c.matGraph.addNode({.type = "radial_tiling", .inputs = {{.socket = "Sides", .value = 5.0f}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Segment Coordinates");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "displacement", .meshName = "sphere", .withLight = true};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto ns = c.matGraph.addNode({.type = "noise_texture", .inputs = {{.socket = "scale", .value = 5.0f}}});
        const auto disp = c.matGraph.addNode({.type = "displacement", .inputs = {{.socket = "Scale", .value = 0.25f}}});
        const auto d = c.matGraph.addNode({.type = "diffuse_bsdf", .inputs = {{.socket = "Color", .value = std::array<float, 3>{0.6f, 0.75f, 0.85f}}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = ns, .input = "Vector"});
        c.matGraph.connect({.fromNode = ns, .output = "Fac", .toNode = disp, .input = "Height"});
        c.matGraph.connect({.fromNode = d, .output = "BSDF", .toNode = 0, .input = "Surface"});
        c.matGraph.connect({.fromNode = disp, .output = "Displacement", .toNode = 0, .input = "Displacement"});
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "vector_displacement", .meshName = "sphere", .withLight = true};
        const auto vd = c.matGraph.addNode({.type = "vector_displacement", .inputs = {
            {.socket = "Vector", .value = std::array<float, 3>{0.15f, 0.0f, 0.15f}},
            {.socket = "Scale", .value = 0.5f},
        }});
        const auto d = c.matGraph.addNode({.type = "diffuse_bsdf", .inputs = {{.socket = "Color", .value = std::array<float, 3>{0.8f, 0.6f, 0.5f}}}});
        c.matGraph.connect({.fromNode = d, .output = "BSDF", .toNode = 0, .input = "Surface"});
        c.matGraph.connect({.fromNode = vd, .output = "Displacement", .toNode = 0, .input = "Displacement"});
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "rgb_curves"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        std::vector<std::array<float, 3>> table = {
            {0.0f, 0.0f, 0.0f}, {0.1f, 0.4f, 0.8f}, {0.5f, 0.7f, 0.5f}, {0.9f, 0.2f, 0.3f}, {1.0f, 1.0f, 1.0f}
        };
        const auto n = c.matGraph.addNode({.type = "rgb_curves", .inputs = {{.socket = "Fac", .value = 1.0f}, {.socket = "Curves", .value = table}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Color"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "vector_curves"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        std::vector<std::array<float, 3>> table = {
            {0.0f, 0.0f, 0.0f}, {0.3f, 0.8f, 0.2f}, {0.7f, 0.2f, 0.8f}, {1.0f, 1.0f, 1.0f}
        };
        const auto n = c.matGraph.addNode({.type = "vector_curves", .inputs = {{.socket = "Fac", .value = 1.0f}, {.socket = "Curves", .value = table}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = n, .input = "Vector"});
        wireEmission(c.matGraph, n, "Vector");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "float_curve"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto sep = c.matGraph.addNode({.type = "separate_xyz"});
        std::vector<float> table = {0.0f, 0.6f, 0.2f, 0.9f, 1.0f};
        const auto n = c.matGraph.addNode({.type = "float_curve", .inputs = {{.socket = "Factor", .value = 1.0f}, {.socket = "Curve", .value = table}}});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = sep, .input = "Vector"});
        c.matGraph.connect({.fromNode = sep, .output = "X", .toNode = n, .input = "Value"});
        wireEmission(c.matGraph, n, "Value");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "rgb_ramp"};
        const auto uv = c.matGraph.addNode({.type = "uvmap"});
        const auto sep = c.matGraph.addNode({.type = "separate_xyz"});
        std::vector<std::array<float, 3>> ramp = {
            {0.9f, 0.1f, 0.1f}, {0.1f, 0.9f, 0.1f}, {0.1f, 0.2f, 0.9f}
        };
        std::vector<float> rampAlpha = {1.0f, 1.0f, 1.0f};
        const auto n = c.matGraph.addNode({.type = "rgb_ramp", .inputs = {
            {.socket = "Ramp", .value = ramp},
            {.socket = "Ramp Alpha", .value = rampAlpha},
        }});
        c.matGraph.connect({.fromNode = uv, .output = "UV", .toNode = sep, .input = "Vector"});
        c.matGraph.connect({.fromNode = sep, .output = "X", .toNode = n, .input = "Fac"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "aov_output", .passKind = CyclesPassKind::AovColor, .aovName = "parity_aov"};
        const auto em = c.matGraph.addNode({.type = "emission", .inputs = {{.socket = "Color", .value = std::array<float, 3>{0.1f, 0.1f, 0.1f}}}});
        const auto aov = c.matGraph.addNode({.type = "aov_output", .inputs = {
            {.socket = "AOV Name", .value = std::string("parity_aov")},
            {.socket = "Color", .value = std::array<float, 3>{0.25f, 0.85f, 0.45f}},
        }});
        c.matGraph.connect({.fromNode = em, .output = "Emission", .toNode = 0, .input = "Surface"});
        static_cast<void>(aov);
        cases.push_back(std::move(c));
    }

    // 87..91 Volumes (on cube Volume output)
    {
        ParityCase c{.nodeType = "absorption_volume", .withBackdrop = true};
        const auto v = c.matGraph.addNode({.type = "absorption_volume", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.9f, 0.2f, 0.2f}},
            {.socket = "Density", .value = 2.0f},
        }});
        c.matGraph.connect({.fromNode = v, .output = "Volume", .toNode = 0, .input = "Volume"});
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "scatter_volume", .withLight = true};
        const auto v = c.matGraph.addNode({.type = "scatter_volume", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.3f, 0.7f, 0.9f}},
            {.socket = "Density", .value = 1.5f},
        }});
        c.matGraph.connect({.fromNode = v, .output = "Volume", .toNode = 0, .input = "Volume"});
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "volume_coefficients", .withLight = true};
        const auto v = c.matGraph.addNode({.type = "volume_coefficients", .inputs = {
            {.socket = "Absorption Coefficients", .value = std::array<float, 3>{0.2f, 0.4f, 0.6f}},
            {.socket = "Scatter Coefficients", .value = std::array<float, 3>{0.8f, 0.6f, 0.3f}},
            {.socket = "Emission Coefficients", .value = std::array<float, 3>{0.1f, 0.2f, 0.3f}},
        }});
        c.matGraph.connect({.fromNode = v, .output = "Volume", .toNode = 0, .input = "Volume"});
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "principled_volume", .withLight = true};
        const auto v = c.matGraph.addNode({.type = "principled_volume", .inputs = {
            {.socket = "Color", .value = std::array<float, 3>{0.4f, 0.75f, 0.9f}},
            {.socket = "Density", .value = 1.2f},
            {.socket = "Emission Strength", .value = 0.5f},
            {.socket = "Emission Color", .value = std::array<float, 3>{0.9f, 0.4f, 0.1f}},
        }});
        c.matGraph.connect({.fromNode = v, .output = "Volume", .toNode = 0, .input = "Volume"});
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "volume_info", .note = "Closed mesh has no voxel color grid"};
        const auto v = c.matGraph.addNode({.type = "volume_info"});
        wireEmission(c.matGraph, v, "Color");
        cases.push_back(std::move(c));
    }

    // 92..94 M-status nodes (expected default/0 unless geometry payload exists)
    {
        ParityCase c{.nodeType = "vertex_color", .note = "Mesh has no color layer"};
        const auto n = c.matGraph.addNode({.type = "vertex_color"});
        wireEmission(c.matGraph, n, "Color");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "particle_info", .note = "Mesh has no particle system; Random uses the default particle index"};
        const auto n = c.matGraph.addNode({.type = "particle_info"});
        wireEmission(c.matGraph, n, "Random");
        cases.push_back(std::move(c));
    }
    {
        ParityCase c{.nodeType = "point_info", .note = "Mesh is not a native point cloud"};
        const auto n = c.matGraph.addNode({.type = "point_info"});
        wireEmission(c.matGraph, n, "Random");
        cases.push_back(std::move(c));
    }

    // Render every case in StuCanvas and export JSON manifest for Blender Python API
    std::ostringstream json;
    json << "{\n"
         << "  \"width\": " << kWidth << ",\n"
         << "  \"height\": " << kHeight << ",\n"
         << "  \"samples\": " << kSamples << ",\n"
         << "  \"bounces\": " << kBounces << ",\n"
         << "  \"meshes\": {\n";
    auto writeMeshJson = [&](const MeshData& m, bool comma) {
        json << "    " << jsonEscape(m.name) << ": {\"positions\":[";
        for (std::size_t i = 0; i < m.positions.size(); ++i) {
            if (i) json << ",";
            json << m.positions[i];
        }
        json << "],\"indices\":[";
        for (std::size_t i = 0; i < m.indices.size(); ++i) {
            if (i) json << ",";
            json << m.indices[i];
        }
        json << "],\"uvs\":[";
        for (std::size_t i = 0; i < m.uvs.size(); ++i) {
            if (i) json << ",";
            json << m.uvs[i];
        }
        json << "]}" << (comma ? "," : "") << "\n";
    };
    writeMeshJson(cubeMesh, true);
    writeMeshJson(sphereMesh, true);
    writeMeshJson(lightMesh, true);
    writeMeshJson(backdropMesh, false);
    json << "  },\n  \"textures\": {\n";
    for (std::size_t ti = 0; ti < exportedTextures.size(); ++ti) {
        const auto& t = exportedTextures[ti];
        json << "    \"" << t.id << "\": {\"width\":" << t.width << ",\"height\":" << t.height << ",\"colorSpace\":\"Non-Color\",\"rgba\":[";
        for (std::size_t k = 0; k < t.rgba.size(); ++k) {
            if (k) json << ",";
            json << static_cast<int>(t.rgba[k]);
        }
        json << "]}" << (ti + 1 < exportedTextures.size() ? "," : "") << "\n";
    }
    json << "  },\n  \"cases\": [\n";

    for (std::size_t idx = 0; idx < cases.size(); ++idx) {
        auto& c = cases[idx];
        std::ostringstream prefix;
        prefix << std::setw(2) << std::setfill('0') << (idx + 1U) << "_" << c.nodeType;
        const std::string stem = prefix.str();

        EnvironmentNode env = dag.art().environment();
        env.worldGraph = c.worldGraph.nodes.empty() ? makeDefaultWorldGraph() : c.worldGraph;
        dag.art().setEnvironment(env);

        std::vector<DrawItem> items;
        if (c.meshName != "none") {
            const MeshData& mesh = (c.meshName == "sphere") ? sphereMesh : cubeMesh;
            CyclesMaterialNode mat;
            mat.graph = c.matGraph;
            mat.materialPassId = c.materialPassId;
            const auto artId = dag.createArt(ArtPayload{std::move(mat)});
            dag.modifyArt(mesh.nodeId, artId);
            items.push_back(DrawItem{
                .nodeId = mesh.nodeId,
                .customUvs = mesh.uvs,
                .objectColor = c.objectColor,
                .objectPassId = c.objectPassId,
            });
        } else {
            items.push_back(DrawItem{.nodeId = hiddenMesh.nodeId, .customUvs = hiddenMesh.uvs});
        }
        if (c.withBackdrop) {
            items.push_back(DrawItem{.nodeId = backdropMesh.nodeId, .customUvs = backdropMesh.uvs});
        }
        if (c.withLight) {
            items.push_back(DrawItem{.nodeId = lightMesh.nodeId, .customUvs = lightMesh.uvs});
        }

        std::cerr << "Rendering " << stem << "...\n";
        const auto img = hub.cmdDraw(DrawRequest{
            .width = kWidth,
            .height = kHeight,
            .dag = &dag,
            .items = std::move(items),
            .camera = {.eye = {.x = 0.0, .y = 0.0, .z = 3.0}, .target = {.x = 0.0, .y = 0.0, .z = 0.0}, .up = {.x = 0.0, .y = 1.0, .z = 0.0}, .fovDegrees = 45.0},
            .rayTraceSamples = kSamples,
            .rayTraceMaxBounces = kBounces,
            .rayTraceDenoise = false,
            .cyclesConfig = CyclesRenderConfig{
                .transparentFilm = c.transparentFilm,
                .sceneTime = c.sceneTime,
                .sceneFrame = c.sceneFrame,
                .passKind = c.passKind,
                .aovName = c.aovName,
            },
        });
        hub.exportPng(img, (outDir / (stem + "_stucanvas.png")).string());
        if (verify1e30) {
            const auto basePx = hub.readbackRgba(img);
            constexpr double kScale1e30 = 1.0e30;
            decltype(DrawItem::modelMatrixColMajor) mat1e30{};
            mat1e30.cols = {
                kScale1e30, 0.0, 0.0, 0.0,
                0.0, kScale1e30, 0.0, 0.0,
                0.0, 0.0, kScale1e30, 0.0,
                0.0, 0.0, 0.0, 1.0,
            };
            std::vector<DrawItem> items1e30;
            if (c.meshName != "none") {
                const MeshData& mesh = (c.meshName == "sphere") ? sphereMesh : cubeMesh;
                items1e30.push_back(DrawItem{
                    .nodeId = mesh.nodeId,
                    .modelMatrixColMajor = mat1e30,
                    .customUvs = mesh.uvs,
                    .objectColor = c.objectColor,
                    .objectPassId = c.objectPassId,
                });
            } else {
                items1e30.push_back(DrawItem{
                    .nodeId = hiddenMesh.nodeId,
                    .modelMatrixColMajor = mat1e30,
                    .customUvs = hiddenMesh.uvs,
                });
            }
            if (c.withBackdrop) {
                items1e30.push_back(DrawItem{
                    .nodeId = backdropMesh.nodeId,
                    .modelMatrixColMajor = mat1e30,
                    .customUvs = backdropMesh.uvs,
                });
            }
            if (c.withLight) {
                items1e30.push_back(DrawItem{
                    .nodeId = lightMesh.nodeId,
                    .modelMatrixColMajor = mat1e30,
                    .customUvs = lightMesh.uvs,
                });
            }
            const auto img1e30 = hub.cmdDraw(DrawRequest{
                .width = kWidth,
                .height = kHeight,
                .dag = &dag,
                .items = std::move(items1e30),
                .camera = {
                    .eye = {.x = 0.0, .y = 0.0, .z = 3.0 * kScale1e30},
                    .target = {.x = 0.0, .y = 0.0, .z = 0.0},
                    .up = {.x = 0.0, .y = 1.0, .z = 0.0},
                    .fovDegrees = 45.0,
                    .nearPlane = 0.01 * kScale1e30,
                    .farPlane = 1000.0 * kScale1e30,
                },
                .rayTraceSamples = kSamples,
                .rayTraceMaxBounces = kBounces,
                .rayTraceDenoise = false,
                .cyclesConfig = CyclesRenderConfig{
                    .transparentFilm = c.transparentFilm,
                    .sceneTime = c.sceneTime,
                    .sceneFrame = c.sceneFrame,
                    .passKind = c.passKind,
                    .aovName = c.aovName,
                },
            });
            const auto px1e30 = hub.readbackRgba(img1e30);
            double sumAbs = 0.0;
            double maxAbs = 0.0;
            for (std::size_t p = 0; p < basePx.size(); ++p) {
                const double d = std::abs(static_cast<double>(basePx[p]) - static_cast<double>(px1e30[p]));
                sumAbs += d;
                maxAbs = std::max(maxAbs, d);
            }
            const double mae = sumAbs / static_cast<double>(basePx.size());
            const double limit = (c.nodeType == "white_noise_texture") ? 8.0 : 2.5;
            if (mae > limit) {
                throw std::runtime_error("1e30 f64 scale mismatch for " + stem +
                    ": MAE=" + std::to_string(mae) + ", maxDiff=" + std::to_string(maxAbs));
            }
            if (mae > 0.5) {
                std::cerr << "  [1e30 check] " << stem << " MAE=" << mae << " maxDiff=" << maxAbs << "\n";
            }
        }

        const auto& wg = c.worldGraph.nodes.empty() ? makeDefaultWorldGraph() : c.worldGraph;
        json << "    {\n"
             << "      \"index\": " << (idx + 1U) << ",\n"
             << "      \"stem\": " << jsonEscape(stem) << ",\n"
             << "      \"nodeType\": " << jsonEscape(c.nodeType) << ",\n"
             << "      \"mesh\": " << jsonEscape(c.meshName) << ",\n"
             << "      \"withLight\": " << (c.withLight ? "true" : "false") << ",\n"
             << "      \"withBackdrop\": " << (c.withBackdrop ? "true" : "false") << ",\n"
             << "      \"transparentFilm\": " << (c.transparentFilm ? "true" : "false") << ",\n"
             << "      \"passKind\": " << static_cast<int>(c.passKind) << ",\n"
             << "      \"passName\": " << jsonEscape(c.passKind == CyclesPassKind::AovColor ? "aov_color" : "combined") << ",\n"
             << "      \"aovName\": " << jsonEscape(c.aovName) << ",\n"
             << "      \"sceneTime\": " << c.sceneTime << ",\n"
             << "      \"sceneFrame\": " << c.sceneFrame << ",\n"
             << "      \"objectColor\": [" << c.objectColor[0] << "," << c.objectColor[1] << "," << c.objectColor[2] << "," << c.objectColor[3] << "],\n"
             << "      \"objectPassId\": " << c.objectPassId << ",\n"
             << "      \"materialPassId\": " << c.materialPassId << ",\n"
             << "      \"defaultOnlyReason\": " << jsonEscape(c.note) << ",\n"
             << "      \"matGraph\": " << serializeGraph(c.matGraph) << ",\n"
             << "      \"worldGraph\": " << serializeGraph(wg) << "\n"
             << "    }" << (idx + 1U < cases.size() ? "," : "") << "\n";
    }
    json << "  ]\n}\n";

    std::ofstream jf(outDir / "cases.json");
    jf << json.str();
    std::cout << "Exported " << cases.size() << " StuCanvas Cycles parity renders to " << outDir << "\n";
    return 0;
}

