import std;
import stucanvas;

namespace {

using namespace stucanvas::art;
using namespace stucanvas::geometry;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;

constexpr std::uint32_t kWidth = 1280;
constexpr std::uint32_t kHeight = 720;
constexpr std::uint32_t kFps = 30;
constexpr std::uint64_t kTotalFrames = 360; // 12 seconds, 4 chapters x 3s
constexpr double kPi = 3.14159265358979323846;

double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }
double easeInOutCubic(double t) {
    const double x = clamp01(t);
    return (x < 0.5) ? (4.0 * x * x * x) : (1.0 - std::pow(-2.0 * x + 2.0, 3.0) * 0.5);
}
double easeOutCubic(double t) {
    const double u = 1.0 - clamp01(t);
    return 1.0 - u * u * u;
}

struct MeshData {
    std::vector<double> positions;
    std::vector<std::uint32_t> indices;
    std::vector<float> uvs;
    std::uint32_t nodeId{0};
};

// Load 512x512 RGBA8 raw texture exported from downloaded PolyHaven CC0 JPGs
std::uint32_t loadRawRgbaTexture(ArtStore& store, const std::string& path, bool srgb) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) {
        throw std::runtime_error("Failed to open texture file: " + path);
    }
    std::vector<std::uint8_t> bytes(512U * 512U * 4U);
    ifs.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    if (ifs.gcount() != static_cast<std::streamsize>(bytes.size())) {
        throw std::runtime_error("Incomplete texture file: " + path);
    }
    return store.addTextureRgba8(512, 512, std::move(bytes), srgb, TextureWrap::Repeat, TextureWrap::Repeat);
}

CyclesMaterialNode makePbrCyclesMaterial(std::uint32_t diffTex,
                                         std::uint32_t roughTex,
                                         std::uint32_t normTex,
                                         float metallic,
                                         float uvScale,
                                         std::array<float, 3> tint = {1.0f, 1.0f, 1.0f},
                                         float normalStrength = 0.55f) {
    CyclesMaterialNode mat;
    const auto texCoord = mat.graph.addNode({.type = "texture_coordinate"});
    const auto mapping = mat.graph.addNode({
        .type = "mapping",
        .inputs = {
            {.socket = "Type", .value = std::string("point")},
            {.socket = "Scale", .value = std::array<float, 3>{uvScale, uvScale, 1.0f}},
        },
    });
    const auto diffNode = mat.graph.addNode({
        .type = "image_texture",
        .inputs = {{.socket = "Extension", .value = std::string("periodic")}},
        .textureId = diffTex,
    });
    const auto tintMix = mat.graph.addNode({
        .type = "mix_color",
        .inputs = {
            {.socket = "Factor", .value = 0.35f},
            {.socket = "B", .value = std::array<float, 3>{tint[0], tint[1], tint[2]}},
        },
    });
    const auto roughNode = mat.graph.addNode({
        .type = "image_texture",
        .inputs = {{.socket = "Extension", .value = std::string("periodic")}},
        .textureId = roughTex,
    });
    const auto normTexNode = mat.graph.addNode({
        .type = "image_texture",
        .inputs = {{.socket = "Extension", .value = std::string("periodic")}},
        .textureId = normTex,
    });
    const auto normMap = mat.graph.addNode({
        .type = "normal_map",
        .inputs = {{.socket = "Strength", .value = normalStrength}},
    });
    const auto bsdf = mat.graph.addNode({
        .type = "principled_bsdf",
        .inputs = {
            {.socket = "Metallic", .value = metallic},
            {.socket = "IOR", .value = 1.5f},
        },
    });

    mat.graph.connect({.fromNode = texCoord, .output = "UV", .toNode = mapping, .input = "Vector"});
    mat.graph.connect({.fromNode = mapping, .output = "Vector", .toNode = diffNode, .input = "Vector"});
    mat.graph.connect({.fromNode = mapping, .output = "Vector", .toNode = roughNode, .input = "Vector"});
    mat.graph.connect({.fromNode = mapping, .output = "Vector", .toNode = normTexNode, .input = "Vector"});

    mat.graph.connect({.fromNode = diffNode, .output = "Color", .toNode = tintMix, .input = "A"});
    mat.graph.connect({.fromNode = tintMix, .output = "Result", .toNode = bsdf, .input = "Base Color"});
    mat.graph.connect({.fromNode = roughNode, .output = "Color", .toNode = bsdf, .input = "Roughness"});
    mat.graph.connect({.fromNode = normTexNode, .output = "Color", .toNode = normMap, .input = "Color"});
    mat.graph.connect({.fromNode = normMap, .output = "Normal", .toNode = bsdf, .input = "Normal"});
    mat.graph.connect({.fromNode = bsdf, .output = "BSDF", .input = "Surface"});
    return mat;
}

// D-shaped tokamak cross-section point (Princeton D-shape)
void dShapePoint(double theta, double rCenter, double a, double kappa, double delta, double& outR, double& outY) {
    outR = rCenter + a * std::cos(theta + delta * std::sin(theta));
    outY = kappa * a * std::sin(theta);
}

// Build a cutaway toroidal shell or ring with exact UVs and capped ends
MeshData buildToroidalDChamber(double rCenter,
                               double a,
                               double kappa,
                               double delta,
                               double phiStart,
                               double phiEnd,
                               int nPhi,
                               int nTheta,
                               double yOffset,
                               bool capEnds = false) {
    MeshData m;
    for (int ip = 0; ip <= nPhi; ++ip) {
        const double u = static_cast<double>(ip) / static_cast<double>(nPhi);
        const double phi = phiStart + u * (phiEnd - phiStart);
        const double cp = std::cos(phi);
        const double sp = std::sin(phi);
        for (int it = 0; it <= nTheta; ++it) {
            const double v = static_cast<double>(it) / static_cast<double>(nTheta);
            const double theta = v * 2.0 * kPi;
            double r = 0.0, y = 0.0;
            dShapePoint(theta, rCenter, a, kappa, delta, r, y);
            m.positions.push_back(r * cp);
            m.positions.push_back(y + yOffset);
            m.positions.push_back(r * sp);
            m.uvs.push_back(static_cast<float>(u * 4.0));
            m.uvs.push_back(static_cast<float>(v * 2.0));
        }
    }
    const int stride = nTheta + 1;
    for (int ip = 0; ip < nPhi; ++ip) {
        for (int it = 0; it < nTheta; ++it) {
            const std::uint32_t i0 = static_cast<std::uint32_t>(ip * stride + it);
            const std::uint32_t i1 = static_cast<std::uint32_t>((ip + 1) * stride + it);
            const std::uint32_t i2 = static_cast<std::uint32_t>((ip + 1) * stride + (it + 1));
            const std::uint32_t i3 = static_cast<std::uint32_t>(ip * stride + (it + 1));
            m.indices.push_back(i0);
            m.indices.push_back(i1);
            m.indices.push_back(i2);
            m.indices.push_back(i0);
            m.indices.push_back(i2);
            m.indices.push_back(i3);
        }
    }
    if (capEnds) {
        auto addCap = [&](int ringIp, bool flip) {
            const double phi = phiStart + (static_cast<double>(ringIp) / nPhi) * (phiEnd - phiStart);
            const std::uint32_t centerIdx = static_cast<std::uint32_t>(m.positions.size() / 3);
            m.positions.push_back(rCenter * std::cos(phi));
            m.positions.push_back(yOffset);
            m.positions.push_back(rCenter * std::sin(phi));
            m.uvs.push_back(0.5f);
            m.uvs.push_back(0.5f);
            for (int it = 0; it < nTheta; ++it) {
                const std::uint32_t aIdx = static_cast<std::uint32_t>(ringIp * stride + it);
                const std::uint32_t bIdx = static_cast<std::uint32_t>(ringIp * stride + it + 1);
                m.indices.push_back(centerIdx);
                m.indices.push_back(flip ? bIdx : aIdx);
                m.indices.push_back(flip ? aIdx : bIdx);
            }
        };
        addCap(0, true);
        addCap(nPhi, false);
    }
    return m;
}

// Build swept rectangular D-coil (for the 14 visible superconducting TF coils)
MeshData buildSingleDCoil(double rCenter, double a, double kappa, double delta, double halfW, double halfT, int nTheta) {
    MeshData m;
    const std::array<std::array<double, 2>, 4> rect = {
        std::array<double, 2>{-halfT, -halfW},
        std::array<double, 2>{halfT, -halfW},
        std::array<double, 2>{halfT, halfW},
        std::array<double, 2>{-halfT, halfW},
    };
    for (int it = 0; it <= nTheta; ++it) {
        const double u = static_cast<double>(it) / nTheta;
        const double theta = u * 2.0 * kPi;
        const double eps = 1e-4;
        double r0, y0, r1, y1;
        dShapePoint(theta, rCenter, a, kappa, delta, r0, y0);
        dShapePoint(theta + eps, rCenter, a, kappa, delta, r1, y1);
        double dr = r1 - r0, dy = y1 - y0;
        const double len = std::max(1e-8, std::hypot(dr, dy));
        dr /= len;
        dy /= len;
        // Outward normal in (r, y) plane
        const double nr = dy;
        const double ny = -dr;
        for (int k = 0; k < 5; ++k) {
            const auto& c = rect[static_cast<std::size_t>(k % 4)];
            const double rr = r0 + nr * c[0];
            const double yy = y0 + ny * c[0];
            const double zz = c[1];
            m.positions.push_back(rr);
            m.positions.push_back(yy);
            m.positions.push_back(zz);
            m.uvs.push_back(static_cast<float>(u * 6.0));
            m.uvs.push_back(static_cast<float>(k) * 0.25f);
        }
    }
    for (int it = 0; it < nTheta; ++it) {
        for (int k = 0; k < 4; ++k) {
            const std::uint32_t i0 = static_cast<std::uint32_t>(it * 5 + k);
            const std::uint32_t i1 = static_cast<std::uint32_t>((it + 1) * 5 + k);
            const std::uint32_t i2 = static_cast<std::uint32_t>((it + 1) * 5 + (k + 1));
            const std::uint32_t i3 = static_cast<std::uint32_t>(it * 5 + (k + 1));
            m.indices.push_back(i0);
            m.indices.push_back(i1);
            m.indices.push_back(i2);
            m.indices.push_back(i0);
            m.indices.push_back(i2);
            m.indices.push_back(i3);
        }
    }
    return m;
}

// Build a helical magnetic field line tube winding around the plasma torus (q = 3)
MeshData buildHelicalFieldTube(double rCenter,
                               double aMinor,
                               double kappa,
                               double tubeRadius,
                               double phaseOffset,
                               double qFactor,
                               double yOffset,
                               int nSteps = 220,
                               int nSides = 8) {
    MeshData m;
    std::vector<std::array<double, 3>> spine;
    spine.reserve(static_cast<std::size_t>(nSteps + 1));
    for (int i = 0; i <= nSteps; ++i) {
        const double phi = (static_cast<double>(i) / nSteps) * 2.0 * kPi;
        const double theta = phi * qFactor + phaseOffset;
        const double rr = rCenter + aMinor * std::cos(theta);
        const double yy = kappa * aMinor * std::sin(theta) + yOffset;
        spine.push_back({rr * std::cos(phi), yy, rr * std::sin(phi)});
    }
    for (int i = 0; i <= nSteps; ++i) {
        const auto& p = spine[static_cast<std::size_t>(i)];
        const auto& pNext = spine[static_cast<std::size_t>(std::min(nSteps, i + 1))];
        const auto& pPrev = spine[static_cast<std::size_t>(std::max(0, i - 1))];
        double tx = pNext[0] - pPrev[0], ty = pNext[1] - pPrev[1], tz = pNext[2] - pPrev[2];
        const double tLen = std::max(1e-8, std::sqrt(tx * tx + ty * ty + tz * tz));
        tx /= tLen; ty /= tLen; tz /= tLen;
        // Pick arbitrary up vector not parallel to tangent
        double ux = (std::abs(ty) < 0.9) ? 0.0 : 1.0;
        double uy = (std::abs(ty) < 0.9) ? 1.0 : 0.0;
        double uz = 0.0;
        // n1 = normalize(t x u)
        double n1x = ty * uz - tz * uy, n1y = tz * ux - tx * uz, n1z = tx * uy - ty * ux;
        const double n1Len = std::max(1e-8, std::sqrt(n1x * n1x + n1y * n1y + n1z * n1z));
        n1x /= n1Len; n1y /= n1Len; n1z /= n1Len;
        // n2 = t x n1
        const double n2x = ty * n1z - tz * n1y;
        const double n2y = tz * n1x - tx * n1z;
        const double n2z = tx * n1y - ty * n1x;

        for (int s = 0; s <= nSides; ++s) {
            const double ang = (static_cast<double>(s) / nSides) * 2.0 * kPi;
            const double ca = std::cos(ang), sa = std::sin(ang);
            m.positions.push_back(p[0] + tubeRadius * (ca * n1x + sa * n2x));
            m.positions.push_back(p[1] + tubeRadius * (ca * n1y + sa * n2y));
            m.positions.push_back(p[2] + tubeRadius * (ca * n1z + sa * n2z));
            m.uvs.push_back(static_cast<float>(i) / static_cast<float>(nSteps));
            m.uvs.push_back(static_cast<float>(s) / static_cast<float>(nSides));
        }
    }
    const int stride = nSides + 1;
    for (int i = 0; i < nSteps; ++i) {
        for (int s = 0; s < nSides; ++s) {
            const std::uint32_t i0 = static_cast<std::uint32_t>(i * stride + s);
            const std::uint32_t i1 = static_cast<std::uint32_t>((i + 1) * stride + s);
            const std::uint32_t i2 = static_cast<std::uint32_t>((i + 1) * stride + (s + 1));
            const std::uint32_t i3 = static_cast<std::uint32_t>(i * stride + (s + 1));
            m.indices.push_back(i0); m.indices.push_back(i1); m.indices.push_back(i2);
            m.indices.push_back(i0); m.indices.push_back(i2); m.indices.push_back(i3);
        }
    }
    return m;
}

std::uint32_t registerMesh(GeoArtDag& dag, MeshData& m, std::uint32_t artId) {
    m.nodeId = dag.createMesh3(Mesh3Desc{
        .positions = m.positions.data(),
        .vertexCount = static_cast<std::uint64_t>(m.positions.size() / 3),
        .indices = m.indices.data(),
        .triangleCount = static_cast<std::uint64_t>(m.indices.size() / 3),
    });
    dag.modifyArt(m.nodeId, artId);
    return m.nodeId;
}

Mat4dColMajor rotYTransform(double angleRad, double tx = 0.0, double ty = 0.0, double tz = 0.0) {
    const double c = std::cos(angleRad);
    const double s = std::sin(angleRad);
    return Mat4dColMajor{{
        c, 0.0, -s, 0.0,
        0.0, 1.0, 0.0, 0.0,
        s, 0.0, c, 0.0,
        tx, ty, tz, 1.0,
    }};
}

Mat4dColMajor translateTransform(double tx, double ty, double tz) {
    return Mat4dColMajor{{
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        tx, ty, tz, 1.0,
    }};
}

GpuImageHandle renderTypstLayer(GraphicsHub& hub,
                                GeoArtDag& dag,
                                const std::string& src,
                                std::uint32_t w,
                                std::uint32_t h) {
    SvgXDocument doc = createSVGXFromTypst(src, SvgXRect{0.0, 0.0, static_cast<double>(w), static_cast<double>(h)});
    doc.width = static_cast<double>(w);
    doc.height = static_cast<double>(h);
    const std::uint32_t node = dag.createSvgX(std::move(doc));
    return hub.cmdDraw(DrawRequest{.width = w, .height = h, .dag = &dag, .items = {{.nodeId = node}}});
}

struct ChapterHud {
    std::string badge;
    std::string title;
    std::string formula;
    std::string subtitle;
    std::string accent;
};

GpuImageHandle buildChapterHudImage(GraphicsHub& hub, GeoArtDag& dag, const ChapterHud& ch) {
    std::ostringstream o;
    o << "#set page(width: 470pt, height: 220pt, margin: 22pt, fill: rgb(\"#070d1ad9\"))\n"
      << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"), fill: rgb(\"#f8fafc\"))\n"
      << "#box(inset: (x: 11pt, y: 4pt), radius: 999pt, fill: rgb(\"" << ch.accent << "28\"), stroke: 1.2pt + rgb(\"" << ch.accent << "\"))[\n"
      << "  #text(size: 12pt, weight: \"bold\", fill: rgb(\"" << ch.accent << "\"))[" << ch.badge << "]\n"
      << "]\n"
      << "#v(10pt)\n"
      << "#text(size: 23pt, weight: \"bold\", fill: rgb(\"#ffffff\"))[" << ch.title << "]\n"
      << "#v(6pt)\n"
      << "#text(size: 14pt, weight: \"bold\", fill: rgb(\"" << ch.accent << "\"))[" << ch.formula << "]\n"
      << "#v(8pt)\n"
      << "#text(size: 13pt, fill: rgb(\"#cbd5e1\"))[" << ch.subtitle << "]\n";
    return renderTypstLayer(hub, dag, o.str(), 470, 220);
}

GpuImageHandle buildBottomCaption(GraphicsHub& hub, GeoArtDag& dag, const std::string& caption) {
    std::ostringstream o;
    o << "#set page(width: 960pt, height: 58pt, margin: 0pt, fill: none)\n"
      << "#set text(font: (\"HarmonyOS Sans SC\", \"Noto Sans CJK SC\"))\n"
      << "#align(center + horizon)[\n"
      << "  #box(inset: (x: 20pt, y: 8pt), radius: 10pt, fill: rgb(\"#050914dc\"), stroke: 1pt + rgb(\"#38bdf866\"))[\n"
      << "    #text(size: 18pt, weight: \"bold\", fill: rgb(\"#f8fafc\"))[" << caption << "]\n"
      << "  ]\n"
      << "]\n";
    return renderTypstLayer(hub, dag, o.str(), 960, 58);
}

struct CamShot {
    Vec3d eye;
    Vec3d target;
    double fov;
};

CamShot evalCameraFlythrough(double t) {
    // 0..3s: Establishing wide orbit diving toward the 270-deg cutaway
    // 3..6s: Low sweep along TF coils & climbing toward Central Solenoid
    // 6..9s: Close fly-in inside vacuum chamber orbiting glowing D-T plasma & helical field lines
    // 9..12s: Tracking fusion particles to blanket wall + dramatic hero pull-back
    auto lerpV = [](Vec3d a, Vec3d b, double f) -> Vec3d {
        return {a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, a.z + (b.z - a.z) * f};
    };
    auto blend = [&](const CamShot& a, const CamShot& b, double u) -> CamShot {
        const double f = easeInOutCubic(u);
        return {lerpV(a.eye, b.eye, f), lerpV(a.target, b.target, f), a.fov + (b.fov - a.fov) * f};
    };

    const CamShot s0{{7.6, 5.4, 7.2}, {0.0, 1.4, 0.0}, 42.0};
    const CamShot s1{{4.9, 2.9, 5.1}, {0.1, 1.45, 0.0}, 40.0};
    const CamShot s2{{5.6, 2.3, 2.2}, {0.2, 1.55, 0.0}, 40.0};
    const CamShot s3{{3.8, 3.8, 3.4}, {0.0, 1.65, 0.0}, 42.0};
    const CamShot s4{{4.1, 2.05, 4.1}, {0.6, 1.45, 0.3}, 42.0};
    const CamShot s5{{1.6, 2.15, 4.9}, {0.4, 1.45, 0.0}, 42.0};
    const CamShot s6{{4.6, 2.4, 4.8}, {0.5, 1.45, 0.1}, 42.0};
    const CamShot s7{{6.8, 3.9, 6.6}, {0.0, 1.45, 0.0}, 40.0};

    if (t < 3.0) return blend(s0, s1, t / 3.0);
    if (t < 4.6) return blend(s1, s2, (t - 3.0) / 1.6);
    if (t < 6.0) return blend(s2, s3, (t - 4.6) / 1.4);
    if (t < 7.6) return blend(s3, s4, (t - 6.0) / 1.6);
    if (t < 9.0) return blend(s4, s5, (t - 7.6) / 1.4);
    if (t < 10.4) return blend(s5, s6, (t - 9.0) / 1.4);
    return blend(s6, s7, (t - 10.4) / 1.6);
}

} // namespace

int main(int argc, char** argv) {
    const std::string outPath = (argc > 1) ? argv[1] : "exports/tokamak_cycles_video.mp4";
    std::filesystem::create_directories(std::filesystem::path(outPath).parent_path());

    GraphicsHub hub{};
    GeoArtDag dag;

    // 1. Load downloaded PolyHaven CC0 PBR textures
    const std::string texDir = "exports/tokamak_textures/";
    const std::uint32_t metalDiff = loadRawRgbaTexture(dag.art(), texDir + "metal_plate_diff.rgba", true);
    const std::uint32_t metalRough = loadRawRgbaTexture(dag.art(), texDir + "metal_plate_rough.rgba", false);
    const std::uint32_t metalNorm = loadRawRgbaTexture(dag.art(), texDir + "metal_plate_nor_gl.rgba", false);

    const std::uint32_t concDiff = loadRawRgbaTexture(dag.art(), texDir + "concrete_floor_02_diff.rgba", true);
    const std::uint32_t concRough = loadRawRgbaTexture(dag.art(), texDir + "concrete_floor_02_rough.rgba", false);
    const std::uint32_t concNorm = loadRawRgbaTexture(dag.art(), texDir + "concrete_floor_02_nor_gl.rgba", false);

    const std::uint32_t armorDiff = loadRawRgbaTexture(dag.art(), texDir + "rusty_metal_04_diff.rgba", true);
    const std::uint32_t armorRough = loadRawRgbaTexture(dag.art(), texDir + "rusty_metal_04_rough.rgba", false);
    const std::uint32_t armorNorm = loadRawRgbaTexture(dag.art(), texDir + "rusty_metal_04_nor_gl.rgba", false);

    // 2. Cycles PBR & Emissive Materials
    const std::uint32_t floorMat = dag.createArt(ArtPayload{
        makePbrCyclesMaterial(concDiff, concRough, concNorm, 0.05f, 8.0f, {0.42f, 0.45f, 0.50f}, 0.7f)});
    const std::uint32_t vesselSteelMat = dag.createArt(ArtPayload{
        makePbrCyclesMaterial(metalDiff, metalRough, metalNorm, 0.88f, 2.5f, {0.72f, 0.78f, 0.86f}, 0.55f)});
    const std::uint32_t tfCasingMat = dag.createArt(ArtPayload{
        makePbrCyclesMaterial(metalDiff, metalRough, metalNorm, 0.85f, 1.5f, {0.46f, 0.54f, 0.68f}, 0.45f)});
    const std::uint32_t copperCoilMat = dag.createArt(ArtPayload{
        makePbrCyclesMaterial(metalDiff, metalRough, metalNorm, 0.94f, 2.0f, {0.92f, 0.56f, 0.28f}, 0.35f)});
    const std::uint32_t blanketMat = dag.createArt(ArtPayload{
        makePbrCyclesMaterial(armorDiff, armorRough, armorNorm, 0.65f, 3.0f, {0.55f, 0.58f, 0.64f}, 0.75f)});
    const std::uint32_t plasmaCoreMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.92f, 0.32f, 0.85f, 1.0f},
        .roughness = 0.25f,
        .emissive = {0.88f, 0.24f, 0.72f},
        .emissiveIntensity = 2.4f,
    })});
    const std::uint32_t fieldLineMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.18f, 0.88f, 1.0f, 1.0f},
        .roughness = 0.1f,
        .emissive = {0.12f, 0.82f, 1.0f},
        .emissiveIntensity = 4.2f,
    })});
    const std::uint32_t alphaParticleMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {1.0f, 0.78f, 0.20f, 1.0f},
        .emissive = {1.0f, 0.68f, 0.12f},
        .emissiveIntensity = 5.5f,
    })});
    const std::uint32_t neutronMat = dag.createArt(ArtPayload{makeCyclesPrincipled({
        .baseColor = {0.25f, 0.95f, 1.0f, 1.0f},
        .emissive = {0.18f, 0.88f, 1.0f},
        .emissiveIntensity = 5.5f,
    })});

    // 3. Detailed Tokamak 3D Geometry
    // Floor + central pedestal
    const std::uint32_t floorId = dag.createBoxMesh3({.size = Point3d{26.0, 0.2, 26.0}, .centered = true});
    dag.modifyArt(floorId, floorMat);
    const std::uint32_t pedestalId = dag.createCylinderMesh3({
        .height = 0.28,
        .radiusLow = 4.4,
        .radiusHigh = 4.4,
        .circularSegments = 48,
        .centered = true,
        .axis = Axis3::Y,
    });
    dag.modifyArt(pedestalId, floorMat);

    // Cutaway Vacuum Vessel (outer shell + inner first-wall blanket armor)
    // Open front sector phi in [0.42*pi .. 1.92*pi] (270 deg) so camera sees inside clearly
    const double phiStart = 0.42 * kPi;
    const double phiEnd = 1.92 * kPi;
    MeshData vesselOuter = buildToroidalDChamber(2.25, 0.92, 1.42, 0.34, phiStart, phiEnd, 54, 32, 1.50, true);
    registerMesh(dag, vesselOuter, vesselSteelMat);

    MeshData blanketInner = buildToroidalDChamber(2.25, 0.82, 1.38, 0.34, phiStart + 0.02, phiEnd - 0.02, 54, 30, 1.50, false);
    registerMesh(dag, blanketInner, blanketMat);

    // Divertor cassette band at bottom of plasma chamber (inset from cutaway caps to avoid coplanar Z-fighting)
    MeshData divertorBand = buildToroidalDChamber(2.12, 0.24, 0.55, 0.0, phiStart + 0.015, phiEnd - 0.015, 48, 12, 0.50, true);
    registerMesh(dag, divertorBand, blanketMat);

    // Central Solenoid (CS) stacked column + vertical inner cylinder
    const std::uint32_t csCoreId = dag.createCylinderMesh3({
        .height = 3.1,
        .radiusLow = 0.62,
        .radiusHigh = 0.62,
        .circularSegments = 36,
        .centered = true,
        .axis = Axis3::Y,
    });
    dag.modifyArt(csCoreId, vesselSteelMat);
    const std::uint32_t csRingId = dag.createTorusMesh3({
        .majorRadius = 0.74,
        .minorRadius = 0.11,
        .circularSegments = 48,
        .axis = Axis3::Y,
    });
    dag.modifyArt(csRingId, copperCoilMat);

    // Single D-shaped TF coil template (instanced 14 times around 270 deg)
    MeshData tfCoil = buildSingleDCoil(2.25, 1.18, 1.52, 0.36, 0.11, 0.14, 48);
    registerMesh(dag, tfCoil, tfCasingMat);

    // 4 Poloidal Field (PF) horizontal ring coils (upper/lower inner & outer)
    const std::uint32_t pfOuterId = dag.createTorusMesh3({
        .majorRadius = 3.62,
        .minorRadius = 0.13,
        .circularSegments = 64,
        .axis = Axis3::Y,
    });
    dag.modifyArt(pfOuterId, copperCoilMat);
    const std::uint32_t pfMidId = dag.createTorusMesh3({
        .majorRadius = 3.25,
        .minorRadius = 0.11,
        .circularSegments = 64,
        .axis = Axis3::Y,
    });
    dag.modifyArt(pfMidId, tfCasingMat);

    // Equatorial diagnostic port + flange
    const std::uint32_t portTubeId = dag.createBoxMesh3({.size = Point3d{1.1, 0.44, 0.48}, .centered = true});
    dag.modifyArt(portTubeId, vesselSteelMat);

    // Glowing D-T Plasma Torus (full 360 deg!)
    MeshData plasmaTorus = buildToroidalDChamber(2.25, 0.36, 1.32, 0.30, 0.0, 2.0 * kPi, 72, 28, 1.50, false);
    registerMesh(dag, plasmaTorus, plasmaCoreMat);

    // 3 Helical Magnetic Field Line Tubes (safety factor q = 3.0)
    MeshData helix0 = buildHelicalFieldTube(2.25, 0.46, 1.32, 0.022, 0.0, 3.0, 1.50);
    MeshData helix1 = buildHelicalFieldTube(2.25, 0.46, 1.32, 0.022, 2.0 * kPi / 3.0, 3.0, 1.50);
    MeshData helix2 = buildHelicalFieldTube(2.25, 0.46, 1.32, 0.022, 4.0 * kPi / 3.0, 3.0, 1.50);
    registerMesh(dag, helix0, fieldLineMat);
    registerMesh(dag, helix1, fieldLineMat);
    registerMesh(dag, helix2, fieldLineMat);

    // Fusion reaction spheres (Alpha & Neutron)
    const std::uint32_t alphaSphereId = dag.createSphereMesh3({.radius = 0.065, .circularSegments = 16});
    dag.modifyArt(alphaSphereId, alphaParticleMat);
    const std::uint32_t neutronSphereId = dag.createSphereMesh3({.radius = 0.055, .circularSegments = 16});
    dag.modifyArt(neutronSphereId, neutronMat);

    // Studio & core lights
    static_cast<void>(dag.createLight(LightNode{
        .kind = LightKind::Point,
        .position = {6.0, 8.5, 6.0},
        .color = {0.95f, 0.97f, 1.0f},
        .intensity = 650000.0f,
    }));
    static_cast<void>(dag.createLight(LightNode{
        .kind = LightKind::Point,
        .position = {-5.5, 5.5, -4.5},
        .color = {0.55f, 0.78f, 1.0f},
        .intensity = 380000.0f,
    }));

    dag.evaluate();

    // 4. Pre-render crisp Typst HUD overlays
    const std::vector<ChapterHud> huds = {
        {
            .badge = "01 · 装置结构",
            .title = "D 型环形真空室与偏滤器",
            .formula = "Toroidal Vessel & Divertor",
            .subtitle = "270° 剖面展示：双层不锈钢真空壳、钨铜第一壁装甲与底部偏滤器靶板",
            .accent = "#38bdf8",
        },
        {
            .badge = "02 · 超导磁体",
            .title = "三组磁体协同构建磁笼",
            .formula = "TF (环向) + PF (极向) + CS (中心螺线管)",
            .subtitle = "18 组 D 型纵场线圈产生主环向磁场，中心螺线管感应上千万安培等离子体电流",
            .accent = "#f59e0b",
        },
        {
            .badge = "03 · 螺旋磁约束",
            .title = "1.5 亿°C 螺旋磁力线约束",
            .formula = "q ≈ 3  ·  Helical Magnetic Flux",
            .subtitle = "环向场与极向场合成螺旋磁力线，使高温氘氚等离子体悬浮而不触碰壁面",
            .accent = "#e879f9",
        },
        {
            .badge = "04 · 聚变释能",
            .title = "氘氚聚变反应与能量输出",
            .formula = "D + T  ->  He4 (3.5 MeV) + n (14.1 MeV)",
            .subtitle = "高能中子穿透磁笼轰击包层转化为热能，α 粒子留驻芯部维持自持燃烧",
            .accent = "#10b981",
        },
    };
    const std::vector<std::string> captions = {
        "托卡马克（Tokamak）的核心是一个超洁净的 D 型环形真空室与底部偏滤器",
        "外围环向场（TF）线圈、极向场（PF）线圈与中心螺线管共同编织出封闭磁笼",
        "磁场扭曲成螺旋磁力线，将 1.5 亿°C 的氘氚等离子体悬空约束在真空室中央",
        "氘核与氚核聚变释放 17.6 MeV 能量：中子击中包层发电，α 粒子继续加热等离子体",
    };

    std::vector<GpuImageHandle> hudImgs;
    std::vector<GpuImageHandle> capImgs;
    for (std::size_t i = 0; i < 4; ++i) {
        hudImgs.push_back(buildChapterHudImage(hub, dag, huds[i]));
        capImgs.push_back(buildBottomCaption(hub, dag, captions[i]));
    }

    const VideoEncoder enc = hub.createVideoEncoder(VideoEncodeConfig{
        .outputPath = outPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 16'000'000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

    std::cout << "Rendering " << kTotalFrames << " Cycles frames (720p30) -> " << outPath << "...\n";

    for (std::uint64_t f = 0; f < kTotalFrames; ++f) {
        const double tSec = static_cast<double>(f) / static_cast<double>(kFps);
        const int chIdx = std::min(3, static_cast<int>(tSec / 3.0));
        const double chTime = tSec - chIdx * 3.0;
        const CamShot cam = evalCameraFlythrough(tSec);

        DrawRequest req{};
        req.width = kWidth;
        req.height = kHeight;
        req.dag = &dag;
        req.rayTraceSamples = 12;
        req.rayTraceMaxBounces = 4;
        req.rayTraceDenoise = true;
        req.clearColor = {0.03f, 0.05f, 0.10f, 1.0f};
        req.camera.eye = cam.eye;
        req.camera.target = cam.target;
        req.camera.fovDegrees = cam.fov;

        // Floor & pedestal
        req.items.push_back({.nodeId = floorId, .modelMatrixColMajor = translateTransform(0.0, -0.1, 0.0)});
        req.items.push_back({.nodeId = pedestalId, .modelMatrixColMajor = translateTransform(0.0, 0.14, 0.0)});

        // Cutaway vacuum vessel, blanket, divertor
        req.items.push_back({.nodeId = vesselOuter.nodeId, .customUvs = vesselOuter.uvs});
        req.items.push_back({.nodeId = blanketInner.nodeId, .customUvs = blanketInner.uvs});
        req.items.push_back({.nodeId = divertorBand.nodeId, .customUvs = divertorBand.uvs});

        // Central Solenoid core + 7 stacked copper coil rings
        req.items.push_back({.nodeId = csCoreId, .modelMatrixColMajor = translateTransform(0.0, 1.55, 0.0)});
        for (int r = 0; r < 7; ++r) {
            const double ry = 0.45 + r * 0.36;
            req.items.push_back({.nodeId = csRingId, .modelMatrixColMajor = translateTransform(0.0, ry, 0.0)});
        }

        // 14 visible TF D-coils along the 270-deg cutaway arc
        for (int c = 0; c < 14; ++c) {
            const double phi = phiStart + (static_cast<double>(c) / 13.0) * (phiEnd - phiStart);
            req.items.push_back({
                .nodeId = tfCoil.nodeId,
                .modelMatrixColMajor = rotYTransform(-phi, 0.0, 1.50, 0.0),
                .customUvs = tfCoil.uvs,
            });
        }

        // 4 PF horizontal ring coils
        req.items.push_back({.nodeId = pfOuterId, .modelMatrixColMajor = translateTransform(0.0, 0.55, 0.0)});
        req.items.push_back({.nodeId = pfOuterId, .modelMatrixColMajor = translateTransform(0.0, 2.45, 0.0)});
        req.items.push_back({.nodeId = pfMidId, .modelMatrixColMajor = translateTransform(0.0, 0.05, 0.0)});
        req.items.push_back({.nodeId = pfMidId, .modelMatrixColMajor = translateTransform(0.0, 2.95, 0.0)});

        // 4 Radial diagnostic/NBI ports
        for (int p = 0; p < 4; ++p) {
            const double phi = phiStart + (0.18 + 0.21 * p) * (phiEnd - phiStart);
            const double px = 3.25 * std::cos(phi);
            const double pz = 3.25 * std::sin(phi);
            req.items.push_back({
                .nodeId = portTubeId,
                .modelMatrixColMajor = rotYTransform(-phi, px, 1.50, pz),
            });
        }

        // Plasma torus + rotating helical magnetic field lines
        req.items.push_back({.nodeId = plasmaTorus.nodeId, .customUvs = plasmaTorus.uvs});
        const double helixSpin = tSec * 0.55;
        req.items.push_back({.nodeId = helix0.nodeId, .modelMatrixColMajor = rotYTransform(helixSpin), .customUvs = helix0.uvs});
        req.items.push_back({.nodeId = helix1.nodeId, .modelMatrixColMajor = rotYTransform(helixSpin), .customUvs = helix1.uvs});
        req.items.push_back({.nodeId = helix2.nodeId, .modelMatrixColMajor = rotYTransform(helixSpin), .customUvs = helix2.uvs});

        // Chapter 3 & 4: energetic D-T reaction alpha & neutron particles flying outward
        if (tSec >= 6.0) {
            for (int k = 0; k < 10; ++k) {
                const double phase = std::fmod(tSec * 0.9 + k * 0.1, 1.0);
                const double phi = 0.08 * kPi + k * 0.34;
                const double rOut = 2.25 + phase * 0.85;
                const double yOut = 1.50 + std::sin(k * 1.7) * phase * 0.55;
                req.items.push_back({
                    .nodeId = (k % 2 == 0) ? neutronSphereId : alphaSphereId,
                    .modelMatrixColMajor = translateTransform(rOut * std::cos(phi), yOut, rOut * std::sin(phi)),
                });
            }
        }

        const GpuImageHandle cyclesFrame = hub.cmdDraw(req);

        // Composite crisp Typst HUD + subtitle over the Cycles render
        const float hudAlpha = static_cast<float>(easeOutCubic(chTime / 0.45));
        std::vector<BlendLayer> overlays;
        overlays.push_back(BlendLayer{
            .image = hudImgs[static_cast<std::size_t>(chIdx)],
            .destTopLeftX = 32.0f,
            .destTopLeftY = 28.0f,
            .opacity = hudAlpha,
            .borderRadius = 18.0f,
            .borderWidth = 1.5f,
            .borderColor = {0.22f, 0.74f, 0.97f, 0.55f * hudAlpha},
            .shadowColor = {0.0f, 0.0f, 0.0f, 0.45f * hudAlpha},
            .shadowBlur = 16.0f,
        });
        overlays.push_back(BlendLayer{
            .image = capImgs[static_cast<std::size_t>(chIdx)],
            .destTopLeftX = 160.0f,
            .destTopLeftY = 636.0f,
            .opacity = 1.0f,
        });

        const GpuImageHandle comp = hub.cmdBlendImages(cyclesFrame, overlays, kWidth, kHeight);
        if (f == 45 || f == 135 || f == 225 || f == 315) {
            const int snapIdx = static_cast<int>(f / 90U) + 1;
            hub.exportPng(comp, "exports/tokamak_preview_0" + std::to_string(snapIdx) + ".png");
        }
        hub.cmdEncodeVideoFrame(enc, comp, static_cast<std::int64_t>(f));
        hub.submitAndReclaim();
    }

    std::cout << "Tokamak Cycles video exported successfully: " << outPath << "\n";
    return 0;
}
