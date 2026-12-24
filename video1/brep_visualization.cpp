import std;
import stucanvas;

namespace {

using namespace stucanvas::art;
using namespace stucanvas::modeling;
using namespace stucanvas::graphics;
using namespace stucanvas::svgx;

constexpr std::uint32_t kWidth = 1280;
constexpr std::uint32_t kHeight = 720;
constexpr std::uint32_t kFps = 30;
constexpr int kTotalFrames = 720; // 24 seconds, continuous zero-hard-cut animation
constexpr double kPi = 3.14159265358979323846;

double clamp01(double v) { return std::clamp(v, 0.0, 1.0); }
double smooth01(double t) {
    const double x = clamp01(t);
    return x * x * (3.0 - 2.0 * x);
}
double easeInOutCubic(double t) {
    const double x = clamp01(t);
    return (x < 0.5) ? (4.0 * x * x * x) : (1.0 - std::pow(-2.0 * x + 2.0, 3.0) * 0.5);
}

Mat4dColMajor mulMat(const Mat4dColMajor& a, const Mat4dColMajor& b) {
    Mat4dColMajor out{};
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) {
                s += a.cols[static_cast<std::size_t>(k * 4 + row)] *
                     b.cols[static_cast<std::size_t>(col * 4 + k)];
            }
            out.cols[static_cast<std::size_t>(col * 4 + row)] = s;
        }
    }
    return out;
}

Mat4dColMajor makeLookAt(Vec3d eye, Vec3d target, Vec3d up) {
    double fx = target.x - eye.x, fy = target.y - eye.y, fz = target.z - eye.z;
    const double fl = std::max(1e-9, std::sqrt(fx * fx + fy * fy + fz * fz));
    fx /= fl; fy /= fl; fz /= fl;
    // s = normalize(f x up)
    double sx = fy * up.z - fz * up.y;
    double sy = fz * up.x - fx * up.z;
    double sz = fx * up.y - fy * up.x;
    const double sl = std::max(1e-9, std::sqrt(sx * sx + sy * sy + sz * sz));
    sx /= sl; sy /= sl; sz /= sl;
    // u = s x f
    const double ux = sy * fz - sz * fy;
    const double uy = sz * fx - sx * fz;
    const double uz = sx * fy - sy * fx;
    return Mat4dColMajor{{
        sx, ux, -fx, 0.0,
        sy, uy, -fy, 0.0,
        sz, uz, -fz, 0.0,
        -(sx * eye.x + sy * eye.y + sz * eye.z),
        -(ux * eye.x + uy * eye.y + uz * eye.z),
        (fx * eye.x + fy * eye.y + fz * eye.z),
        1.0,
    }};
}

Mat4dColMajor makePerspective(double fovDeg, double aspect, double zNear, double zFar) {
    const double f = 1.0 / std::tan(fovDeg * 0.5 * kPi / 180.0);
    const double nf = 1.0 / (zNear - zFar);
    return Mat4dColMajor{{
        f / aspect, 0.0, 0.0, 0.0,
        0.0, -f, 0.0, 0.0, // Vulkan Y-down clip
        0.0, 0.0, zFar * nf, -1.0,
        0.0, 0.0, zNear * zFar * nf, 0.0,
    }};
}

Mat4dColMajor makeTRS(double tx, double ty, double tz, double rotY, double rotX, double scale) {
    const double cy = std::cos(rotY), sy = std::sin(rotY);
    const double cx = std::cos(rotX), sx = std::sin(rotX);
    return Mat4dColMajor{{
        cy * scale, 0.0, -sy * scale, 0.0,
        sy * sx * scale, cx * scale, cy * sx * scale, 0.0,
        sy * cx * scale, -sx * scale, cy * cx * scale, 0.0,
        tx, ty, tz, 1.0,
    }};
}

std::uint32_t makeFormulaSvgX(GeoArtDag& dag, std::string_view typstFormula) {
    std::ostringstream o;
    o << "#set page(width: 1280pt, height: 720pt, margin: 0pt, fill: none)\n"
      << "#set text(size: 32pt, fill: rgb(\"#e2f1ff\"))\n"
      << "#place(top + center, dy: 34pt, block[" << typstFormula << "])\n";
    return dag.createSvgX(createSVGXFromTypst({
        .typstSourceOrPath = o.str(),
        .targetCanvasRect = SvgXRect{0.0, 0.0, static_cast<double>(kWidth), static_cast<double>(kHeight)},
    }));
}

// Build a 3D SCanvas floor grid & coordinate axes
std::uint32_t build3DGridSCanvas(GeoArtDag& dag) {
    std::vector<VectorPath3dDesc> paths;
    const VectorPathStyle gridStyle{.stroke = SvgXColor{36, 74, 112, 165}, .strokeWidth = 1.4};
    for (int i = -6; i <= 6; ++i) {
        const double v = static_cast<double>(i) * 0.75;
        paths.push_back({.segments = {
            {.verb = VectorPathVerb::MoveTo, .p0 = {v, -1.25, -4.5}},
            {.verb = VectorPathVerb::LineTo, .p0 = {v, -1.25, 4.5}},
        }, .style = gridStyle});
        paths.push_back({.segments = {
            {.verb = VectorPathVerb::MoveTo, .p0 = {-4.5, -1.25, v}},
            {.verb = VectorPathVerb::LineTo, .p0 = {4.5, -1.25, v}},
        }, .style = gridStyle});
    }
    const VectorPathStyle xAxis{.stroke = SvgXColor{239, 68, 68, 220}, .strokeWidth = 2.4};
    const VectorPathStyle yAxis{.stroke = SvgXColor{34, 197, 94, 220}, .strokeWidth = 2.4};
    const VectorPathStyle zAxis{.stroke = SvgXColor{56, 189, 248, 220}, .strokeWidth = 2.4};
    paths.push_back({.segments = {{.verb = VectorPathVerb::MoveTo, .p0 = {0, -1.25, 0}}, {.verb = VectorPathVerb::LineTo, .p0 = {2.2, -1.25, 0}}}, .style = xAxis});
    paths.push_back({.segments = {{.verb = VectorPathVerb::MoveTo, .p0 = {0, -1.25, 0}}, {.verb = VectorPathVerb::LineTo, .p0 = {0, 1.4, 0}}}, .style = yAxis});
    paths.push_back({.segments = {{.verb = VectorPathVerb::MoveTo, .p0 = {0, -1.25, 0}}, {.verb = VectorPathVerb::LineTo, .p0 = {0, -1.25, 2.2}}}, .style = zAxis});
    return dag.createSCanvas({.paths = std::move(paths)});
}

// Build the 12 explicit B-Rep edges of a [-h, h]^3 cube as a 3D SCanvas for progressive stroke drawing
std::uint32_t buildCubeEdgesSCanvas(GeoArtDag& dag, double h) {
    const std::array<Point3d, 8> v = {
        Point3d{-h, -h, -h}, Point3d{h, -h, -h}, Point3d{h, h, -h}, Point3d{-h, h, -h},
        Point3d{-h, -h,  h}, Point3d{h, -h,  h}, Point3d{h, h,  h}, Point3d{-h, h,  h},
    };
    const std::array<std::pair<int, int>, 12> edges = {{
        {0, 1}, {1, 2}, {2, 3}, {3, 0},
        {4, 5}, {5, 6}, {6, 7}, {7, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7},
    }};
    std::vector<VectorPath3dDesc> paths;
    const VectorPathStyle edgeStyle{.stroke = SvgXColor{56, 220, 255, 255}, .strokeWidth = 3.2};
    for (const auto& [a, b] : edges) {
        paths.push_back({.segments = {
            {.verb = VectorPathVerb::MoveTo, .p0 = v[static_cast<std::size_t>(a)]},
            {.verb = VectorPathVerb::LineTo, .p0 = v[static_cast<std::size_t>(b)]},
        }, .style = edgeStyle});
    }
    return dag.createSCanvas({.paths = std::move(paths)});
}

// Build a single quad face mesh (for exploding the 6 B-Rep faces outward along face normals!)
std::uint32_t buildFacePlateMesh(GeoArtDag& dag, double half, std::array<double, 3> n, std::array<double, 3> u, std::array<double, 3> v) {
    std::vector<double> pos;
    auto pushP = [&](double su, double sv) {
        pos.push_back(n[0] * half + u[0] * su * half + v[0] * sv * half);
        pos.push_back(n[1] * half + u[1] * su * half + v[1] * sv * half);
        pos.push_back(n[2] * half + u[2] * su * half + v[2] * sv * half);
    };
    pushP(-1, -1); pushP(1, -1); pushP(1, 1); pushP(-1, 1);
    const std::array<std::uint32_t, 6> idx = {0, 1, 2, 0, 2, 3};
    return dag.createMesh3({.positions = pos.data(), .vertexCount = 4, .indices = idx.data(), .triangleCount = 2});
}

} // namespace

int main(int argc, char** argv) try {
    const std::string outPath = (argc > 1) ? argv[1] : "video1/brep_visualization.mp4";
    std::filesystem::create_directories(std::filesystem::path(outPath).parent_path());

    GraphicsHub hub({.enableValidation = false});
    GeoArtDag dag;

    // 1. Dark blueprint background & 3D SCanvas grid
    const auto emptyCanvas = dag.createSCanvas({});
    const auto bgImg = hub.cmdDraw({.width = kWidth, .height = kHeight, .dag = &dag,
        .items = {{.nodeId = emptyCanvas}}, .clearColor = {0.035f, 0.055f, 0.095f, 1.0f}});

    const auto gridCanvas = build3DGridSCanvas(dag);
    const auto gridWrite = dag.createSCanvasWrite({.scanvasNodeId = gridCanvas, .config = {
        .strokeRatio = 1.0, .order = SvgXWriteOrder::Staggered, .strokeEasing = SvgXWriteEasing::EaseOutCubic,
    }});

    // 2. Minimal Typst Formulas with smooth SCanvasMorph transitions (zero hard cuts!)
    const auto f1Src = makeFormulaSvgX(dag, "$text(\"B-Rep\") : V - E + F = 2$");
    const auto f2Src = makeFormulaSvgX(dag, "$V - E + F = 2(1 - g)$");
    const auto f3Src = makeFormulaSvgX(dag, "$S = (A union B) without C$");
    const auto f4Src = makeFormulaSvgX(dag, "$text(\"Fillet\")(E, r) -> G^1$");

    const auto f1Write = dag.createSvgXWrite({.svgxNodeId = f1Src, .config = {
        .strokeRatio = 0.65, .order = SvgXWriteOrder::Staggered, .strokeEasing = SvgXWriteEasing::EaseOutCubic,
    }});
    const auto morph12 = dag.createSCanvasMorph({.sourceSvgXNodeId = f1Src, .targetSvgXNodeId = f2Src});
    const auto morph23 = dag.createSCanvasMorph({.sourceSvgXNodeId = f2Src, .targetSvgXNodeId = f3Src});
    const auto morph34 = dag.createSCanvasMorph({.sourceSvgXNodeId = f3Src, .targetSvgXNodeId = f4Src});

    // 3. Act 1 B-Rep Topology Anatomy: Vertices (V), Edges (E), Exploding Faces (F)
    constexpr double kCubeH = 0.72;
    std::vector<Point3d> cubeVerts;
    for (double x : {-kCubeH, kCubeH}) {
        for (double y : {-kCubeH, kCubeH}) {
            for (double z : {-kCubeH, kCubeH}) {
                cubeVerts.push_back({x, y, z});
            }
        }
    }
    const auto vertSphere = dag.createSphereMesh3({.radius = 0.055, .circularSegments = 16});
    dag.modifyArt(vertSphere, dag.createArt(ArtPayload{VectorArtNode{
        .primaryColor = {1.0f, 0.82f, 0.25f, 1.0f},
        .shadingMode = VectorShadingMode::Unlit,
        .enableLighting = false,
    }}));

    const auto cubeEdgesCanvas = buildCubeEdgesSCanvas(dag, kCubeH);
    const auto cubeEdgesWrite = dag.createSCanvasWrite({.scanvasNodeId = cubeEdgesCanvas, .config = {
        .strokeRatio = 1.0, .order = SvgXWriteOrder::Staggered, .strokeEasing = SvgXWriteEasing::EaseInOutCubic,
    }});

    struct FaceSpec { std::array<double, 3> n, u, v; std::uint32_t meshId; };
    std::array<FaceSpec, 6> cubeFaces = {{
        {{ 1, 0, 0}, {0, 1, 0}, {0, 0, 1}, 0},
        {{-1, 0, 0}, {0, 1, 0}, {0, 0,-1}, 0},
        {{ 0, 1, 0}, {1, 0, 0}, {0, 0,-1}, 0},
        {{ 0,-1, 0}, {1, 0, 0}, {0, 0, 1}, 0},
        {{ 0, 0, 1}, {1, 0, 0}, {0, 1, 0}, 0},
        {{ 0, 0,-1}, {-1,0, 0}, {0, 1, 0}, 0},
    }};
    const auto faceStyle = dag.createArt(ArtPayload{VectorArtNode{
        .primaryColor = {0.14f, 0.56f, 0.88f, 0.42f},
        .secondaryColor = {0.45f, 0.90f, 1.0f, 0.95f},
        .shadingMode = VectorShadingMode::TwoSided,
        .enableLighting = true,
        .wireframeOverlay = true,
        .depthWrite = false,
    }});
    for (auto& fc : cubeFaces) {
        fc.meshId = buildFacePlateMesh(dag, kCubeH, fc.n, fc.u, fc.v);
        dag.modifyArt(fc.meshId, faceStyle);
    }

    // 4. Act 2 Analytic B-Rep Solids (Sphere, Cylinder, Torus g=1) tessellated from true OpenCASCADE B-Rep!
    auto makeScanvasStyle = [&](std::array<float, 4> fill, std::array<float, 4> wire) {
        return dag.createArt(ArtPayload{VectorArtNode{
            .primaryColor = fill,
            .secondaryColor = wire,
            .shadingMode = VectorShadingMode::TwoSided,
            .enableLighting = true,
            .wireframeOverlay = true,
        }});
    };

    const auto sphereBrep = dag.createBrepPrimitive({.kind = GeometryNodeKind::SphereBrep3, .origin = {0, 0, 0}, .a = 0.72});
    const auto sphereTess = dag.createTessellateBrep3({.brep = sphereBrep, .linearTolerance = 0.02, .angularTolerance = 0.25});
    dag.modifyArt(sphereTess, makeScanvasStyle({0.18f, 0.62f, 0.92f, 0.85f}, {0.65f, 0.92f, 1.0f, 0.85f}));

    const auto cylBrep = dag.createBrepPrimitive({.kind = GeometryNodeKind::CylinderBrep3, .origin = {0, 0, -0.75}, .a = 0.52, .b = 1.50});
    const auto cylTess = dag.createTessellateBrep3({.brep = cylBrep, .linearTolerance = 0.02, .angularTolerance = 0.25});
    dag.modifyArt(cylTess, makeScanvasStyle({0.95f, 0.55f, 0.18f, 0.85f}, {1.0f, 0.84f, 0.55f, 0.90f}));

    const auto torusBrep = dag.createTorusBrep3({.origin = {0, 0, 0}, .majorRadius = 0.72, .minorRadius = 0.28});
    const auto torusTess = dag.createTessellateBrep3({.brep = torusBrep, .linearTolerance = 0.02, .angularTolerance = 0.25});
    dag.modifyArt(torusTess, makeScanvasStyle({0.10f, 0.74f, 0.56f, 0.88f}, {0.58f, 1.0f, 0.85f, 0.90f}));

    // 5. Act 3 & Act 4 Real OpenCASCADE B-Rep CSG Boolean (Box \ Cylinder) + Fillet & Chamfer Edge Features!
    const auto csgBox = dag.createBoxBrep3({.minimum = {-0.75, -0.75, -0.75}, .maximum = {0.75, 0.75, 0.75}});
    const auto csgBoxTess = dag.createTessellateBrep3({.brep = csgBox, .linearTolerance = 0.02, .angularTolerance = 0.3});
    dag.modifyArt(csgBoxTess, makeScanvasStyle({0.20f, 0.56f, 0.88f, 0.78f}, {0.62f, 0.90f, 1.0f, 0.95f}));

    const auto csgCyl = dag.createBrepPrimitive({.kind = GeometryNodeKind::CylinderBrep3, .origin = {0, 0, -1.05}, .a = 0.46, .b = 2.10});
    const auto csgCylTess = dag.createTessellateBrep3({.brep = csgCyl, .linearTolerance = 0.02, .angularTolerance = 0.25});
    dag.modifyArt(csgCylTess, makeScanvasStyle({0.92f, 0.32f, 0.48f, 0.72f}, {1.0f, 0.72f, 0.82f, 0.95f}));

    const auto csgDiff = dag.createBrepBoolean3({.a = csgBox, .b = csgCyl, .operation = BooleanOperation::Difference});
    const auto csgDiffTess = dag.createTessellateBrep3({.brep = csgDiff, .linearTolerance = 0.015, .angularTolerance = 0.22});
    dag.modifyArt(csgDiffTess, makeScanvasStyle({0.24f, 0.66f, 0.95f, 0.90f}, {0.72f, 0.96f, 1.0f, 0.95f}));

    const auto filletBrep = dag.createBrepEdgeFeature({.brep = csgDiff, .kind = GeometryNodeKind::FilletBrep3, .amount = 0.08});
    const auto filletTess = dag.createTessellateBrep3({.brep = filletBrep, .linearTolerance = 0.012, .angularTolerance = 0.18});
    dag.modifyArt(filletTess, makeScanvasStyle({0.58f, 0.38f, 0.95f, 0.92f}, {0.88f, 0.78f, 1.0f, 0.95f}));

    const auto chamferBrep = dag.createBrepEdgeFeature({.brep = csgBox, .kind = GeometryNodeKind::ChamferBrep3, .amount = 0.18});
    const auto chamferTess = dag.createTessellateBrep3({.brep = chamferBrep, .linearTolerance = 0.015, .angularTolerance = 0.22});
    dag.modifyArt(chamferTess, makeScanvasStyle({0.95f, 0.62f, 0.18f, 0.90f}, {1.0f, 0.88f, 0.65f, 0.95f}));

    dag.evaluate();

    const VideoEncoder enc = hub.createVideoEncoder({
        .outputPath = outPath,
        .width = kWidth,
        .height = kHeight,
        .fps = kFps,
        .bitrate = 14'000'000,
        .gopSize = kFps,
        .codec = VideoCodecKind::H264,
    });

    const Mat4dColMajor proj = makePerspective(40.0, static_cast<double>(kWidth) / static_cast<double>(kHeight), 0.1, 60.0);

    std::cout << "Rendering " << kTotalFrames << " Scanvas B-Rep frames (720p30) -> " << outPath << "...\n";

    for (int f = 0; f < kTotalFrames; ++f) {
        const double t = static_cast<double>(f) / static_cast<double>(kFps);

        // Continuous smooth 3D camera orbit (ZERO hard cuts across all 24 seconds!)
        const double orbitAng = -0.55 + t * 0.34;
        const double camDist = 5.4 - 0.85 * std::sin(t * 0.35) + ((t > 18.0) ? 1.4 * smooth01((t - 18.0) / 3.0) : 0.0);
        const double camY = 1.65 + 0.75 * std::cos(t * 0.28);
        const Vec3d eye{camDist * std::sin(orbitAng), camY, camDist * std::cos(orbitAng)};
        const Mat4dColMajor vp = mulMat(proj, makeLookAt(eye, {0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}));

        auto draw3D = [&](std::vector<DrawItem> items) {
            return hub.cmdDraw({
                .width = kWidth,
                .height = kHeight,
                .dag = &dag,
                .items = std::move(items),
                .camera = {.eye = eye, .target = {0.0, 0.0, 0.0}},
                .viewProjectionMatrixColMajor = vp,
                .useExplicitViewProjection = true,
                .ambientColor = {0.42f, 0.48f, 0.58f},
                .clearColor = {0.0f, 0.0f, 0.0f, 0.0f},
            });
        };

        std::vector<BlendLayer> overlays;

        // Layer 1: Blueprint 3D Grid (writes in over 0..1.8s, stays continuously)
        dag.modifySCanvasWrite({.nodeId = gridWrite, .progress = smooth01(t / 1.8)});
        overlays.push_back({.image = draw3D({{.nodeId = gridWrite}}), .opacity = 0.85f});

        // Layer 2: Continuous Morphing Formula Header (no hard cuts!)
        GpuImageHandle formulaImg{};
        if (t < 5.0) {
            dag.modifySvgXWrite({.nodeId = f1Write, .progress = smooth01((t - 0.3) / 1.4)});
            formulaImg = hub.cmdDraw({.width = kWidth, .height = kHeight, .dag = &dag, .items = {{.nodeId = f1Write}}, .clearColor = {0, 0, 0, 0}});
        } else if (t < 10.0) {
            dag.modifySCanvasMorph({.nodeId = morph12, .progress = easeInOutCubic((t - 5.0) / 1.4)});
            formulaImg = hub.cmdDraw({.width = kWidth, .height = kHeight, .dag = &dag, .items = {{.nodeId = morph12}}, .clearColor = {0, 0, 0, 0}});
        } else if (t < 16.0) {
            dag.modifySCanvasMorph({.nodeId = morph23, .progress = easeInOutCubic((t - 10.0) / 1.4)});
            formulaImg = hub.cmdDraw({.width = kWidth, .height = kHeight, .dag = &dag, .items = {{.nodeId = morph23}}, .clearColor = {0, 0, 0, 0}});
        } else {
            dag.modifySCanvasMorph({.nodeId = morph34, .progress = easeInOutCubic((t - 16.0) / 1.4)});
            formulaImg = hub.cmdDraw({.width = kWidth, .height = kHeight, .dag = &dag, .items = {{.nodeId = morph34}}, .clearColor = {0, 0, 0, 0}});
        }
        overlays.push_back({.image = formulaImg, .opacity = 1.0f});

        // Act 1 (0..6.2s): Progressive B-Rep Cube Anatomy (V -> E -> Exploding F) fading smoothly out 5.0..6.2s
        if (t < 6.2) {
            const float act1Fade = static_cast<float>(1.0 - smooth01((t - 5.0) / 1.2));
            const double rot = t * 0.45;
            const double explode = (t > 2.6 && t < 5.0) ? (0.34 * std::sin(clamp01((t - 2.6) / 2.4) * kPi)) : 0.0;

            if (t > 0.3) {
                const float vOp = static_cast<float>(smooth01((t - 0.3) / 0.6)) * act1Fade;
                const Mat4dColMajor baseRot = makeTRS(0, 0, 0, rot, 0.25, 1.0);
                std::vector<DrawItem> vItems;
                for (const auto& vp3 : cubeVerts) {
                    vItems.push_back({.nodeId = vertSphere, .modelMatrixColMajor = mulMat(baseRot, makeTRS(vp3.x, vp3.y, vp3.z, 0, 0, 1.0))});
                }
                overlays.push_back({.image = draw3D(std::move(vItems)), .opacity = vOp});
            }
            if (t > 1.0) {
                dag.modifySCanvasWrite({.nodeId = cubeEdgesWrite, .progress = smooth01((t - 1.0) / 1.4)});
                overlays.push_back({.image = draw3D({{.nodeId = cubeEdgesWrite, .modelMatrixColMajor = makeTRS(0, 0, 0, rot, 0.25, 1.0)}}), .opacity = act1Fade});
            }
            if (t > 2.0) {
                const float fOp = static_cast<float>(smooth01((t - 2.0) / 0.8)) * act1Fade;
                std::vector<DrawItem> faceItems;
                const Mat4dColMajor baseRot = makeTRS(0, 0, 0, rot, 0.25, 1.0);
                for (const auto& fc : cubeFaces) {
                    const Mat4dColMajor off = makeTRS(fc.n[0] * explode, fc.n[1] * explode, fc.n[2] * explode, 0, 0, 1.0);
                    faceItems.push_back({.nodeId = fc.meshId, .modelMatrixColMajor = mulMat(baseRot, off)});
                }
                overlays.push_back({.image = draw3D(std::move(faceItems)), .opacity = fOp});
            }
        }

        // Act 2 (5.0..11.2s): Analytic B-Rep Carousel (Sphere, Cylinder, Torus g=1)
        if (t >= 5.0 && t < 11.2) {
            const double inT = smooth01((t - 5.0) / 1.2);
            const double outT = 1.0 - smooth01((t - 10.0) / 1.2);
            const float op = static_cast<float>(inT * outT);
            const double sc = 0.25 + 0.75 * inT * (0.4 + 0.6 * outT);
            const double spin = (t - 5.0) * 0.75;
            const double rCar = 1.75;
            std::vector<DrawItem> items = {
                {.nodeId = sphereTess, .modelMatrixColMajor = makeTRS(rCar * std::cos(spin), 0.1, rCar * std::sin(spin), spin, 0.3, sc)},
                {.nodeId = cylTess, .modelMatrixColMajor = makeTRS(rCar * std::cos(spin + 2.094), 0.1, rCar * std::sin(spin + 2.094), spin, 0.5, sc)},
                {.nodeId = torusTess, .modelMatrixColMajor = makeTRS(rCar * std::cos(spin + 4.188), 0.1, rCar * std::sin(spin + 4.188), spin, 0.7, sc)},
            };
            overlays.push_back({.image = draw3D(std::move(items)), .opacity = op});
        }

        // Act 3 (10.0..17.2s): CSG Boolean Collision & Live Difference Solid (Box \ Cylinder)
        if (t >= 10.0 && t < 17.2) {
            const double inT = smooth01((t - 10.0) / 1.0);
            const double mergeT = easeInOutCubic((t - 10.6) / 1.8); // 0 -> 1 as operands meet
            const double boolSwap = smooth01((t - 12.4) / 0.9);
            const double outT = 1.0 - smooth01((t - 16.0) / 1.2);
            const double rot = (t - 10.0) * 0.55;

            if (boolSwap < 0.99) {
                const double sep = 1.65 * (1.0 - mergeT);
                const float opOperands = static_cast<float>(inT * (1.0 - boolSwap));
                overlays.push_back({
                    .image = draw3D({
                        {.nodeId = csgBoxTess, .modelMatrixColMajor = makeTRS(-sep, 0.0, 0.0, rot * 0.4, 0.2, 1.0)},
                        {.nodeId = csgCylTess, .modelMatrixColMajor = makeTRS(sep, 0.0, 0.0, rot * 0.4, 0.2, 1.0)},
                    }),
                    .opacity = opOperands,
                });
            }
            if (boolSwap > 0.01) {
                const float opDiff = static_cast<float>(boolSwap * outT);
                overlays.push_back({
                    .image = draw3D({{.nodeId = csgDiffTess, .modelMatrixColMajor = makeTRS(0.0, 0.0, 0.0, rot, 0.35, 1.05)}}),
                    .opacity = opDiff,
                });
            }
        }

        // Act 4 (16.0..24.0s): Live modifyBrepEdgeFeature Fillet G1 Animation + Grand B-Rep Gallery Pull-Back
        if (t >= 16.0) {
            const double inT = smooth01((t - 16.0) / 1.2);
            const double spread = easeInOutCubic((t - 18.2) / 2.2);
            const double rot = (t - 16.0) * 0.60;
            // Live in-place B-Rep Fillet radius animation (0.02 -> 0.11) via modifyBrepEdgeFeature!
            if (t < 18.4 && (f % 3 == 0)) {
                const double rFillet = 0.02 + 0.09 * smooth01((t - 16.0) / 2.2);
                dag.modifyBrepEdgeFeature({.nodeId = filletBrep, .amount = rFillet});
                dag.evaluate();
            }
            std::vector<DrawItem> items;
            // Center Filleted CSG Solid
            items.push_back({.nodeId = filletTess, .modelMatrixColMajor = makeTRS(0.0, 0.05, 0.0, rot, 0.35, 1.05)});
            // Flanking B-Rep solids smoothly glide outward during hero pull-back
            if (spread > 0.01) {
                const double sx = 2.15 * spread;
                items.push_back({.nodeId = chamferTess, .modelMatrixColMajor = makeTRS(-sx, 0.0, 0.35 * spread, -rot, 0.3, 0.82 * spread)});
                items.push_back({.nodeId = torusTess, .modelMatrixColMajor = makeTRS(sx, 0.0, -0.35 * spread, rot * 1.2, 0.6, 0.90 * spread)});
            }
            overlays.push_back({.image = draw3D(std::move(items)), .opacity = static_cast<float>(inT)});
        }

        const auto frame = hub.cmdBlendImages(bgImg, overlays, kWidth, kHeight);
        if (f == 90 || f == 220 || f == 410 || f == 630) {
            const int idx = (f == 90) ? 1 : (f == 220) ? 2 : (f == 410) ? 3 : 4;
            hub.exportPng(frame, "build-clang-cycles/brep_preview_0" + std::to_string(idx) + ".png");
        }
        hub.cmdEncodeVideoFrame(enc, frame, f);
        hub.submitAndReclaim();
    }

    std::cout << "Scanvas B-Rep visualization exported: " << outPath << "\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << "Error: " << e.what() << "\n";
    return 1;
}
