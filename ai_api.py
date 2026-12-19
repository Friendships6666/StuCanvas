#!/usr/bin/env python3
"""
StuCanvas-Reborn For-AI Funnel API Discovery Tool.

Supports blind-guess natural keywords (Chinese & English), multi-stage funnel
filtering (--domain, --backend, --dim), exact struct/function lookup from
live `src/*.cppm` headers, minimal runnable recipes, and explicit `null` when
a capability does not exist.

Usage:
  python3 ai_api.py find "火焰 烟雾"
  python3 ai_api.py find "cube" --domain geometry --kind mesh
  python3 ai_api.py show volume_fire_smoke_flow2
  python3 ai_api.py struct VolumeMaterialNode
  python3 ai_api.py list
"""

from __future__ import annotations

import argparse
import glob
import json
import os
import re
import sys
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
CPPM_FILES = sorted(ROOT.glob("src/*.cppm"))

# ---------------------------------------------------------------------------
# Curated Funnel Recipes: massive synonyms -> exact entry APIs + minimal code
# ---------------------------------------------------------------------------
RECIPES: list[dict[str, Any]] = [
    {
        "id": "volume_fire_smoke_flow2",
        "domain": "physics+graphics",
        "kind": "volume",
        "backend": "nvflow2+cycles",
        "title": "NVIDIA Flow 2 实时火焰/燃烧/烟雾模拟 + Cycles 黑体辐射体积渲染",
        "keywords": [
            "fire", "flame", "smoke", "combustion", "burn", "explosion", "torch",
            "nvflow", "flow2", "fluid", "gas", "plume", "blackbody", "heat", "temperature",
            "火焰", "火", "烟雾", "燃烧", "流体", "爆炸", "黑体", "体积火", "热气流",
        ],
        "entry_apis": [
            "stucanvas::physics::FluidWorld3D",
            "FluidWorld3D::addSphereEmitter",
            "FluidWorld3D::step",
            "FluidWorld3D::readbackVoxelGrid",
            "GeoArtDag::createVolumeGrid3",
            "GeoArtDag::modifyVolumeGrid3",
            "GeoArtDag::modifyArt",
            "stucanvas::art::VolumeMaterialNode",
            "GraphicsHub::draw",
        ],
        "gotchas": [
            "FluidWorld3D::readbackVoxelGrid(maxDim) returns native (z*H + y)*W + x layout; pass directly to modifyVolumeGrid3.",
            "Do NOT clamp Temperature > 1.0; Cycles PrincipledVolume blackbody uses temperatureScaleKelvin (Kelvin, e.g. 2800-3600).",
            "For sharp non-grainy fire, use cellSizeMeters <= 0.015, stepSize ~ cellSizeMeters*0.5, and rayTraceSamples >= 48.",
            "Always call hub.submitAndReclaim() once per frame in animation loops.",
        ],
        "recipe": """import stucanvas;
using namespace stucanvas::physics;
using namespace stucanvas::geometry;
using namespace stucanvas::art;
using namespace stucanvas::graphics;

FluidWorld3D fluid({.cellSizeMeters = 0.015, .maxBlocks = 8192, .vorticityStrength = 8.0, .combustionEnabled = true});
auto emitter = fluid.addSphereEmitter({.position = {0, -0.45, 0}, .radius = 0.14, .velocity = {0, 3.5, 0}, .temperature = 1.6, .fuel = 1.4});
fluid.step(1.0 / 60.0);
FluidVoxelGrid vox = fluid.readbackVoxelGrid(192);

GeoArtDag dag;
auto volId = dag.createVolumeGrid3({
    .width = vox.width, .height = vox.height, .depth = vox.depth,
    .boundsMin = {vox.boundsMin[0], vox.boundsMin[1], vox.boundsMin[2]},
    .boundsMax = {vox.boundsMax[0], vox.boundsMax[1], vox.boundsMax[2]},
    .density = vox.smoke, .temperature = vox.temperature, .flame = vox.burn,
});
dag.modifyArt(volId, ArtPayload{VolumeMaterialNode{
    .densityScale = 4.0f, .anisotropy = 0.4f, .blackbodyIntensity = 20.0f, .temperatureScaleKelvin = 2800.0f, .stepSize = 0.008f
}});
auto img = hub.draw({.width = 1280, .height = 720, .dag = &dag, .items = {{.nodeId = volId}}, .rayTraceSamples = 64, .rayTraceDenoise = true});
hub.submitAndReclaim();""",
    },
    {
        "id": "volume_vdb_cloud_nebula",
        "domain": "geometry+graphics",
        "kind": "volume",
        "backend": "openvdb+cycles",
        "title": "OpenVDB 3D 体积渲染（积云银边散射/星云自发光/次表面晶格/SDF体素操作）",
        "keywords": [
            "volume", "vdb", "openvdb", "cloud", "cumulus", "nebula", "fog", "mist",
            "sss", "subsurface", "jade", "ice", "scattering", "anisotropy", "levelset",
            "体积", "体积云", "积云", "星云", "雾", "散射", "次表面", "玉石", "冰雕",
        ],
        "entry_apis": [
            "GeometryGraph::createVolumeGrid3",
            "GeometryGraph::createVolumeSphere3",
            "GeometryGraph::createVolumeBox3",
            "GeometryGraph::createVolumeBoolean3",
            "GeometryGraph::createVolumeSdfToFog3",
            "GeometryGraph::createMeshToVolume3",
            "stucanvas::art::VolumeMaterialNode",
        ],
        "gotchas": [
            "VolumeMaterialNode is ONLY rendered by Cycles (GraphicsHub::draw); Filament rejects Volume3d.",
            "All items in a single hub.draw() call must belong to the same render engine (no mixing Cycles + Filament + SvgX).",
            "density/temperature/flame buffers in VolumeGrid3Desc use flat index (z * height + y) * width + x.",
        ],
        "recipe": """import stucanvas;
GeoArtDag dag;
auto vol = dag.createVolumeGrid3({
    .width = 128, .height = 128, .depth = 128,
    .boundsMin = {-1.0, -1.0, -1.0}, .boundsMax = {1.0, 1.0, 1.0},
    .fieldKind = VolumeFieldKind::Fog,
    .density = densityVec, // size = 128*128*128
});
dag.modifyArt(vol, ArtPayload{VolumeMaterialNode{.densityScale = 6.0f, .anisotropy = 0.72f, .stepSize = 0.012f}});
auto img = hub.draw({.width = 1280, .height = 720, .dag = &dag, .items = {{.nodeId = vol}}, .rayTraceSamples = 64});""",
    },
    {
        "id": "plot_interval_scatter",
        "domain": "geometry",
        "kind": "pointcloud",
        "backend": "stuplot+tbb",
        "title": "区间算术隐式/参数方程函数绘图（输出抗奇点散点云，仅 import stucanvas 即可）",
        "keywords": [
            "interval", "plot", "implicit", "parametric", "scatter", "pointcloud", "point cloud",
            "math", "function", "equation", "singularity", "stuplot", "plotinterval",
            "区间", "区间算术", "散点", "散点云", "点云", "隐式函数", "参数方程", "函数绘图", "画函数",
        ],
        "entry_apis": [
            "stucanvas::geometry::PlotInterval",
            "GeometryGraph::createImplicitPlot2",
            "GeometryGraph::createImplicitPlot3",
            "GeometryGraph::createParametricPlot2",
            "GeometryGraph::createParametricPlot3",
        ],
        "gotchas": [
            "No #include <stuplot/utils/interval.hpp> needed! `import stucanvas;` exports PlotInterval, operators (+,-,*,/), and sin/cos/tan/exp/log/sqrt/pow.",
            "Output AssetKind is PointCloud2d / PointCloud3d; use drawVector3D or ArtStore VectorArtNode to render.",
            "Always call geom.evaluate() before reading geom.assets().pointCloud2/3(...).",
        ],
        "recipe": """import stucanvas;
using namespace stucanvas::geometry;

GeometryGraph geom;
auto circle2 = geom.createImplicitPlot2({
    .func = [](const PlotInterval& x, const PlotInterval& y) {
        return x * x + y * y - PlotInterval(1.0);
    },
    .xMin = -1.5, .xMax = 1.5, .yMin = -1.5, .yMax = 1.5, .pointSpacing = 0.05, .maxDepth = 9,
});
auto helix3 = geom.createParametricPlot3({
    .xFunc = [](const PlotInterval& u, const PlotInterval&) { return cos(u * 6.28318); },
    .yFunc = [](const PlotInterval& u, const PlotInterval&) { return u; },
    .zFunc = [](const PlotInterval& u, const PlotInterval&) { return sin(u * 6.28318); },
    .uMin = 0.0, .uMax = 1.0, .vMin = 0.0, .vMax = 0.01,
});
geom.evaluate();""",
    },
    {
        "id": "plot_contour_surface",
        "domain": "geometry",
        "kind": "mesh",
        "backend": "manifold+occt",
        "title": "连续拓扑等值线与参数曲面网格（非点云，输出 LineSegments2d / Polyline3d / Mesh3d）",
        "keywords": [
            "contour", "isosurface", "marching", "curve", "surface", "parametric surface",
            "等值线", "等值面", "参数曲面", "参数曲线", "曲面网格",
        ],
        "entry_apis": [
            "GeometryGraph::createImplicitContour2",
            "GeometryGraph::createImplicitSurfaceMesh3",
            "GeometryGraph::createParametricCurve2",
            "GeometryGraph::createParametricSurfaceMesh3",
        ],
        "gotchas": [
            "These take plain `double` lambdas (not PlotInterval) and produce smooth line/triangle meshes.",
        ],
        "recipe": """import stucanvas;
GeometryGraph geom;
auto surf = geom.createParametricSurfaceMesh3({
    .xFunc = [](double u, double) { return u; },
    .yFunc = [](double, double v) { return v; },
    .zFunc = [](double u, double v) { return 0.3 * std::sin(u) * std::cos(v); },
    .uMin = -2.0, .uMax = 2.0, .vMin = -2.0, .vMax = 2.0, .uSamples = 32, .vSamples = 32,
});
geom.evaluate();""",
    },
    {
        "id": "3d_mesh_primitive",
        "domain": "geometry",
        "kind": "mesh",
        "backend": "manifold+cgal",
        "title": "3D 离散网格图元（立方体/球/圆柱/圆锥/圆环/楔形/多面体/自定义网格）",
        "keywords": [
            "box", "cube", "sphere", "ball", "cylinder", "cone", "torus", "donut", "wedge",
            "platonic", "mesh", "triangle", "vertex", "primitive",
            "立方体", "盒子", "球", "球体", "圆柱", "圆锥", "圆环", "网格", "多面体", "几何体",
        ],
        "entry_apis": [
            "GeometryGraph::createBoxMesh3",
            "GeometryGraph::createSphereMesh3",
            "GeometryGraph::createCylinderMesh3",
            "GeometryGraph::createConeMesh3",
            "GeometryGraph::createTorusMesh3",
            "GeometryGraph::createWedgeMesh3",
            "GeometryGraph::createPlatonicMesh3",
            "GeometryGraph::createMesh3",
        ],
        "gotchas": [
            "Always call geom.evaluate() before rendering or inspecting assets().",
            "Mesh3d primitives are fast, closed, manifold-ready triangle meshes.",
        ],
        "recipe": """import stucanvas;
GeometryGraph geom;
auto box = geom.createBoxMesh3({.size = {1.0, 1.0, 1.0}, .centered = true});
auto sph = geom.createSphereMesh3({.radius = 0.6, .circularSegments = 48});
geom.evaluate();""",
    },
    {
        "id": "3d_brep_cad",
        "domain": "geometry",
        "kind": "brep",
        "backend": "occt",
        "title": "3D 参数化 CAD B-Rep 实体建模（拉伸/旋转/放样/扫掠/管道/倒角/圆角/抽壳）",
        "keywords": [
            "cad", "brep", "occt", "extrude", "revolve", "loft", "sweep", "pipe",
            "fillet", "chamfer", "shell", "draft", "mirror", "tessellate",
            "实体", "拉伸", "旋转", "放样", "扫掠", "管道", "倒角", "圆角", "抽壳", "参数化建模",
        ],
        "entry_apis": [
            "GeometryGraph::createBoxBrep3",
            "GeometryGraph::createBrepPrimitive",
            "GeometryGraph::createExtrudeCircleBrep3",
            "GeometryGraph::createRevolveCircleBrep3",
            "GeometryGraph::createLoftCirclesBrep3",
            "GeometryGraph::createPipePathBrep3",
            "GeometryGraph::createBrepEdgeFeature",
            "GeometryGraph::createShellBrep3",
            "GeometryGraph::createTessellateBrep3",
        ],
        "gotchas": [
            "B-Rep nodes auto-tessellate on render, or call createTessellateBrep3 for explicit mesh control.",
            "drawVector3D / CustomShaderArtNode reject raw Brep3d: call createTessellateBrep3 or createDiscretizeSurface3 first.",
        ],
        "recipe": """import stucanvas;
GeometryGraph geom;
auto box = geom.createBoxBrep3({.minimum = {-0.5, -0.5, -0.5}, .maximum = {0.5, 0.5, 0.5}});
auto filleted = geom.createBrepEdgeFeature({.brep = box, .kind = BrepEdgeFeatureKind::Fillet, .radius = 0.08});
geom.evaluate();""",
    },
    {
        "id": "3d_boolean",
        "domain": "geometry",
        "kind": "boolean",
        "backend": "occt+manifold+openvdb",
        "title": "3D 布尔运算（Union 并集 / Difference 差集 / Intersection 交集）",
        "keywords": [
            "boolean", "csg", "union", "difference", "subtract", "intersect", "cut", "fuse",
            "布尔", "并集", "差集", "交集", "挖孔", "切割",
        ],
        "entry_apis": [
            "GeometryGraph::createMeshBoolean3",
            "GeometryGraph::createBrepBoolean3",
            "GeometryGraph::createVolumeBoolean3",
        ],
        "gotchas": [
            "Match input kinds: Mesh3d -> createMeshBoolean3; Brep3d -> createBrepBoolean3; Volume3d -> createVolumeBoolean3.",
        ],
        "recipe": """import stucanvas;
GeometryGraph geom;
auto a = geom.createBoxMesh3({.size = {1.0, 1.0, 1.0}, .centered = true});
auto b = geom.createSphereMesh3({.radius = 0.65, .circularSegments = 32});
auto cut = geom.createMeshBoolean3({.op = BooleanOp::Difference, .a = a, .b = b});
geom.evaluate();""",
    },
    {
        "id": "3d_morph",
        "domain": "geometry",
        "kind": "morph",
        "backend": "manifold+occt",
        "title": "任意 2D/3D 形状平滑渐变变形（Morph Mesh/B-Rep/Polygon）",
        "keywords": [
            "morph", "blend shape", "interpolate", "transform shape", "cube to sphere",
            "变形", "渐变", "形变", "形状插值",
        ],
        "entry_apis": [
            "GeometryGraph::createMorph3",
            "GeometryGraph::createMorphMesh3",
            "GeometryGraph::createMorphBrep3",
            "GeometryGraph::modifyMorphProgress",
        ],
        "gotchas": [
            "Use createMorph3 for any combination of Mesh3d (open/closed) and Brep3d.",
            "Animate smoothly with geom.modifyMorphProgress({.nodeId = morphId, .t = t}) + geom.evaluate().",
        ],
        "recipe": """import stucanvas;
GeometryGraph geom;
auto cube = geom.createBoxMesh3({.size = {1.0, 1.0, 1.0}, .centered = true});
auto sphere = geom.createSphereMesh3({.radius = 0.6, .circularSegments = 32});
auto morph = geom.createMorph3({.a = cube, .b = sphere, .t = 0.5});
geom.evaluate();""",
    },
    {
        "id": "render_filament_pbr",
        "domain": "graphics",
        "kind": "render3d",
        "backend": "filament",
        "title": "Filament 实时 Vulkan PBR 3D 渲染（金属/塑料/霓虹/三点布光）",
        "keywords": [
            "render", "pbr", "filament", "realtime", "3d", "light", "material", "metal", "studio",
            "渲染", "实时渲染", "材质", "光照", "金属", "三点布光", "场景",
        ],
        "entry_apis": [
            "stucanvas::graphics::GraphicsHub",
            "GraphicsHub::draw",
            "stucanvas::geometry::GeoArtDag",
            "GeoArtDag::modifyArt",
            "stucanvas::art::MaterialNode",
            "applyThreePointStudioLighting(SceneSettings3D&)",
        ],
        "gotchas": [
            "Every 3D node in items must have Art mounted via dag.modifyArt(nodeId, ...); draw() throws if Art is missing or engines are mixed.",
            "Mat4dColMajor is COLUMN-MAJOR: translation is cols[12], cols[13], cols[14].",
            "Call hub.submitAndReclaim() every frame.",
        ],
        "recipe": """import stucanvas;
GraphicsHub hub;
GeoArtDag dag;
SceneSettings3D sceneSettings{};
applyThreePointStudioLighting(sceneSettings);
auto meshId = dag.createBoxMesh3({.size = {1, 1, 1}, .centered = true});
dag.modifyArt(meshId, ArtPayload{makeCarPaint({0.1f, 0.4f, 0.9f, 1.0f})});
auto img = hub.draw({.width = 1280, .height = 720, .dag = &dag, .items = {{.nodeId = meshId}}, .camera = {.eye = {2.5, 2.0, 3.0}}, .sceneSettings = sceneSettings});
hub.submitAndReclaim();""",
    },
    {
        "id": "render_cycles_pathtrace",
        "domain": "graphics",
        "kind": "render3d",
        "backend": "cycles",
        "title": "Cycles 物理路径追踪渲染（玻璃折射/焦散/高光反射/体积光影）",
        "keywords": [
            "cycles", "raytrace", "pathtrace", "glass", "refraction", "transmission", "denoise", "optix",
            "光线追踪", "路径追踪", "玻璃", "折射", "降噪",
        ],
        "entry_apis": [
            "stucanvas::art::CyclesMaterialNode",
            "stucanvas::art::makeCyclesPrincipled",
            "stucanvas::geometry::GeoArtDag",
            "GraphicsHub::draw",
        ],
        "gotchas": [
            "CyclesMaterialNode::graph is the only surface shader configuration. Use makeCyclesPrincipled() for a basic PBR graph, or build a typed graph directly.",
            "Mount the resulting material with dag.modifyArt() and set rayTraceSamples >= 16.",
        ],
        "recipe": """import stucanvas;
GeoArtDag dag;
auto meshId = dag.createSphereMesh3({.radius = 0.8, .circularSegments = 48});
dag.modifyArt(meshId, ArtPayload{makeCyclesPrincipled({.baseColor = {0.9f, 0.97f, 1.0f, 1.0f}, .roughness = 0.03f, .ior = 1.52f, .transmissionWeight = 1.0f})});
auto img = hub.draw({.width = 1280, .height = 720, .dag = &dag, .items = {{.nodeId = meshId}}, .rayTraceSamples = 64, .rayTraceMaxBounces = 8});""",
    },
    {
        "id": "render_vector_custom_shader",
        "domain": "graphics",
        "kind": "vector3d",
        "backend": "vulkan_shader_object",
        "title": "3D 矢量几何渲染 & 自定义 GLSL Shader 着色器（SDF 抗锯齿线/点/网格）",
        "keywords": [
            "vector", "wireframe", "glsl", "shader", "custom shader", "sdf", "line", "point",
            "矢量", "线框", "自定义着色器", "着色器",
        ],
        "entry_apis": [
            "GraphicsHub::drawVector3D",
            "stucanvas::art::VectorArtNode",
            "stucanvas::art::CustomShaderArtNode",
            "GeometryGraph::createDiscretizeCurve3",
            "GeometryGraph::createDiscretizeSurface3",
        ],
        "gotchas": [
            "drawVector3D REJECTS PBR MaterialNode and REJECTS non-discrete Brep3d/Curve3; use createDiscretizeCurve3 / createDiscretizeSurface3 / createTessellateBrep3 first.",
        ],
        "recipe": """import stucanvas;
auto disc = geom.createDiscretizeCurve3({.curveNodeId = circle3Id, .segments = 64});
geom.evaluate();
auto vArt = art.addArt(ArtPayload{VectorArtNode{.primaryColor = {0.2f, 0.9f, 1.0f, 1.0f}}});
geom.modifyArt(disc, vArt);
auto img = hub.drawVector3D(1280, 720, geom, art, disc, viewProjMat);""",
    },
    {
        "id": "2d_svgx",
        "domain": "svgx+graphics",
        "kind": "2d",
        "backend": "rust_usvg+skia",
        "title": "2D SVG / SvgX 矢量文档解析、构建与 GPU 渲染（支持 2.5D 透视矩阵）",
        "keywords": [
            "svg", "svgx", "2d", "canvas", "skia", "path", "text", "rect", "circle", "typst", "hud", "ui",
            "二维", "矢量图", "文字", "卡片", "排版",
        ],
        "entry_apis": [
            "stucanvas::svgx::parseSvgX",
            "stucanvas::svgx::SvgXDocument",
            "GraphicsHub::draw",
            "GraphicsHub::renderSvgX",
        ],
        "gotchas": [
            "Use GeoArtDag geometry nodes for contour flattening, Boolean operations, cutting, warping, and morphing.",
        ],
        "recipe": """import stucanvas;
auto doc = stucanvas::svgx::parseSvgX(R"(<svg width="400" height="200"><circle cx="200" cy="100" r="60" fill="#38bdf8"/></svg>)");
auto img = hub.renderSvgX(400, 200, doc);""",
    },
    {
        "id": "2d_svgx_geometry",
        "domain": "geometry",
        "kind": "2d",
        "backend": "skia",
        "title": "SvgX geometry nodes: Boolean, cut, warp, morph, and flatten",
        "keywords": [
            "svgx", "svg", "boolean", "cut", "warp", "morph", "flatten", "contours",
            "布尔", "切割", "变形", "轮廓",
        ],
        "entry_apis": [
            "GeoArtDag::createSvgXBoolean",
            "GeoArtDag::createSvgXCut",
            "GeoArtDag::createSvgXWarp",
            "GeoArtDag::createSvgXLocalWarp",
            "GeoArtDag::createSvgXMorph",
            "GeoArtDag::createSvgXFeatureMorph",
            "GeoArtDag::createSvgXFlatten",
            "GeoArtDag::createSvgXFromContours",
        ],
        "gotchas": [
            "Geometry operations consume graph nodes, not standalone SvgXDocument objects.",
            "Flatten reconstructs geometry using a neutral style; it does not preserve rendering appearance.",
        ],
        "recipe": """import stucanvas;
stucanvas::geometry::GeoArtDag dag;
const auto source = dag.createSvgXFromSvg(R\"(<svg width=\"120\" height=\"120\"><circle cx=\"60\" cy=\"60\" r=\"40\"/></svg>)\");
const auto flattened = dag.createSvgXFlatten({.svgxNodeId = source, .curveSubdivisions = 24});
dag.evaluate();
const auto& result = dag.svgx(flattened);""",
    },
    {
        "id": "physics_rigid_3d",
        "domain": "physics",
        "kind": "rigid3d",
        "backend": "jolt",
        "title": "3D 刚体物理碰撞仿真（盒子/球/胶囊/凸包/三角网格，支持轨迹缓存）",
        "keywords": [
            "physics", "rigid", "rigidbody", "jolt", "collision", "gravity", "bounce", "drop", "impact",
            "物理", "刚体", "碰撞", "重力", "掉落", "反弹",
        ],
        "entry_apis": [
            "stucanvas::physics::PhysicsWorld3D",
            "PhysicsWorld3D::addBody",
            "PhysicsWorld3D::step",
            "PhysicsWorld3D::simulateTrajectory",
        ],
        "gotchas": [
            "BodyState3D::matrixCols is column-major 4x4 ready to copy directly into GeometryRenderItem::modelMatrixColMajor.cols.",
        ],
        "recipe": """import stucanvas;
PhysicsWorld3D world({.gravityMps2 = {0.0, -9.81, 0.0}});
auto floor = world.addBody({.motionType = BodyMotionType::Static, .shape = {.kind = Shape3DKind::Box, .halfExtents = {5, 0.5, 5}}, .position = {0, -0.5, 0}});
auto ball = world.addBody({.motionType = BodyMotionType::Dynamic, .shape = {.kind = Shape3DKind::Sphere, .radius = 0.5}, .position = {0, 3.0, 0}});
auto states = world.step(1, 1.0 / 60.0);""",
    },
    {
        "id": "physics_soft_cloth_3d",
        "domain": "physics",
        "kind": "softbody3d",
        "backend": "jolt",
        "title": "3D 软体 / 布料物理仿真（可固定顶点、气压、弯曲柔度）",
        "keywords": [
            "soft", "softbody", "cloth", "fabric", "deformable", "elastic", "balloon",
            "软体", "布料", "弹性", "气球", "柔性",
        ],
        "entry_apis": [
            "PhysicsWorld3D::addSoftBody",
            "PhysicsWorld3D::softBodyStates",
            "stucanvas::physics::SoftBody3DDesc",
        ],
        "gotchas": [
            "Set vertexInvMasses[i] = 0.0 to pin vertices (e.g. top corners of a cloth).",
        ],
        "recipe": """import stucanvas;
auto clothId = world.addSoftBody({
    .meshPositions = positions, .meshIndices = indices, .vertexInvMasses = invMasses,
    .compliance = 1e-4, .bendCompliance = 1e-3,
});
world.step(1, 1.0 / 60.0);
auto softs = world.softBodyStates();""",
    },
    {
        "id": "physics_rigid_2d",
        "domain": "physics",
        "kind": "rigid2d",
        "backend": "box2d",
        "title": "2D 刚体物理仿真（Box2D v3）",
        "keywords": [
            "2d physics", "box2d", "2d rigid", "2d collision",
            "2d物理", "二维物理", "平面碰撞",
        ],
        "entry_apis": [
            "stucanvas::physics::PhysicsWorld2D",
            "PhysicsWorld2D::addBody",
            "PhysicsWorld2D::step",
        ],
        "gotchas": [
            "BodyState2D gives position {x,y} and angleRad / cosAngle / sinAngle.",
        ],
        "recipe": """import stucanvas;
PhysicsWorld2D w2({.gravityMps2 = {0.0, -9.81}});
auto b = w2.addBody({.shape = {.kind = Shape2DKind::Circle, .radius = 0.5}, .position = {0.0, 2.0}});
auto st = w2.step(1, 1.0 / 60.0);""",
    },
    {
        "id": "physics_ccd_ipc",
        "domain": "physics",
        "kind": "ccd",
        "backend": "ipc_toolkit",
        "title": "精确连续碰撞防穿透检测（IPC Toolkit CCD）",
        "keywords": [
            "ipc", "ccd", "continuous collision", "intersection", "penetration",
            "防穿透", "连续碰撞", "自交检测",
        ],
        "entry_apis": [
            "stucanvas::physics::checkStepCollisionFreeIPC",
        ],
        "gotchas": [
            "Returns true if the linear trajectory verticesT0 -> verticesT1 is collision-free.",
        ],
        "recipe": """import stucanvas;
bool safe = stucanvas::physics::checkStepCollisionFreeIPC(vertsT0, vertsT1, triIndices, 1e-4);""",
    },
    {
        "id": "animation_track_timeline",
        "domain": "backend",
        "kind": "animation",
        "backend": "stucanvas",
        "title": "帧精确动画时间轴、缓动曲线与链式编排（Track / ClipHandle / RatingTrack）",
        "keywords": [
            "animation", "timeline", "track", "clip", "keyframe", "easing", "tween", "bpm", "after", "with",
            "动画", "时间轴", "关键帧", "缓动", "曲线", "编排", "节奏",
        ],
        "entry_apis": [
            "stucanvas::backend::Track",
            "stucanvas::backend::ClipHandle",
            "stucanvas::backend::RatingTrack",
            "stucanvas::backend::rating",
        ],
        "gotchas": [
            "Call track.resolve() after adding/linking clips, then track.evaluate(frameIdx) in your frame loop.",
            "Track's low-level set* methods are private; chain directly on ClipHandle returned by append()/addClip().",
        ],
        "recipe": """import stucanvas;
using namespace stucanvas::backend;
Track track(60.0);
auto c1 = track.append(Sec(1.0), rating::easeOutCubic, [&](double p) { /* p in [0,1] */ });
auto c2 = track.addClip(Sec(0.5)).after(c1).ease(rating::easeInOutSine).onUpdate([&](double p) {});
track.resolve();
for (std::uint64_t f = 0; f < track.maxFrames(); ++f) track.evaluate(f);""",
    },
    {
        "id": "window_imgui_preview",
        "domain": "graphics",
        "kind": "window",
        "backend": "sdl3+vulkan+imgui",
        "title": "实时交互式预览窗口（SDL3 + Vulkan Swapchain + ImGui 控件面板）",
        "keywords": [
            "window", "preview", "sdl3", "imgui", "gui", "ui", "interactive", "slider", "button",
            "窗口", "预览", "交互", "界面", "滑块", "按钮",
        ],
        "entry_apis": [
            "GraphicsHub::createPresentWindow",
            "GraphicsHub::presentWindowAlive",
            "GraphicsHub::pollWindowEvents",
            "GraphicsHub::drawImGui",
            "GraphicsHub::presentImage",
        ],
        "gotchas": [
            "Must set GraphicsHubConfig{.enableWindowPresentation = true}.",
            "Must call hub.submitAndReclaim() at the end of every frame loop.",
        ],
        "recipe": """import stucanvas;
GraphicsHub hub({.enableWindowPresentation = true});
auto win = hub.createPresentWindow({.title = "Preview", .width = 1280, .height = 720});
while (hub.presentWindowAlive(win)) {
    for (const auto& ev : hub.pollWindowEvents()) if (ev.closed) hub.destroyPresentWindow(win);
    if (!hub.presentWindowAlive(win)) break;
    auto ui = hub.drawImGui(win, 1280, 720, [&]() { ImGui::Begin("Panel"); ImGui::End(); });
    hub.presentImage(win, hub.blendImages(sceneImg, {{.image = ui}}));
    hub.submitAndReclaim();
}""",
    },
    {
        "id": "compositing_video_export",
        "domain": "graphics",
        "kind": "export",
        "backend": "vulkan+ffmpeg",
        "title": "多图层混合、PNG 图片导出与 MP4/H264 硬件视频编码导出",
        "keywords": [
            "blend", "composite", "layer", "png", "mp4", "video", "encode", "ffmpeg", "export", "save",
            "混合", "合成", "图层", "导出", "保存", "视频", "编码", "截图",
        ],
        "entry_apis": [
            "GraphicsHub::blendImages",
            "GraphicsHub::reduceCompositeDag",
            "GraphicsHub::exportPng",
            "GraphicsHub::createVideoEncoder",
            "GraphicsHub::encodeVideoFrame",
            "GraphicsHub::finishVideoEncoder",
        ],
        "gotchas": [
            "Call hub.finishVideoEncoder(enc) after encoding all frames to flush and finalize the MP4 container.",
        ],
        "recipe": """import stucanvas;
auto comp = hub.blendImages(bgImg, {{.image = fgImg, .posX = 40.0f, .posY = 40.0f, .opacity = 0.9f}});
hub.exportPng(comp, "export/out.png");
auto enc = hub.createVideoEncoder({.outputPath = "export/out.mp4", .width = 1280, .height = 720, .fps = 60});
hub.encodeVideoFrame(enc, comp, 0);
hub.finishVideoEncoder(enc);""",
    },
]


# ---------------------------------------------------------------------------
# Live .cppm symbol parser for exact drill-down
# ---------------------------------------------------------------------------
def parse_cppm_symbols() -> dict[str, Any]:
    structs: dict[str, dict[str, Any]] = {}
    functions: list[dict[str, Any]] = []

    for path in CPPM_FILES:
        rel = str(path.relative_to(ROOT))
        lines = path.read_text(encoding="utf-8").splitlines()
        in_export = False
        depth = 0
        ns_depth = 0
        cur_struct: str | None = None
        cur_struct_depth = 0
        cur_struct_fields: list[str] = []
        cur_struct_line = 0
        cur_class: str | None = None
        cur_class_depth = 0
        access = "public"

        for idx, raw in enumerate(lines, start=1):
            line = re.sub(r"//.*", "", raw).strip()
            if not line:
                continue
            opens = line.count("{")
            closes = line.count("}")

            if re.match(r"^export\s+namespace\s+", line):
                in_export = True
                ns_depth = depth + opens - closes
                depth += opens - closes
                continue

            prev_depth = depth
            depth += opens - closes
            if not in_export:
                continue
            if depth < ns_depth:
                in_export = False
                continue

            if cur_struct is not None:
                if depth < cur_struct_depth:
                    structs[cur_struct] = {
                        "name": cur_struct,
                        "file": rel,
                        "line": cur_struct_line,
                        "fields": cur_struct_fields,
                    }
                    cur_struct = None
                    cur_struct_fields = []
                    continue
                if prev_depth == cur_struct_depth and not line.startswith(("using ", "friend ", "static constexpr")):
                    if not line.endswith(" designatedInitOnly{};"):
                        cur_struct_fields.append(line)
                continue

            if cur_class is not None:
                if depth < cur_class_depth:
                    cur_class = None
                    continue
                if prev_depth == cur_class_depth:
                    if line == "public:":
                        access = "public"
                        continue
                    if line in ("private:", "protected:"):
                        access = "private"
                        continue
                    if access == "public" and "(" in line and not line.startswith("friend ") and "= delete;" not in line:
                        functions.append({"name": f"{cur_class}::{line}", "file": rel, "line": idx})
                continue

            if prev_depth == ns_depth:
                ms = re.match(r"^struct\s+(\w+)\s*\{", line)
                if ms and not line.endswith(";"):
                    cur_struct = ms.group(1)
                    cur_struct_depth = prev_depth + 1
                    cur_struct_fields = []
                    cur_struct_line = idx
                    continue
                mc = re.match(r"^class\s+(\w+)\s*\{", line)
                if mc and not line.endswith(";"):
                    cur_class = mc.group(1)
                    cur_class_depth = prev_depth + 1
                    access = "private"
                    continue
                if "(" in line and not line.startswith(("using ", "class ", "struct ", "enum ")):
                    functions.append({"name": line, "file": rel, "line": idx})

    return {"structs": structs, "functions": functions}


def score_recipe(r: dict[str, Any], tokens: list[str]) -> int:
    haystack = " ".join([
        r["id"], r["domain"], r["kind"], r["backend"], r["title"],
        " ".join(r["keywords"]), " ".join(r["entry_apis"]),
    ]).lower()
    score = 0
    for tok in tokens:
        if tok in (k.lower() for k in r["keywords"]):
            score += 10
        elif tok in r["id"].lower() or tok in r["title"].lower():
            score += 8
        elif tok in haystack:
            score += 4
    return score


def cmd_find(args: argparse.Namespace) -> int:
    tokens = [t.lower() for t in re.split(r"[\s,/|+]+", args.query.strip()) if t]
    if not tokens:
        print(json.dumps({"match": None, "reason": "empty query"}, ensure_ascii=False, indent=2))
        return 0

    candidates = []
    for r in RECIPES:
        if args.domain and args.domain.lower() not in r["domain"].lower():
            continue
        if args.kind and args.kind.lower() not in r["kind"].lower():
            continue
        if args.backend and args.backend.lower() not in r["backend"].lower():
            continue
        sc = score_recipe(r, tokens)
        if sc > 0:
            candidates.append((sc, r))

    candidates.sort(key=lambda x: (-x[0], x[1]["id"]))

    if candidates:
        out = {
            "match_count": len(candidates),
            "matches": [
                {
                    "id": r["id"],
                    "score": sc,
                    "domain": r["domain"],
                    "kind": r["kind"],
                    "backend": r["backend"],
                    "title": r["title"],
                    "entry_apis": r["entry_apis"],
                    "next_cmd": f"python3 ai_api.py show {r['id']}",
                }
                for sc, r in candidates[: args.limit]
            ],
        }
        print(json.dumps(out, ensure_ascii=False, indent=2))
        return 0

    # Fallback: search live .cppm symbols before returning null
    sym = parse_cppm_symbols()
    sym_hits = []
    for sname, sinfo in sym["structs"].items():
        if all(t in sname.lower() for t in tokens):
            sym_hits.append({"type": "struct", "name": sname, "file": sinfo["file"], "line": sinfo["line"]})
    for fn in sym["functions"]:
        if all(t in fn["name"].lower() for t in tokens):
            sym_hits.append({"type": "function", "name": fn["name"], "file": fn["file"], "line": fn["line"]})

    if sym_hits:
        print(json.dumps({
            "match_count": len(sym_hits),
            "matches": sym_hits[: args.limit],
            "note": "Matched raw C++ module symbol; use `struct <Name>` for full fields.",
        }, ensure_ascii=False, indent=2))
        return 0

    print(json.dumps({
        "match": None,
        "query": args.query,
        "reason": "No matching capability or public symbol found in StuCanvas-Reborn.",
    }, ensure_ascii=False, indent=2))
    return 0


def cmd_show(args: argparse.Namespace) -> int:
    target = args.target.strip()
    for r in RECIPES:
        if r["id"] == target:
            print(json.dumps(r, ensure_ascii=False, indent=2))
            return 0
    print(json.dumps({"match": None, "target": target, "reason": "Unknown recipe id"}, ensure_ascii=False, indent=2))
    return 0


def cmd_struct(args: argparse.Namespace) -> int:
    sym = parse_cppm_symbols()
    name = args.name.strip()
    if name in sym["structs"]:
        print(json.dumps(sym["structs"][name], ensure_ascii=False, indent=2))
        return 0
    partial = [v for k, v in sym["structs"].items() if name.lower() in k.lower()]
    if partial:
        print(json.dumps({"match_count": len(partial), "matches": partial[:10]}, ensure_ascii=False, indent=2))
        return 0
    print(json.dumps({"match": None, "name": name}, ensure_ascii=False, indent=2))
    return 0


def cmd_list(_: argparse.Namespace) -> int:
    out = [
        {"id": r["id"], "domain": r["domain"], "kind": r["kind"], "backend": r["backend"], "title": r["title"]}
        for r in RECIPES
    ]
    print(json.dumps({"count": len(out), "recipes": out}, ensure_ascii=False, indent=2))
    return 0


def main() -> int:
    p = argparse.ArgumentParser(description="StuCanvas-Reborn For-AI Funnel API Discovery")
    sub = p.add_subparsers(dest="cmd", required=True)

    pf = sub.add_parser("find", help="Blind-guess keyword funnel search")
    pf.add_argument("query", help="Natural keywords (EN/ZH)")
    pf.add_argument("--domain", default="", help="Filter by domain (geometry, graphics, physics, svgx, backend)")
    pf.add_argument("--kind", default="", help="Filter by kind (mesh, brep, volume, pointcloud, boolean, morph, ...)")
    pf.add_argument("--backend", default="", help="Filter by backend (cycles, filament, jolt, nvflow2, openvdb, ...)")
    pf.add_argument("--limit", type=int, default=5)
    pf.set_defaults(func=cmd_find)

    ps = sub.add_parser("show", help="Show full minimal runnable recipe and gotchas")
    ps.add_argument("target", help="Recipe id")
    ps.set_defaults(func=cmd_show)

    pst = sub.add_parser("struct", help="Inspect live struct fields from src/*.cppm")
    pst.add_argument("name", help="Struct name (exact or partial)")
    pst.set_defaults(func=cmd_struct)

    pl = sub.add_parser("list", help="List all funnel recipe ids")
    pl.set_defaults(func=cmd_list)

    args = p.parse_args()
    return args.func(args)


if __name__ == "__main__":
    sys.exit(main())
