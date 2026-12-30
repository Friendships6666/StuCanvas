#!/usr/bin/env python3
"""Discover the checked-out StuCanvas C++26 API via compiler-reflected api/api.json. JSON on stdout, no build required."""

from __future__ import annotations

import argparse
from collections import deque
import hashlib
import json
import os
import re
import subprocess
import sys
from pathlib import Path
from textwrap import indent

ROOT = Path(__file__).resolve().parent
RECIPES = []


def recipe(key, domain, kind, backend, title, keywords, entries, namespaces, body, tip):
    imports = "".join(f"using namespace stucanvas::{ns};\n" for ns in namespaces.split())
    prelude = "#include <array>\n" if "std::array" in body else ""
    code = prelude + "import stucanvas;\n" + imports + "int main() {\n" + indent(body, "    ") + "\n}"
    RECIPES.append(
        {
            "id": key,
            "domain": domain,
            "kind": kind,
            "backend": backend,
            "title": title,
            "keywords": keywords.split("|"),
            "entry_apis": entries.split(),
            "recipe": code,
            "gotchas": [tip],
        }
    )


recipe(
    "fbip",
    "geometry",
    "fbip",
    "stucanvas",
    "FBIP 值语义、链式变换与原型复用",
    "FBIP|值语义|链式|变换|复制|move|prototype",
    "Mesh3d::box Mesh3d::translate Brep3d::translate SvgX2d::translate",
    "modeling",
    """const auto prototype = Mesh3d::box();
auto left = prototype.translate({.x=-2});
auto right = prototype.translate({.x=2});
return left.empty() || right.empty();""",
    "Capture the returned value. An lvalue branches by copy; chain temporaries or use std::move on a finished input.",
)

recipe(
    "3d_mesh_primitive",
    "geometry",
    "mesh",
    "manifold+cgal",
    "Mesh3d 基本体、变换与阵列",
    "box|cube|sphere|ball|cylinder|cone|torus|donut|wedge|platonic|mesh|triangle|vertex|primitive|立方体|盒子|球|球体|圆柱|圆锥|圆环|网格|多面体|几何体|Mesh3d|阵列",
    "Mesh3d::box Mesh3d::sphere Mesh3d::cylinder Mesh3d::arrayLinear Mesh3d::fromRaw",
    "modeling",
    """auto bolts = Mesh3d::cylinder(0.01,0.04,6).arrayLinear(4,{.x=0.05}).placeAt();
return bolts.empty();""",
    "Rotation uses degrees. Mesh arrays bake geometry.",
)

recipe(
    "3d_brep_cad",
    "geometry",
    "brep",
    "occt",
    "Brep3d 实体、圆角、STEP 导出和三角化",
    "cad|brep|occt|extrude|revolve|loft|sweep|pipe|fillet|chamfer|shell|draft|mirror|tessellate|实体|拉伸|旋转|放样|扫掠|管道|倒角|圆角|抽壳|参数化建模|Brep3d|STEP",
    "Brep3d::roundedBox Brep3d::fillet Brep3d::tessellate Brep3d::exportStep",
    "modeling",
    """auto part = Brep3d::roundedBox({.x=2, .y=1, .z=0.5}, 0.1);
part.exportStep("part.step");
return part.tessellate().empty();""",
    "Keep the B-Rep until STEP export. Tessellate for a mesh.",
)

recipe(
    "3d_boolean",
    "geometry",
    "boolean",
    "occt+manifold+openvdb",
    "网格和实体布尔运算",
    "boolean|csg|union|difference|subtract|intersect|cut|fuse|布尔|并集|差集|交集|挖孔|切割|打孔",
    "Mesh3d::subtract Brep3d::subtract Volume3d::subtract Mesh3d::unite Mesh3d::intersect",
    "modeling",
    """auto plate = Mesh3d::box().subtract(Mesh3d::cylinder(0.2, 2));
return !plate.isManifold();""",
    "Extend the cutter beyond both faces.",
)

recipe(
    "3d_morph",
    "geometry",
    "morph",
    "openvdb",
    "网格形变和 SVGX 插值",
    "morph|blend shape|interpolate|transform shape|cube to sphere|变形|渐变|形变|形状插值",
    "Mesh3d::morphTo SvgX2d::morphTo",
    "modeling",
    """auto middle = Mesh3d::box().morphTo(Mesh3d::sphere(),0.5);
return middle.empty();""",
    "Tessellate a Brep3d first.",
)

recipe(
    "rounded_box",
    "geometry",
    "mesh+brep",
    "occt",
    "圆角盒和圆角长方体",
    "roundedBox|rounded|box|圆角|圆角盒|圆角长方体",
    "Mesh3d::roundedBox Brep3d::roundedBox",
    "modeling",
    """auto part = Mesh3d::roundedBox({.x=2, .y=1, .z=0.5}, 0.1);
return part.empty();""",
    "Use a positive radius below half the shortest side. Mesh output uses OCCT tessellation.",
)

recipe(
    "geometry_inspect",
    "geometry",
    "mesh+brep+2d",
    "cgal+occt+svgx",
    "几何检查、包围盒、中心定位和水密性",
    "inspect|validation|bounds|bbox|center|placeAt|检查|水密性|自交|包围盒|居中|体积|表面积",
    "Mesh3d::inspect Brep3d::inspect SvgX2d::inspect Mesh3d::bounds Brep3d::placeAt MeshInspection3d",
    "modeling",
    """auto part = Mesh3d::box().placeAt({.x=2});
const auto info = part.inspect();
return !info.metrics.has_value();""",
    "Mesh metrics require a valid closed non-self-intersecting mesh. Use bounds() alone for cheap placement.",
)

recipe(
    "pipe_path",
    "geometry",
    "mesh+brep",
    "stucanvas",
    "管道和参数曲线",
    "pipe|tube|管道|排气|歧管|曲线",
    "Polyline3d::fromParametricCurve Polyline3d::toPipe Mesh3d::pipe Brep3d::pipe",
    "modeling",
    """auto line = Polyline3d::fromParametricCurve([](double t) { return std::array<double,3>{t,t*t,0}; },0,1);
return line.toPipe(0.02).empty();""",
    "Use at least two distinct points.",
)

recipe(
    "plot_interval_scatter",
    "geometry",
    "pointcloud",
    "stuplot+tbb",
    "区间算术绘图与点云",
    "interval|plot|implicit|parametric|scatter|pointcloud|point cloud|math|function|equation|singularity|stuplot|plotinterval|区间|区间算术|散点|散点云|点云|隐式函数|参数方程|函数绘图|画函数",
    "PointCloud2d::fromImplicit PointCloud3d::fromParametric PlotInterval",
    "modeling",
    """auto cloud = PointCloud2d::fromImplicit([](const PlotInterval& x,const PlotInterval& y){return x*x+y*y-1.0;},
    {.minimum={.x=-2,.y=-2},.maximum={.x=2,.y=2}});
return cloud.empty();""",
    "Use PlotInterval for interval arithmetic, not double.",
)

recipe(
    "plot_contour_surface",
    "geometry",
    "mesh",
    "stucanvas",
    "等值线与参数曲面",
    "contour|isosurface|marching|curve|surface|parametric surface|等值线|等值面|参数曲面|参数曲线|曲面网格",
    "LineSegments2d::fromImplicitContour Mesh3d::fromParametric",
    "modeling",
    """auto surface = Mesh3d::fromParametric([](double u,double v){return std::array<double,3>{u,v,u*v};},0,1,0,1);
return surface.empty();""",
    "Use scalar callbacks for sampled surfaces.",
)

recipe(
    "2d_svgx",
    "svgx+graphics",
    "2d",
    "rust_usvg+skia",
    "SVGX 解析、定位与矢量轮廓",
    "svg|svgx|2d|canvas|skia|path|text|rect|circle|typst|hud|ui|二维|矢量图|文字|卡片|排版|SvgX2d|矢量",
    "SvgX2d::fromSvg SvgX2d::placeAt SvgX2d::inspect parseSvgX",
    "modeling",
    """auto icon = SvgX2d::fromSvg(R"(<svg xmlns="http://www.w3.org/2000/svg" width="64" height="64"><circle cx="24" cy="24" r="16"/></svg>)");
return icon.placeAt({.x=32,.y=32}).inspect().points == 0;""",
    "SvgX2d lives in modeling; raw documents live in svgx.",
)

recipe(
    "2d_svgx_geometry",
    "geometry",
    "2d",
    "skia",
    "SVGX 布尔、变形、拉伸",
    "svgx|svg|boolean|cut|warp|morph|flatten|contours|布尔|切割|变形|轮廓|拉伸",
    "SvgX2d::unite SvgX2d::subtract SvgX2d::intersect SvgX2d::warp SvgX2d::toMesh3d",
    "modeling",
    """auto icon = SvgX2d::fromSvg(R"(<svg xmlns="http://www.w3.org/2000/svg" width="64" height="64"><circle cx="24" cy="24" r="16"/></svg>)");
auto shape = icon.unite(icon.translate({.x=10}));
return shape.toMesh3d(2).empty();""",
    "Boolean operations act on paths. Use closed contours for extrusion.",
)

recipe(
    "svgx_write",
    "svgx",
    "animation",
    "skia",
    "SVGX 书写动画与 Vector",
    "书写|描边|SVGX|Vector|write",
    "SvgX2d::write Vector::fromSvgX Vector::write",
    "modeling",
    """auto icon = SvgX2d::fromSvg(R"(<svg xmlns="http://www.w3.org/2000/svg" width="64" height="64"><circle cx="24" cy="24" r="16"/></svg>)");
auto frame = Vector::fromSvgX(icon).write(0.5);
(void)frame;""",
    "Progress is normalized to [0,1].",
)

recipe(
    "vector_3d_raster",
    "graphics",
    "3d",
    "vector",
    "Vector 统一 3D 纯光栅化引擎 (MatCap/Blueprint/Toon/等高线/顶点色)",
    "vector|raster|rasterize|光栅化|matcap|blueprint|蓝图|toon|卡通|等高线|contour|wireframe|线框|3d矢量|slang",
    "VectorArtNode ArtStore::addVectorArt Mesh3d::withVectorArt Volume3d::withVectorArt Vector::fromVectorPath GraphicsHub::cmdDraw",
    "modeling art graphics",
    """ArtStore art;
const auto matcapId = art.addVectorArt(VectorArtNode{
    .primaryColor = {0.22F, 0.58F, 0.96F, 1.0F},
    .secondaryColor = {0.06F, 0.14F, 0.30F, 1.0F},
    .accentColor = {0.85F, 0.96F, 1.0F, 1.0F},
    .shadingMode = VectorShadingMode::MatCap,
    .contourLines = true,
    .contourSpacingMeters = 0.2F,
    .contourLineWidthPx = 1.25F,
});
const auto blueprintId = art.addVectorArt(VectorArtNode{
    .primaryColor = {0.10F, 0.25F, 0.55F, 1.0F},
    .accentColor = {0.45F, 0.85F, 1.0F, 1.0F},
    .shadingMode = VectorShadingMode::Blueprint,
    .wireframeOverlay = true,
});
const auto sphere = Mesh3d::icosphere(0.8, 3).translate({-1.1, 0.0, 0.0}).withVectorArt(matcapId);
const auto cadBox = Brep3d::box({1.2, 1.2, 1.2}, true).fillet(0.15).translate({1.1, 0.0, 0.0}).withVectorArt(blueprintId);
const DrawRequest req{
    .width = 640,
    .height = 360,
    .art = &art,
    .items = {{.geometry = sphere}, {.geometry = cadBox}},
    .camera = {.eyePositionMeters = {0.0, 1.4, 4.2}, .targetPositionMeters = {0.0, 0.0, 0.0}},
    .clearColor = {0.04F, 0.06F, 0.10F, 1.0F},
};
(void)req;""",
    "Vector is a unified 3D Vulkan+Slang rasterizer (no 2D/3D split). Bind VectorArtNode or CustomShaderArtNode on Mesh3d/Brep3d/Volume3d/PointCloud3d/Polyline3d/Vector and submit via GraphicsHub::cmdDraw.",
)

recipe(
    "vector_field_and_arrows",
    "modeling+graphics",
    "3d",
    "vector",
    "Vector 3D 向量场、流线、箭头、坐标轴与网格",
    "向量场|vectorField|箭头|arrow|流线|streamlines|坐标轴|axes|grid3d|向量|场可视化|fromMesh|fromVolume|fromPointCloud",
    "Vector::vectorField Vector::streamlines Vector::arrow Vector::axes Vector::grid3d Vector::fromMesh Vector::fromVolume Vector::fromPointCloud Vector::fromPolyline",
    "modeling art graphics",
    """auto fieldFn = [](Point3d p) { return Point3d{-p.z, 0.25 * p.y, p.x}; };
auto field = Vector::vectorField({
    .field = fieldFn,
    .minMeters = {-1.2, -0.6, -1.2},
    .maxMeters = {1.2, 0.6, 1.2},
    .nx = 4, .ny = 2, .nz = 4,
    .style = {.primaryColor = {0.15F, 0.55F, 0.98F, 1.0F}, .secondaryColor = {0.25F, 0.92F, 0.55F, 1.0F}, .accentColor = {0.98F, 0.35F, 0.28F, 1.0F}},
});
auto lines = Vector::streamlines({
    .field = fieldFn,
    .seedsMeters = {{0.8, 0.0, 0.0}, {0.0, 0.2, 0.9}},
    .steps = 32,
    .style = {.primaryColor = {0.35F, 0.92F, 1.0F, 1.0F}, .strokeWidthPx = 2.8F, .glowIntensity = 0.8F},
});
auto scene = Vector::merge(std::array<Vector, 4>{Vector::grid3d(), Vector::axes(), field, lines});
(void)scene;""",
    "All Vector factories produce unified 3D FBIP values composable via Vector::merge or .mergeWith().",
)

recipe(
    "vector_fbip_animations",
    "modeling+art+graphics",
    "animation",
    "vector",
    "Vector 双向艺术绑定、FBIP 动画与高级着色器 (Hologram/Gooch/Metallic/Sketch)",
    "双向绑定|bindVectorArt|boundGeometriesForArt|updateVectorArt|hologram|全息|xray|metallic|gooch|sketch|素描|heatmap|热力图|growFromCenter|pulseGlow|flowDash|travelPulse|animateArtTo|warpWave",
    "Vector::bindVectorArt ArtStore::boundGeometriesForArt ArtStore::updateVectorArt VectorArtNode::lerpTo Vector::growFromCenter Vector::pulseGlow Vector::flowDash Vector::travelPulse Vector::animateArtTo Vector::warpWave",
    "modeling art graphics",
    """ArtStore art;
const auto holoId = art.addVectorArt(VectorArtNode{
    .primaryColor = {0.20F, 0.85F, 1.0F, 0.85F},
    .accentColor = {0.65F, 0.98F, 1.0F, 1.0F},
    .shadingMode = VectorShadingMode::Hologram,
    .fresnelStrength = 0.9F,
});
auto v = Vector::fromMesh(Mesh3d::icosphere(0.7, 2)).bindVectorArt(art, holoId);
const auto bound = art.boundGeometriesForArt(holoId);
const auto targetStyle = VectorArtNode{}.shading(VectorShadingMode::Gooch).primary({0.95F, 0.48F, 0.25F, 1.0F});
auto frame = v.growFromCenter(0.75).pulseGlow(0.5).animateArtTo(targetStyle, 0.4).warpWave(0.25, 0.08, 3.0);
(void)bound;
(void)frame;""",
    "bindVectorArt registers a bidirectional Geometry<->Art link in ArtStore; FBIP animation methods produce stateless copies without mutating ArtStore.",
)

recipe(
    "vortex_bidirectional_art",
    "art+modeling+graphics",
    "material",
    "vortex",
    "Vortex 材质双向艺术绑定与 FBIP 材质插值 (OpenPBR/Anime/Volume)",
    "vortex|双向绑定|bindMaterial|updateOpenPbrMaterial|updateAnimeMaterial|updateVolumeMaterial|withOpenPbr|withAnimeMaterial|withVolumeMaterial|lerpOpenPbrMaterial|材质动画",
    "Mesh3d::bindMaterial Brep3d::bindMaterial Volume3d::bindMaterial ArtStore::boundGeometriesForArt ArtStore::updateOpenPbrMaterial OpenPbrMaterialNode::lerpTo Mesh3d::withOpenPbr",
    "modeling art graphics",
    """ArtStore art;
const auto gold = OpenPbrMaterialNode{}.withBaseColor({0.95F, 0.78F, 0.35F, 1.0F}).withMetallic(1.0F).withRoughness(0.18F);
const auto glass = OpenPbrMaterialNode{}.withBaseColor({0.85F, 0.95F, 1.0F, 1.0F}).withTransmission(0.95F).withRoughness(0.05F);
const auto matId = art.addOpenPbrMaterial(gold);
auto sphere = Mesh3d::sphere(0.6).bindMaterial(art, matId);
const auto bound = art.boundGeometriesForArt(matId);
art.updateOpenPbrMaterial(matId, gold.lerpTo(glass, 0.5F));
auto inlineOverride = sphere.withOpenPbr(gold.withRoughness(0.05F));
(void)bound;
(void)inlineOverride;""",
    "Vortex OpenPBR/Anime/Volume materials support both bidirectional ArtStore binding (bindMaterial/update*Material) and stateless FBIP inline overrides (withOpenPbr/withAnimeMaterial/withVolumeMaterial).",
)

recipe(
    "render_object_fbip",
    "modeling+art+graphics",
    "animation",
    "vector",
    "RenderObject 资源-艺术-绑定无状态 FBIP 动画与形变直接渲染",
    "RenderObject|资源艺术绑定|toRenderObject|animateArtTo|deformWave|pulseEmissive|DrawRequest.objects|无状态渲染对象",
    "RenderObject::make Mesh3d::toRenderObject RenderObject::animateTransform RenderObject::animateArtTo RenderObject::deformWave RenderObject::pulseEmissive DrawRequest",
    "modeling art graphics",
    """const auto styleA = VectorArtNode{}.primary({0.20F, 0.72F, 1.0F, 1.0F}).shading(VectorShadingMode::MatCap);
const auto styleB = VectorArtNode{}.primary({0.98F, 0.42F, 0.32F, 1.0F}).shading(VectorShadingMode::Gooch);
auto obj = RenderObject::make(Mesh3d::icosphere(0.7, 3), styleA)
    .deformWave(0.25, 0.06, 3.0)
    .animateArtTo(styleB, 0.5)
    .animateTransform(0.5, {0.4, 0.0, 0.0}, {0.0, 45.0, 0.0})
    .pulseEmissive(0.5, 0.0F, 0.6F);
const DrawRequest req{
    .width = 640,
    .height = 360,
    .objects = {obj},
    .camera = {.eyePositionMeters = {0.0, 1.2, 3.5}},
};
(void)req;""",
    "RenderObject packages (Resource, Art, Binding, Transform) as a stateless FBIP value returned by animation/deform APIs and submitted directly via DrawRequest.objects.",
)

recipe(
    "vector_3d_charts",
    "modeling+graphics",
    "3d",
    "vector",
    "Vector 3D 统计图表工厂 (3D柱状图/饼图/环图/瀑布丝带图/散点图/折线图)",
    "3d图表|3d柱状图|barChart3d|pieChart3d|3d饼图|ribbonPlot3d|瀑布图|scatterPlot3d|3d散点图|linePlot3d|3d折线图|coordinateBox3d|VectorColormap",
    "Vector::barChart3d Vector::pieChart3d Vector::ribbonPlot3d Vector::scatterPlot3d Vector::linePlot3d Vector::coordinateBox3d",
    "modeling art graphics",
    """auto bars = Vector::barChart3d({
    .values = {{0.4, 0.9, 1.3}, {0.7, 1.5, 0.8}, {1.2, 0.6, 1.1}},
    .colormap = VectorColormap::Plasma,
});
auto donut = Vector::pieChart3d({
    .slices = {
        {.value = 42.0, .color = {0.22F, 0.68F, 0.98F, 1.0F}},
        {.value = 28.0, .color = {0.98F, 0.42F, 0.35F, 1.0F}, .explodeOffsetMeters = 0.12},
        {.value = 30.0, .color = {0.25F, 0.88F, 0.56F, 1.0F}},
    },
    .outerRadiusMeters = 0.9,
    .innerRadiusMeters = 0.38,
}).translate({2.4, 0.0, 0.0});
auto scene = Vector::merge(std::array<Vector, 2>{bars, donut});
(void)scene;""",
    "All 3D charts produce unified Vector FBIP values ready for GraphicsHub::cmdDraw.",
)

recipe(
    "vector_3d_graph_and_surface",
    "modeling+graphics",
    "3d",
    "vector",
    "Vector 3D 曲面图、参数曲面、力导向网络图与包围盒",
    "3d曲面|surfacePlot3d|parametricSurface|参数曲面|3d图论|graph3d|网络图|力导向|boundingBox|包围盒|viridis|turbo",
    "Vector::surfacePlot3d Vector::parametricSurface Vector::graph3d Vector::boundingBox",
    "modeling art graphics",
    """auto surf = Vector::surfacePlot3d({
    .heightFn = [](double x, double z) { return 0.35 * (x * x - z * z); },
    .minXMeters = -1.6, .maxXMeters = 1.6,
    .minZMeters = -1.6, .maxZMeters = 1.6,
    .nx = 36, .nz = 36,
    .colormap = VectorColormap::Turbo,
    .showContours = true,
});
auto net = Vector::graph3d({
    .nodes = {{.value = 0.1}, {.value = 0.4}, {.value = 0.7}, {.value = 1.0}},
    .edges = {{.from = 0, .to = 1, .directed = true}, {.from = 1, .to = 2}, {.from = 2, .to = 3}, {.from = 3, .to = 0}},
}).translate({3.0, 0.4, 0.0});
auto box = Vector::boundingBox({.bounds = surf.bounds()});
(void)net;
(void)box;""",
    "surfacePlot3d supports automatic height colormaps + shader contourLines; graph3d runs 3D Fruchterman-Reingold force-directed layout automatically.",
)

recipe(
    "interval_pointcloud_art",
    "modeling+shadow+graphics",
    "plot",
    "vector",
    "区间算术隐式/参数绘图点云及其专属艺术构建 SvgX2d / Shadow / Vector",
    "区间算术|interval|PointCloud2d|PointCloud3d|fromImplicit|fromPointCloud|PointCloudView|withPointColor|withPointSize|withPointShape|隐式绘图|点云艺术",
    "PointCloud2d::fromImplicit PointCloud2d::withPointColor PointCloud2d::withPointShape SvgX2d::fromPointCloud Vector::fromPointCloud Element::fromPointCloud PointCloudView",
    "modeling art shadow",
    """auto cloud2 = PointCloud2d::fromImplicit(
    [](const PlotInterval& x, const PlotInterval& y) { return x * x + y * y - PlotInterval(1.0); },
    Rectangle2d{{-1.5, -1.5}, {1.5, 1.5}}, 48)
    .withPointColor({0.22F, 0.86F, 1.0F, 1.0F})
    .withPointSize(4.0F)
    .withPointShape(VectorPointShape::Diamond)
    .withGlow(0.8F);
auto asSvg = SvgX2d::fromPointCloud(cloud2);
auto asShadow = Element::fromPointCloud(cloud2, {.title = "x^2 + y^2 = 1"});
auto asVector = Vector::fromPointCloud(cloud2);
(void)asSvg;
(void)asShadow;
(void)asVector;""",
    "Interval-arithmetic PointCloud2d/3d carry their own FBIP art (withPointColor/withPointSize/withPointShape/withGlow) honored automatically by SvgX2d::fromPointCloud, Element::fromPointCloud, and Vector::fromPointCloud.",
)

recipe(
    "procedural_modeling_uv_noise",
    "modeling+art",
    "mesh",
    "vortex+vector",
    "程序化网格建模、自动UV、阵列、放样、3D噪声体积场与离屏程序化纹理画布",
    "beam|loft|loftProfiles|arrayGrid|arrayX|arrayY|arrayZ|MeshBuilder|withBoxUV|withSphericalUV|withCylindricalUV|withPlanarUV|flatShaded|fromField|fbm3d|valueNoise3d|TextureCanvas|addTextureCanvas|程序化建模|自动UV|阵列|放样|体积场|噪声|离屏纹理",
    "Mesh3d::beam Mesh3d::loftProfiles Mesh3d::arrayGrid Mesh3d::withBoxUV Mesh3d::withSphericalUV Mesh3d::flatShaded MeshBuilder Volume3d::fromField fbm3d TextureCanvas ArtStore::addTextureCanvas",
    "modeling art",
    """auto dome = Mesh3d::icosphere(1.2, 2).flatShaded().withSphericalUV();
auto strut = Mesh3d::beam({.x = 0.0, .y = 0.0, .z = 0.0}, {.x = 1.5, .y = 2.0, .z = 0.0}, 0.08, 12).withCylindricalUV();
auto grid = Mesh3d::box({.x = 0.25, .y = 0.25, .z = 0.25}, true).withBoxUV().arrayGrid(3, 2, 1, {.x = 0.4, .y = 0.4, .z = 0.4});
MeshBuilder mb{};
mb.addBox({.x = 0.0, .y = -0.5, .z = 0.0}, {.x = 2.0, .y = 0.2, .z = 2.0});
mb.addBeam({.x = -0.8, .y = -0.4, .z = 0.0}, {.x = 0.8, .y = 0.8, .z = 0.0}, 0.06, 8);
auto built = mb.build();
auto vol = Volume3d::fromField(
    12, 12, 12,
    {.x = -1.0, .y = -1.0, .z = -1.0},
    {.x = 1.0, .y = 1.0, .z = 1.0},
    [](Point3d p) { return static_cast<float>(fbm3d({.x = p.x * 2.0, .y = p.y * 2.0, .z = p.z * 2.0}, 3)); },
    VolumeFieldKind::Fog);
auto tex = TextureCanvas(64, 64)
    .fillGradientY({0.06F, 0.10F, 0.18F, 1.0F}, {0.18F, 0.32F, 0.55F, 1.0F})
    .fillCircle(32.0F, 32.0F, 14.0F, {0.95F, 0.72F, 0.25F, 1.0F});
ArtStore art{};
auto texId = art.addTextureCanvas(tex);
(void)dome; (void)strut; (void)grid; (void)built; (void)vol; (void)texId;""",
    "Mesh3d::uvs() are passed automatically to Vortex when DrawItem::customUvs is empty. TextureCanvas creates RGBA8 textures directly for ArtStore.",
)

recipe(
    "photographic_postprocess",
    "graphics",
    "postprocess",
    "vortex+vector+svgx",
    "摄影级后期处理管线：HDR泛光Bloom、星芒Glare、AgX/ACES色调映射、暗角、色差与胶片颗粒",
    "postprocess|PostProcessConfig|cmdPostProcess|ToneMapOperator|AgX|ACES|Reinhard|Filmic|bloom|glare|vignette|chromaticAberration|filmGrain|exposure|colorGrade|后期处理|泛光|星芒|色调映射|暗角|胶片颗粒",
    "PostProcessConfig ToneMapOperator GraphicsHub::cmdPostProcess SceneSettings3D",
    "modeling graphics",
    """auto pp = PostProcessConfig{}
    .withExposure(0.25F)
    .withTonemap(ToneMapOperator::AgX)
    .withBloom(0.35F, 0.85F, 14.0F)
    .withGlare(0.15F, 1.4F)
    .withVignette(0.22F)
    .withChromaticAberration(0.08F)
    .withFilmGrain(0.012F, 42U)
    .withColorGrade(1.06F, 1.08F, 0.05F, 0.0F);
GraphicsHub hub{};
auto raw = hub.cmdDraw(DrawRequest{
    .width = 640,
    .height = 360,
    .items = {{.geometry = Mesh3d::icosphere(0.8, 3)}},
    .sceneSettings = {.postProcess = pp},
});
auto graded = hub.cmdPostProcess(raw, pp);
(void)graded;""",
    "Set SceneSettings3D::postProcess for native Vortex CUDA HDR post-processing, or call hub.cmdPostProcess(img, cfg) on any GpuImageHandle (Vortex, Vector, Shadow/SvgX, or blended layers).",
)

recipe(
    "physics_fbip_cross_process_cache",
    "physics+modeling",
    "simulation",
    "jolt+box2d+nvflow2",
    "解耦物理模块 FBIP 场景（3D刚柔体/2D刚体/3D流体）与 ~/.StuCanvas 跨进程 Zstd 持久化缓存",
    "PhysicsScene3D|PhysicsScene2D|FluidScene3D|PhysicsCachePolicy|defaultPhysicsCacheDir|inspectPhysicsCache|prunePhysicsCache|clearPhysicsCache|makeRigidBodyFromMesh|applyBodyState|volumeFromFluidGrid|物理|刚体|流体|跨进程缓存|磁盘缓存|FBIP物理",
    "PhysicsScene3D PhysicsScene2D FluidScene3D PhysicsCachePolicy defaultPhysicsCacheDir inspectPhysicsCache prunePhysicsCache makeRigidBodyFromMesh applyBodyState volumeFromFluidGrid",
    "modeling storm",
    """auto floorMesh = Mesh3d::box({.x = 8.0, .y = 0.5, .z = 8.0}, true);
auto ballMesh = Mesh3d::icosphere(0.4, 2);
auto scene = PhysicsScene3D{}
    .withGravity({0.0, -9.81, 0.0})
    .withCache({.enabled = true, .maxCacheBytes = 1024ULL * 1024ULL * 512ULL, .maxAgeDays = 14U})
    .addBody("floor", makeRigidBodyFromMesh(floorMesh, BodyMotionType::Static, Shape3DKind::TriangleMesh))
    .addBody("ball", makeRigidBodyFromMesh(ballMesh, BodyMotionType::Dynamic, Shape3DKind::ConvexHull, {0.0, 4.0, 0.0}, 1.0))
    .applyImpulseAt(10U, "ball", {2.0, 0.0, 0.0});
auto traj = scene.simulate(60U);
if (const auto* st = traj.findBody(traj.frameCount() - 1U, "ball")) {
    auto movedBall = applyBodyState(ballMesh, *st);
    (void)movedBall;
}
auto cacheStats = inspectPhysicsCache();
(void)cacheStats;""",
    "stucanvas.storm is decoupled from stucanvas.modeling; use stucanvas.storm.bridge helpers (makeRigidBodyFromMesh/applyBodyState/volumeFromFluidGrid). Trajectories are Zstd-compressed and cached cross-process under ~/.StuCanvas/cache/storm/.",
)

recipe(
    "physics_cloth_wind_simulation",
    "physics+modeling",
    "cloth",
    "jolt",
    "布料/裙子柔体模拟：织物材质预设、按高度钉住顶点与空间风场/湍流/旋涡力场",
    "cloth|skirt|fabric|silk|chiffon|denim|SoftBody3DDesc|ClothMaterialPreset|applyClothPreset|pinVerticesByHeight|pinVerticesInBox|withWind|withVortexField|withTurbulenceField|ForceField3DDesc|布料|裙子|丝绸|风场|湍流|柔体",
    "ClothMaterialPreset applyClothPreset pinVerticesByHeight pinVerticesInBox makeSoftBodyFromMesh meshFromSoftBodyState PhysicsScene3D::withWind PhysicsScene3D::withTurbulenceField",
    "modeling storm",
    """// The grid starts in XZ. Turn it upright before pinning the top row by Y.
auto clothMesh = Mesh3d::grid(1.2, 1.0, 12, 10).rotate({90.0, 0.0, 0.0});
auto clothDesc = pinVerticesByHeight(
    applyClothPreset(makeSoftBodyFromMesh(clothMesh), ClothMaterialPreset::Silk),
    0.45, 0.55);
auto traj = PhysicsScene3D{}
    .withGravity({0.0, -9.81, 0.0})
    .withWind({1.0, 0.0, 0.2}, 6.0, 0.35, 0.8)
    .withTurbulenceField(1.5, 2.0)
    .addSoftBody("cloth", clothDesc)
    .simulate(30U);
if (const auto* st = traj.findSoftBody(traj.frameCount() - 1U, "cloth")) {
    auto blownMesh = meshFromSoftBodyState(*st);
    (void)blownMesh;
}""",
    "Force fields (Wind, Vortex, Radial, Turbulence, Drag) accelerate both dynamic rigid bodies and non-pinned soft-body cloth vertices, and are hashed into the cross-process disk cache.",
)

recipe(
    "physics_ipc_airflow",
    "physics+modeling",
    "cloth",
    "ipc_toolkit",
    "IPC 布料自碰撞与空气动力学：旗帜、表面风速、气动阻力",
    "IPC|JoltIPC|aerodynamics|airflow|flutter|flag|self contact|自碰撞|旗帜|空气动力学|风速|接触势能",
    "SoftBodyContact SoftBodyContactConfig ClothAerodynamics PhysicsScene3D::withSoftBodyContact PhysicsScene3D::withAirflow",
    "modeling storm",
    """auto cloth = pinVerticesInBox(
    makeSoftBodyFromMesh(Mesh3d::grid(2.0, 1.0, 32, 16).rotate({90, 0, 0})),
    {-1.01, -1, -1}, {-0.99, 1, 1});
cloth.aerodynamics = {.surfaceDensityKgPerM2 = 0.14, .normalDrag = 1.2, .tangentialDrag = 0.025};
auto scene = PhysicsScene3D{}
    .withFixedTimeStep(1.0 / 240)
    .withSoftBodyContact({.backend = SoftBodyContact::JoltIPC, .minimumGapMeters = 0.0005})
    .withAirflow({1, 0.2, 0.15}, 12.0, 0.15, 0.6)
    .addSoftBody("cloth", cloth);
auto trajectory = scene.simulate(24);
(void)trajectory;""",
    "Jolt predicts elasticity. IPC resolves normal contact among cloth triangles. Start intersection-free with gaps greater than minimumGapMeters. Airflow is air velocity in m/s. Wind remains acceleration in m/s². Full example: tests/flag.cpp.",
)

recipe(
    "physics_joints_and_raycast",
    "storm",
    "joints",
    "jolt+box2d",
    "3D/2D 机械关节约束（铰链/球铰/滑块/弹簧/固定）与射线检测 Raycast",
    "joint|hinge|slider|spring|distance|revolute|prismatic|weld|pendulum|raycast|Joint3DDesc|Joint3DKind|Joint2DDesc|Joint2DKind|RaycastHit3D|addJoint|applyForce|applyTorque|关节|铰链|弹簧|单摆|射线检测",
    "Joint3DKind Joint3DDesc Joint2DKind Joint2DDesc PhysicsScene3D::addJoint PhysicsScene2D::addJoint PhysicsWorld3D::raycast RaycastHit3D",
    "storm",
    """auto scene3d = PhysicsScene3D{}
    .addBody("bob", {.motionType = BodyMotionType::Dynamic, .shape = {.kind = Shape3DKind::Sphere, .radius = 0.25}, .position = {1.0, 0.0, 0.0}})
    .addJoint("", "bob", {.kind = Joint3DKind::Distance, .anchorAMeters = {0.0, 1.0, 0.0}, .anchorBMeters = {1.0, 0.0, 0.0}, .springFrequencyHz = 3.0, .springDampingRatio = 0.4});
auto traj = scene3d.simulate(30U);
PhysicsWorld3D world{};
(void)world.addBody({.motionType = BodyMotionType::Static, .shape = {.kind = Shape3DKind::Box, .halfExtents = {2.0, 0.5, 2.0}}, .position = {0.0, -0.5, 0.0}});
auto hit = world.raycast({0.0, 3.0, 0.0}, {0.0, -1.0, 0.0}, 10.0);
(void)traj;
(void)hit;""",
    "In PhysicsScene3D::addJoint, passing an empty body name attaches that joint end to the static world frame.",
)

recipe(
    "multiphysics_fbip_six_backends",
    "storm",
    "multiphysics",
    "chrono+openfoam+openlb+nvflow2+jolt+ipc",
    "六大物理引擎统一 FBIP 耦合管线（Chrono/OpenFOAM/OpenLB/Flow2/Jolt/IPC）+ RTLD_LOCAL 符号隔离与 Zstd 跨进程缓存",
    "ChronoScene3D|LatticeBoltzmann2D|OpenFoamScene2D|VelocityField2D|chronoBackendAvailable|openLbBackendAvailable|openFoamBackendAvailable|SoftBodyContact|JoltIPC|withSoftBodyContact|withAirflow|多物理场|流固耦合|Chrono|OpenLB|OpenFOAM|格子玻尔兹曼|有限体积",
    "ChronoScene3D LatticeBoltzmann2D OpenFoamScene2D VelocityField2D chronoBackendAvailable openLbBackendAvailable openFoamBackendAvailable PhysicsScene3D::withSoftBodyContact PhysicsScene3D::withAirflow",
    "storm",
    """auto chronoScene = ChronoScene3D{}
    .withGravity({0.0, -9.81, 0.0})
    .withTimeStep(0.001)
    .addBody("drop", {.massKg = 1.0, .positionMeters = {0.0, 2.0, 0.0}});
auto lbm = LatticeBoltzmann2D{}
    .withGrid(8U, 16U, 0.01)
    .withTimeStep(0.0005)
    .withViscosity(0.02);
auto foam = OpenFoamScene2D{}
    .withGrid(8U, 16U, 0.01)
    .withTimeStep(0.0005)
    .withViscosity(0.02);
auto clothScene = PhysicsScene3D{}
    .withSoftBodyContact({.backend = SoftBodyContact::JoltIPC, .activationDistanceMeters = 0.003, .minimumGapMeters = 0.001})
    .withAirflow({1.0, 0.0, 0.0}, 0.5);
(void)chronoScene; (void)lbm; (void)foam; (void)clothScene;""",
    "Chrono and OpenLB run inside RTLD_LOCAL C-ABI plugins (-Wl,--exclude-libs,ALL) and OpenFOAM runs out-of-process so zero Eigen/tinyxml2/MPI symbols ever collide at runtime. All 6 backends share ~/.StuCanvas/cache/storm/ Zstd caching.",
)

recipe(
    "storm_industrial_fea_calculix_cgal",
    "storm+modeling+graphics",
    "fea",
    "calculix+cgal",
    "Storm 工业级非线性有限元（CalculiX 2.23 + CGAL 四面体网格）：弹塑性、超弹性、模态分析与 Von Mises 应力云图",
    "Storm|storm|FEA|FEM|CalculiX|FeaScene3D|FeaResult3D|TetMesh3D|FeaMaterialPreset|FeaMaterialKind|FeaAnalysisKind|tetMeshFromBrep|tetMeshFromMesh|stressColoredMeshFromFea|stressFieldColors|deformedMeshFromFea|VonMises|有限元|应力云图|弹塑性|超弹性|模态分析|屈曲",
    "FeaScene3D FeaResult3D TetMesh3D FeaMaterialDesc FeaMaterialPreset FeaAnalysisKind makeFeaMaterial calculixBackendAvailable tetMeshFromBrep tetMeshFromMesh stressColoredMeshFromFea stressFieldColors deformedMeshFromFea FieldColormap",
    "modeling storm",
    """auto cadPart = Brep3d::box({.x = 1.0, .y = 0.12, .z = 0.12}, true).fillet(0.01);
auto tet = tetMeshFromBrep(cadPart, 0.045);
auto fea = FeaScene3D{}
    .withTetMesh(tet)
    .withMaterialPreset(FeaMaterialPreset::SteelA36)
    .withAnalysis(FeaAnalysisKind::StaticNonlinear)
    .withFixedBox({-0.52, -0.1, -0.1}, {-0.46, 0.1, 0.1})
    .withForceBox({0.46, -0.1, -0.1}, {0.52, 0.1, 0.1}, {0.0, -5000.0, 0.0})
    .solve();
auto stressMesh = stressColoredMeshFromFea(fea, 20.0, FieldColormap::Turbo);
auto colors = stressFieldColors(fea, FieldColormap::Turbo);
(void)stressMesh;
(void)colors;""",
    "Storm (`stucanvas::storm`) unifies all physics engines and adds CalculiX 2.23 industrial FEA (Linear/Nonlinear Static, J2 Elastoplasticity, Neo-Hookean/Mooney-Rivlin Hyperelasticity, Modal, Buckling) with CGAL tetrahedral meshing and Zstd cross-process caching.",
)

recipe(
    "typst",
    "svgx",
    "2d",
    "typst",
    "Typst 公式转矢量",
    "typst|公式|数学",
    "createSVGXFromTypstString SvgXFromTypstStringDesc",
    "svgx",
    """auto doc = createSVGXFromTypstString({.typstUtf8="$x^2$", .targetCanvasRect={.maxX=640,.maxY=360}});
(void)doc;""",
    "Specify a non-empty canvas.",
)

recipe(
    "volume_fire_smoke_flow2",
    "physics+graphics",
    "volume",
    "nvflow2",
    "Flow 2 烟火模拟与体素读回",
    "fire|flame|smoke|combustion|burn|explosion|torch|nvflow|flow2|fluid|gas|plume|blackbody|heat|temperature|火焰|火|烟雾|燃烧|流体|爆炸|黑体|体积火|热气流",
    "FluidWorld3D::addSphereEmitter FluidWorld3D::step FluidWorld3D::readbackVoxelGrid FluidWorld3D::sampleVelocityMps Volume3d::grid makeFireVolume",
    "storm",
    """FluidWorld3D world({.readbackVelocity = true});
world.addSphereEmitter({});
world.step();
auto velocity = world.sampleVelocityMps({0, 0, 0});
(void)velocity;
auto grid = world.readbackVoxelGrid();
(void)grid;""",
    "Requires the Flow runtime. Read back only when needed.",
)

recipe(
    "volume_vdb_cloud_nebula",
    "geometry+graphics",
    "volume",
    "openvdb+vortex",
    "OpenVDB SDF 转雾与体积材质",
    "volume|vdb|openvdb|cloud|cumulus|nebula|fog|mist|sss|subsurface|jade|ice|scattering|anisotropy|levelset|体积|体积云|积云|星云|雾|散射|次表面|玉石|冰雕",
    "Volume3d::sphere Volume3d::sdfToFog ArtStore::addVolumeMaterial makeSmokeVolume",
    "modeling art",
    """ArtStore art;
auto fog = Volume3d::sphere().sdfToFog().withMaterial(art.addVolumeMaterial(makeSmokeVolume()));
return fog.empty();""",
    "Keep the ArtStore alive through drawing.",
)

recipe(
    "openpbr",
    "art",
    "material",
    "vortex",
    "OpenPBR 金属、玻璃与清漆材质",
    "OpenPBR|PBR|material|metallic|roughness|材质|金属|玻璃|清漆",
    "ArtStore::addOpenPbrMaterial makeOpenPbrMaterial OpenPbrPrincipledDesc makeGlassMaterial",
    "art",
    """ArtStore art;
auto id = art.addOpenPbrMaterial(makeOpenPbrMaterial({.metallic=1.0f,.roughness=0.18f}));
(void)id;""",
    "Use linear RGB. Supply the same ArtStore to DrawRequest.",
)

recipe(
    "render_vortex",
    "graphics",
    "render3d",
    "vortex",
    "Vortex 光线追踪、OpenPBR 与 PNG 导出",
    "vortex|OpenPBR|render|raytrace|pathtrace|optix|2K|png|V8|渲染|光追|光线追踪|降噪|导出",
    "GraphicsHub::cmdDraw GraphicsHub::exportPng DrawRequest SceneSettings3D SceneLight3D makeOpenPbrMaterial",
    "modeling art graphics",
    """ArtStore art;
auto metal = art.addOpenPbrMaterial(makeOpenPbrMaterial({.metallic=0.8f,.roughness=0.25f}));
DrawRequest request{.width=1280,.height=720,.art=&art,.rayTraceSamplesPerPixelOverride=32,
                    .rayTraceMaxTotalBouncesOverride=8,.rayTraceDenoiseEnabledOverride=true};
auto block = Mesh3d::roundedBox({.x=1.4,.y=1.0,.z=0.65},0.14)
    .subtract(Mesh3d::cylinder(0.28,2,64)).rotate({.x=22,.y=-32}).withMaterial(metal);
request.items.push_back({.geometry=block});
request.sceneSettings.environment.kind = EnvironmentKind::Procedural;
request.sceneSettings.lights = {
    {.id=1, .kind=LightKind::Area, .positionMeters={1.5,2,2}, .travelDirection={-0.5,-0.65,-0.65},
     .intensityInSelectedUnit=32, .areaSizeXyMeters={1.6f,1.6f}},
    {.id=2, .kind=LightKind::Area, .positionMeters={-2,1,-1}, .travelDirection={0.8,-0.4,0.4},
     .intensityInSelectedUnit=18, .areaSizeXyMeters={1.0f,1.8f}}
};
GraphicsHub hub({.enableValidation=true});
hub.exportPng(hub.cmdDraw(request), "studio.png");""",
    "Requires the GPU runtime. DrawRequest owns its items and borrows art. For 2K set 2560 × 1440.",
)

recipe(
    "dlss",
    "graphics",
    "render3d",
    "vortex+dlss",
    "DLSS 超分辨率与光线重建配置",
    "dlss|超分辨率|光线重建",
    "SceneDlss3D DlssMode SceneSettings3D",
    "graphics",
    """SceneSettings3D scene{};
scene.dlss = {.enabled=true,.mode=DlssMode::RayReconstruction};""",
    "Check runtime and hardware support before enabling.",
)

recipe(
    "render_vector_custom_shader",
    "graphics",
    "vector3d",
    "vulkan_shader_object",
    "矢量样式和自定义着色器入口",
    "vector|wireframe|glsl|shader|custom shader|sdf|line|point|矢量|线框|自定义着色器|着色器",
    "ArtStore::addVectorArt ArtStore::addCustomShaderArt CustomShaderArtNode",
    "art",
    """ArtStore art;
auto style = art.addVectorArt({});
(void)style;""",
    "Inspect CustomShaderArtNode for shader fields.",
)

recipe(
    "physics_rigid_2d",
    "storm",
    "rigid2d",
    "box2d",
    "2D 刚体模拟",
    "2d physics|box2d|2d rigid|2d collision|2d物理|二维物理|平面碰撞",
    "PhysicsWorld2D::addBody PhysicsWorld2D::step",
    "storm",
    """PhysicsWorld2D world;
world.addBody({});
(void)world.step();""",
    "State spans are borrowed.",
)

recipe(
    "physics_rigid_3d",
    "storm",
    "rigid3d",
    "jolt",
    "3D 刚体模拟",
    "physics|rigid|rigidbody|jolt|collision|gravity|bounce|drop|impact|物理|刚体|碰撞|重力|掉落|反弹",
    "PhysicsWorld3D::addBody PhysicsWorld3D::step",
    "storm",
    """PhysicsWorld3D world;
world.addBody({});
(void)world.step();""",
    "State spans are borrowed.",
)

recipe(
    "physics_soft_cloth_3d",
    "storm",
    "softbody3d",
    "jolt",
    "软体与布料",
    "soft|softbody|cloth|fabric|deformable|elastic|balloon|软体|布料|弹性|气球|柔性",
    "PhysicsWorld3D::addSoftBody SoftBody3DDesc",
    "storm",
    """PhysicsWorld3D world;
world.addSoftBody({.meshPositions={0,0,0,1,0,0,0,1,0},.meshIndices={0,1,2},.vertexInvMasses={0,1,1}});""",
    "Zero inverse mass pins a vertex.",
)

recipe(
    "physics_ccd_ipc",
    "storm",
    "ccd",
    "ipc_toolkit",
    "IPC 连续碰撞检查",
    "ipc|ccd|continuous collision|intersection|penetration|防穿透|连续碰撞|自交检测",
    "checkStepCollisionFreeIPC Mesh3d::positions",
    "modeling storm",
    """auto box = Mesh3d::box();
auto xyz = box.positions();
return !checkStepCollisionFreeIPC(xyz,xyz,box.indices());""",
    "Both frames need identical topology.",
)

recipe(
    "animation_track_timeline",
    "backend",
    "animation",
    "stucanvas",
    "帧时间轴与缓动",
    "animation|timeline|track|clip|keyframe|easing|tween|bpm|after|with|动画|时间轴|关键帧|缓动|曲线|编排|节奏",
    "Track::append Sec RatingTrack::evaluate",
    "timeline",
    """Track track(60);
track.append(Sec(1.0));""",
    "TimeSpan distinguishes seconds from frames.",
)

recipe(
    "window_imgui_preview",
    "graphics",
    "window",
    "sdl3+vulkan+imgui",
    "交互窗口与 ImGui 预览",
    "window|preview|sdl3|imgui|gui|ui|interactive|slider|button|窗口|预览|交互|界面|滑块|按钮",
    "GraphicsHub::createPresentWindow GraphicsHub::cmdPresentImage DrawRequest",
    "graphics",
    """GraphicsHub hub({.enableValidation=true,.enableWindowPresentation=true});
auto window = hub.createPresentWindow({});
(void)window;""",
    "Use DrawRequest.imguiCallback for the overlay.",
)

recipe(
    "compositing_video_export",
    "graphics",
    "export",
    "vulkan+ffmpeg",
    "图层合成、PNG 和视频编码",
    "blend|composite|layer|png|mp4|video|encode|ffmpeg|export|save|混合|合成|图层|导出|保存|视频|编码|截图",
    "GraphicsHub::cmdBlendImages GraphicsHub::exportPng GraphicsHub::createVideoEncoder GraphicsHub::cmdEncodeVideoFrame",
    "graphics",
    """VideoEncodeConfig cfg{.outputPath="scene.mp4",.width=1920,.height=1080};
GraphicsHub hub({.enableValidation=true});
auto encoder = hub.createVideoEncoder(cfg);
(void)encoder;""",
    "Submit frames with cmdEncodeVideoFrame and increasing PTS.",
)

recipe(
    "sound",
    "sound",
    "audio",
    "stucanvas",
    "音频文件与播放配置",
    "sound|audio|声音|音频",
    "SoundHub::cmdCreateSound SoundHubConfig SoundHub::soundInfo",
    "sound",
    """SoundHub hub({.enableSdlPlayback=false});
(void)hub.masterVolume();""",
    "Use cmdCreateSound for an existing file.",
)

recipe(
    "algebra",
    "algebra",
    "matrix",
    "stucanvas",
    "列主序矩阵和点变换",
    "matrix|algebra|矩阵|代数",
    "mat4F64ColMajorIdentity mat4F64ColMajorTranslation mat4F64ColMajorTransformPoint",
    "algebra",
    """auto matrixColMajor = mat4F64ColMajorTranslation({.x=2});
(void)mat4F64ColMajorTransformPoint(matrixColMajor,{});""",
    "Rotation helpers take radians.",
)


recipe(
    "revolve_polygon",
    "geometry",
    "mesh+brep",
    "manifold+occt",
    "截面旋转成型、车削与中空进气口",
    "revolve|lathe|revolvePolygon|旋转体|截面|车削|喇叭口|回转体",
    "Mesh3d::revolvePolygon Brep3d::revolvePolygon",
    "modeling",
    """const Point2d section[] = {{.x=0.02,.y=0}, {.x=0.03,.y=0.06}, {.x=0.026,.y=0.06}, {.x=0.016,.y=0}};
auto mesh = Mesh3d::revolvePolygon(section, 360, 96);
auto solid = Brep3d::revolvePolygon(section);
return mesh.empty() || solid.empty();""",
    "Simple polygon, x = nonnegative radius, y = height. Implicit closure. Rotates about +Z, starting on +X.",
)

recipe(
    "shadow_ui_layout",
    "2d",
    "shadow+svgx",
    "shadow+skia",
    "Shadow 声明式 HTML/CSS 布局求解并编译为 SVGX 渲染",
    "shadow|ui|html|css|flex|grid|layout|card|dashboard|声明式|布局|响应式|卡片|仪表盘|排版|替代typst",
    "Element::toSvgX2d Element::solve Row Column Grid Stack Box Text Paragraph Progress GraphicsHub::cmdDraw",
    "shadow shadow::literals graphics",
    """auto page = Column(
    Header(
        H1("StuCanvas Shadow").color("#FFFFFF"),
        Spacer(),
        Badge("C++23").background("#1E3A8A").color("#93C5FD")
    ),
    Grid(
        Card(Text("GPU Usage"), Progress(0.82)),
        Card(P(Span("Native ").weight(FontWeight::Bold), Span("SkParagraph").color("#38BDF8")))
    ).columns({1_fr, 1_fr}).gap(20_px)
).fill().padding(32_px).gap(24_px).background("#09090B");
auto svgx = page.toSvgX2d({.widthPx = 1280.0, .heightPx = 720.0});
GraphicsHub hub;
auto img = hub.cmdDraw({.width = 1280, .height = 720, .items = {{.geometry = svgx}}});
hub.exportPng(img, "shadow_ui.png");
hub.submitAndReclaim();""",
    "Shadow solves layouts in pure C++23 and compiles directly to SvgX2d/SvgXDocument for GraphicsHub. No JSON export and no JS engine.",
)

recipe(
    "shadow_art_components",
    "2d",
    "shadow+art",
    "shadow+skia",
    "Shadow 艺术组件与数据可视化（毛玻璃、霓虹字、渐变字、环形仪表、折线图、柱状图）",
    "shadow|art|glass|glassmorphism|neon|gradient|sparkline|barchart|ringgauge|statcard|callout|dotgrid|艺术组件|毛玻璃|玻璃拟态|霓虹|渐变文字|折线图|柱状图|仪表盘|环形进度",
    "GlassCard GradientText NeonText RingGauge Sparkline BarChart StatCard Callout RadialGlow DotGrid",
    "shadow shadow::literals",
    """auto hero = Stack(
    DotGrid({.spacingPx = 24.0, .dotRadiusPx = 1.2}),
    RadialGlow(rgba(56, 189, 248, 0.35), 420_px).alignSelf(Align::Center),
    GlassCard(
        GradientText("Shadow Art", LinearGradient(Color{"#38BDF8"}, Color{"#C084FC"}, 90.0)),
        NeonText("VULKAN + SKIA", Color{"#38BDF8"}).fontSize(22_px),
        Row(
            RingGauge({.value01 = 0.86, .diameterPx = 120.0, .centerText = "86%", .subText = "GPU"}),
            StatCard({.label = "Throughput", .value = "142 FPS", .delta = "+18%", .sparklineValues = {62, 74, 71, 88, 95, 118, 142}}).grow(1)
        ).gap(20_px),
        BarChart({.items = {{.label = "Q1", .value = 42}, {.label = "Q2", .value = 68}, {.label = "Q3", .value = 91}}}),
        Callout(CalloutKind::Tip, "Native Vector Output", "Every glyph and chart compiles into SvgXPath.")
    ).width(920_px).alignSelf(Align::Center)
).fill().background("#09090B");
auto doc = hero.toSvgXDocument({.widthPx = 1280.0, .heightPx = 720.0});
return doc.nodeCount() == 0;""",
    "Art components are pure decoupled C++ factories producing Element trees backed by Canvas/SvgXPath.",
)

recipe(
    "shadow_skia_fx",
    "2d",
    "shadow+skia",
    "shadow+skia",
    "Shadow 完整 Skia 着色器、CSS 滤镜、路径特效与程序化 Canvas",
    "shadow|skia|shader|conic|perlin|noise|sksl|filter|backdropBlur|glow|sketchy|trimPath|canvas|着色器|滤镜|噪点|角向渐变|毛玻璃|手绘|程序化绘制",
    "ConicGradient PerlinNoiseSpec FilterSpec GlowSpec SketchySpec TrimPathSpec Canvas Element::filter Element::backdropBlur Element::textFill Element::textStroke",
    "shadow shadow::literals",
    """auto panel = Column(
    Box().size(180_px, 120_px).radius(16_px).background(ConicGradient({{0.0, "#38BDF8"}, {0.5, "#A855F7"}, {1.0, "#38BDF8"}})),
    Box().size(180_px, 80_px).radius(12_px).background(PerlinNoiseSpec{.fractal = true, .baseFreqX = 0.03, .baseFreqY = 0.03}),
    Text("Outlined").fontSize(42_px).textFill(LinearGradient("#FDE047", "#F97316", 90.0)).textStroke(1.5_px, "#FFFFFF"),
    Box().size(180_px, 60_px).background("#3B82F6").filter({.contrast = 1.2, .saturate = 1.4, .hueRotateDeg = 25.0})
).gap(16_px).padding(24_px);
return panel.toSvgXDocument({.widthPx = 640.0, .heightPx = 480.0}).nodeCount() == 0;""",
    "CSS FilterSpec compiles into Skia 4x5 colorMatrix + blur; ConicGradient and PerlinNoise compile into SvgXSkiaAttrs::customShader.",
)

recipe(
    "shadow_html_table",
    "2d",
    "shadow+html",
    "shadow+skia",
    "Shadow HTML 语义化表格、列表与文档排版",
    "shadow|table|thead|tbody|tr|th|td|ul|ol|li|blockquote|html|表格|列表|文档|语义",
    "Section Article H1 H2 P Ul Ol Li Table Thead Tbody Tr Th Td Blockquote CodeBlock",
    "shadow shadow::literals",
    """auto docPage = Article(
    H2("Benchmark Summary").color("#FFFFFF"),
    Table(
        Thead({Tr(Th("Engine"), Th("Layout"), Th("Output"))}),
        Tbody({
            Tr(Td("Shadow"), Td("Pure C++23 Flex+Grid"), Td("SvgX2d")),
            Tr(Td("Typst"), Td("External Script"), Td("SVG"))
        })
    ),
    Ul(Li("Zero scripting engine"), Li("Native SkParagraph glyph vectorization")),
    Blockquote("C++23 itself replaces JavaScript for layout logic and data binding.")
).width(720_px).padding(24_px).gap(16_px).background("#09090B");
return docPage.toSvgX2d({.widthPx = 800.0, .heightPx = 600.0}).document().nodeCount() == 0;""",
    "Table automatically aligns column widths across Thead and Tbody rows.",
)

recipe(
    "shadow_scientific_plots",
    "2d",
    "shadow+viz",
    "shadow+skia",
    "Shadow 科学可视化图表（多曲线折线图、散点回归图、热力图与科学色图）",
    "shadow|scientific|plot|lineplot|scatterplot|heatmap|colormap|viridis|plasma|turbo|科学可视化|折线图|曲线图|散点图|热力图|相关矩阵|色图",
    "LinePlot ScatterPlot Heatmap sampleColorMap LinePlotDesc ScatterPlotDesc HeatmapDesc ColorMapKind",
    "shadow shadow::literals",
    """auto panel = Grid(
    LinePlot({
        .title = "Loss Convergence",
        .xLabel = "Epoch",
        .series = {
            {.name = "Train", .ys = {1.8, 1.2, 0.85, 0.52, 0.34, 0.22, 0.16}, .color = Color{"#38BDF8"}, .fillArea = true},
            {.name = "Val", .ys = {1.9, 1.35, 0.98, 0.68, 0.49, 0.38, 0.31}, .color = Color{"#C084FC"}, .dashed = true},
        },
        .heightPx = 180.0,
    }),
    ScatterPlot({
        .title = "Throughput vs Batch",
        .series = {{.name = "GPU", .xs = {1, 2, 4, 8, 16}, .ys = {12, 23, 44, 78, 112}, .color = Color{"#4ADE80"}, .showTrendLine = true}},
        .heightPx = 180.0,
    }),
    Heatmap({
        .title = "Correlation Matrix",
        .values = {{1.0, 0.82, -0.35}, {0.82, 1.0, 0.14}, {-0.35, 0.14, 1.0}},
        .rowLabels = {"A", "B", "C"},
        .colLabels = {"A", "B", "C"},
        .colorMap = ColorMapKind::Viridis,
        .heightPx = 180.0,
    })
).columns({1_fr, 1_fr, 1_fr}).gap(20_px).padding(24_px);
return panel.toSvgX2d({.widthPx = 1280.0, .heightPx = 420.0}).document().nodeCount() == 0;""",
    "All scientific charts compile into crisp SVGX vector paths and support Viridis/Plasma/Inferno/CoolWarm/Turbo colormaps.",
)

recipe(
    "raw_geometry_construction",
    "modeling",
    "modeling+raw",
    "mesh+volume+brep+svgx",
    "裸构造（Raw Construction）：手写裸几何数据直接构造 Mesh3d / Volume3d / Brep3d / SvgX2d 并无缝接入 FBIP 链式变换",
    "raw|fromRaw|裸构造|手写几何|mesh|volume|brep|svgx|nurbs|voxel|polygon|segments|fbip|RawMesh3dDesc|RawVolume3dDesc|RawBrep3dDesc|RawSvgX2dDesc",
    "RawMesh3dDesc RawVolume3dDesc RawVolumeVoxel RawBrep3dDesc RawBrepFaceDesc RawSvgX2dDesc RawSvgXPathDesc Mesh3d::fromRaw Volume3d::fromRaw Brep3d::fromRaw SvgX2d::fromRaw",
    "modeling svgx",
    """auto mesh = Mesh3d::fromRaw({
    .positions = {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}},
    .polygons = {{0, 1, 2, 3}},
    .uvs = {0.f, 0.f, 1.f, 0.f, 1.f, 1.f, 0.f, 1.f},
}).translate({0.0, 0.0, 0.5});

auto vol = Volume3d::fromRaw({
    .width = 8, .height = 8, .depth = 8,
    .boundsMin = {-1.0, -1.0, -1.0},
    .boundsMax = {1.0, 1.0, 1.0},
    .sparseVoxels = {{3, 3, 3, 1.0f, 800.0f, 0.6f}, {4, 4, 4, 0.8f}},
}).smooth(1, 1);

auto brep = Brep3d::fromRaw({
    .vertices = {{0,0,0}, {1,0,0}, {0,1,0}, {0,0,1}},
    .faces = {{0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {2, 0, 3}},
    .makeSolid = true,
}).scale(1.5);

auto svg = SvgX2d::fromRaw({
    .width = 200.0, .height = 200.0,
    .paths = {{
        .id = "tri",
        .points = {{20.0, 180.0}, {100.0, 20.0}, {180.0, 180.0}},
        .closed = true,
        .fillColor = SvgXColor{56, 189, 248, 255},
        .strokeColor = SvgXColor{255, 255, 255, 255},
        .strokeWidth = 3.0,
    }},
}).translate({10.0, 10.0});
return (mesh.empty() || vol.empty() || brep.empty() || svg.document().nodeCount() == 0) ? 1 : 0;""",
    "All four core modeling types (Mesh3d, Volume3d, Brep3d, SvgX2d) support designated-initializer fromRaw(...) construction with full FBIP chaining.",
)

recipe(
    "shadow_graph_theory",
    "2d",
    "shadow+graph",
    "shadow+skia",
    "Shadow 图论与网络可视化（有向加权图、力导向布局、最短路径高亮）",
    "shadow|graph|network|dag|tree|dijkstra|shortest path|force directed|node|edge|图论|网络图|有向图|力导向|最短路径|拓扑|节点|边",
    "GraphView GraphViewDesc GraphNodeDesc GraphEdgeDesc GraphLayoutKind",
    "shadow shadow::literals",
    """auto graph = GraphView({
    .title = "Shortest Path DAG",
    .nodes = {
        {.id = "S", .label = "S", .color = Color{"#38BDF8"}, .highlighted = true},
        {.id = "A", .label = "A", .color = Color{"#818CF8"}, .highlighted = true},
        {.id = "B", .label = "B", .color = Color{"#94A3B8"}},
        {.id = "T", .label = "T", .color = Color{"#4ADE80"}, .highlighted = true},
    },
    .edges = {
        {.from = "S", .to = "A", .label = "2", .highlighted = true, .color = Color{"#38BDF8"}},
        {.from = "S", .to = "B", .label = "5"},
        {.from = "A", .to = "T", .label = "3", .highlighted = true, .color = Color{"#4ADE80"}},
        {.from = "B", .to = "T", .label = "4", .curved = true, .dashed = true},
    },
    .layout = GraphLayoutKind::ForceDirected,
    .heightPx = 280.0,
});
return graph.toSvgX2d({.widthPx = 640.0, .heightPx = 360.0}).document().nodeCount() == 0;""",
    "GraphView supports ForceDirected (Fruchterman-Reingold), Circular, and Manual normalized layouts with automatic arrowhead trimming.",
)

recipe(
    "shadow_stats_and_lists",
    "2d",
    "shadow+stats",
    "shadow+skia",
    "Shadow 统计图表与精致列表（直方图+密度曲线、箱线图、雷达图、环形图、排行榜、键值表、时间线）",
    "shadow|statistics|histogram|boxplot|radar|donut|ranked|leaderboard|keyvalue|timeline|统计|直方图|箱线图|雷达图|环形图|排行榜|列表|时间线",
    "Histogram BoxPlot RadarChart DonutChart RankedList KeyValueList TimelineList",
    "shadow shadow::literals",
    """auto board = Grid(
    Histogram({.title = "Latency (ms)", .samples = {1.1, 1.4, 1.6, 1.8, 1.9, 2.0, 2.1, 2.2, 2.5, 2.9}, .binCount = 6}),
    BoxPlot({.title = "Solver Spread", .groups = {{.label = "A", .samples = {10, 12, 13, 14, 15, 22}}, {.label = "B", .samples = {8, 9, 10, 11, 12}}}}),
    RadarChart({.title = "Profile", .axes = {"Speed", "Quality", "Memory", "Scale", "API"}, .series = {{.name = "Shadow", .values01 = {0.95, 0.92, 0.88, 0.90, 0.96}}}}),
    DonutChart({.title = "Frame Budget", .slices = {{.label = "Layout", .value = 18, .color = Color{"#38BDF8"}}, {.label = "Skia", .value = 52, .color = Color{"#A855F7"}}, {.label = "Encode", .value = 30, .color = Color{"#4ADE80"}}}, .centerValue = "4.2ms", .centerLabel = "TOTAL"}),
    RankedList({.title = "Top Kernels", .items = {{.title = "PathTrace", .value = 94.0, .valueText = "94%", .delta = "+6%"}}}),
    KeyValueList({.title = "Telemetry", .items = {{.key = "Backend", .value = "Vulkan 1.4", .badge = "ACTIVE"}}}),
    TimelineList({.title = "Milestones", .items = {{.time = "00:01", .title = "Solve Layout", .status = TimelineStatus::Completed}, {.time = "00:02", .title = "Compile SVGX", .status = TimelineStatus::Active}}})
).columns({1_fr, 1_fr}).gap(20_px).padding(24_px);
return board.toSvgX2d({.widthPx = 1280.0, .heightPx = 900.0}).document().nodeCount() == 0;""",
    "Histogram and BoxPlot compute bins, mean, standard deviation, quartiles, whiskers, and outliers directly from raw sample vectors.",
)

recipe(
    "shadow_animations",
    "2d",
    "shadow+animation",
    "shadow+skia",
    "Shadow 无状态元素级动画（书写动画、入场交错、裁剪揭示、关键帧、形变与增量缓存编译）",
    "shadow|animation|write|morph|enter|stagger|keyframes|ease|reveal|fadeIn|slideIn|scaleIn|cache|动画|书写动画|入场动画|交错|关键帧|形变|增量缓存|无状态",
    "Element::write Element::writeWindow Element::enter Element::staggerChildren Element::morphTo Element::clipReveal Element::fadeIn Element::slideIn Element::scaleIn Keyframes Ease shadowCacheStats",
    "shadow shadow::literals",
    """auto kf = Keyframes()
    .at(0.0, Style{}.opacity(0.0).scale(0.85))
    .at(1.0, Style{}.opacity(1.0).scale(1.0));
auto page = Column(
    H1("Shadow Write").writeWindow({.startSeconds = 0.0, .durationSeconds = 1.0, .config = {.enableStrokeGlow = true}}),
    Grid(
        Card(Text("Card A")),
        Card(Text("Card B")),
        Card(Text("Card C"))
    ).columns({1_fr, 1_fr, 1_fr}).gap(16_px).staggerChildren({.startSeconds = 0.2, .stepSeconds = 0.12, .durationSeconds = 0.5, .kind = EnterKind::SlideUp}),
    Box().size(120_px, 60_px).background("#38BDF8").animateWindow(kf, 0.1, 0.5)
).padding(32_px).gap(20_px).background("#09090B");
auto frameA = page.toSvgX2d({.widthPx = 1280.0, .heightPx = 720.0, .timeSeconds = 0.45});
auto frameB = page.toSvgX2d({.widthPx = 1280.0, .heightPx = 720.0, .timeSeconds = 0.90});
return frameA.document().nodeCount() == 0 || frameB.document().nodeCount() == 0;""",
    "External API is 100% stateless (pure function of CompileConfig::timeSeconds or direct progress). Static subtrees are silently reused via xxHash64 incremental caching.",
)

recipe(
    "storm_fluid_gas_cfd_simulation",
    "storm",
    "cfd+fluid+gas",
    "openlb+openfoam+flow",
    "Storm 流体与气体 CFD 模拟（卡门涡街 LBM 风洞、OpenFOAM 顶盖驱动方腔、Flow 3D 火焰/烟雾/爆炸与涡量云图）",
    "storm|cfd|fluid|gas|karman|vortex street|wind tunnel|lbm|openlb|openfoam|lid driven cavity|vorticity|pressure|fire|smoke|explosion|流体|气体|卡门涡街|风洞|涡量|压力场|方腔流|火焰|烟雾|爆炸",
    "LatticeBoltzmann2D::karmanVortexStreet LatticeBoltzmann2D::addCylinderObstacle LatticeBoltzmann2D::addBoxObstacle LbmBoundaryMode OpenFoamScene2D::withBoundaryMode FoamBoundaryMode FluidScene3D::firePlume FluidScene3D::smokeColumn FluidScene3D::explosionBurst velocityFieldColors meshFromVelocityField VelocityFieldVizMode VelocityFieldColorData",
    "storm graphics",
    """auto lbm = LatticeBoltzmann2D::karmanVortexStreet(160U, 64U, 0.01, 1.2, 160.0);
auto field = lbm.simulate(600U);
auto colors = velocityFieldColors(field, VelocityFieldVizMode::Vorticity);
auto vortMesh = meshFromVelocityField(field, VelocityFieldVizMode::Vorticity);
auto cavity = OpenFoamScene2D{}
    .withGrid(16U, 16U, 0.01)
    .withTimeStep(0.005)
    .withBoundaryMode(FoamBoundaryMode::LidDrivenCavity)
    .withLidVelocity(1.0)
    .simulate(25U);
auto fire = FluidScene3D::firePlume().withReadbackVelocity(true).simulate(8U, 1.0 / 60.0, 32U, 4U);
return field.uxMps.empty() || colors.cellColorsRgba.empty() || vortMesh.vertexCount() == 0U || cavity.uxMps.empty() || fire.frames.empty();""",
    "Storm CFD bridge returns renderer-agnostic Mesh3d & RGBA color arrays; users bind their own art and choose Vortex, Vector, or any renderer.",
)

recipe(
    "storm_liquid_thermal_turbulence_blast",
    "storm",
    "liquid+thermal+blast+turbulence",
    "wcsph+openlb_les+flow",
    "Storm 3D 液体 WCSPH、Smagorinsky LES 湍流、热对流温度场与爆炸冲击波（纯颜色/艺术绑定解耦）",
    "storm|liquid|water|lava|sph|dam break|turbulence|smagorinsky|les|thermal|temperature|buoyancy|convection|explosion|blast|shockwave|液体|水流|溃坝|岩浆|湍流|温度|热对流|爆炸|冲击波",
    "LiquidScene3D::damBreak LiquidScene3D::thermalMixingTank LiquidScene3D::liquidBlastSplash LiquidMaterialPreset liquidFrameColors meshFromLiquidFrame LiquidVizMode LatticeBoltzmann2D::thermalPlume LatticeBoltzmann2D::blastWave2D LatticeBoltzmann2D::withTurbulence LbmTurbulenceModel FluidScene3D::turbulentJet FluidScene3D::thermalConvection FluidScene3D::shockwaveBlast",
    "storm graphics",
    """auto dam = LiquidScene3D::damBreak(0.08, LiquidMaterialPreset::Water).simulate(10U, 10U);
auto liqMesh = meshFromLiquidFrame(dam.finalFrame(), LiquidVizMode::Speed);
auto plume = LatticeBoltzmann2D::thermalPlume(48U, 64U).simulate(80U);
auto tempMesh = meshFromVelocityField(plume, VelocityFieldVizMode::Temperature);
auto blast = FluidScene3D::shockwaveBlast().simulate(6U, 1.0 / 60.0, 32U, 6U);
return dam.empty() || liqMesh.vertexCount() == 0U || plume.temperatureK.empty() || tempMesh.vertexCount() == 0U || blast.empty();""",
    "Bridge functions emit renderer-agnostic Mesh3d and pure color data; callers choose Vector, Vortex, or custom art at the call site.",
)

recipe(
    "storm_character_skeleton_skin_hair_ipc",
    "storm",
    "character+ragdoll+skin+hair",
    "jolt+ipc_toolkit",
    "Storm 人体骨骼 Ragdoll、原生蒙皮软组织与 Cosserat 杆头发 + IPC 零穿透摩擦接触",
    "storm|humanoid|character|skeleton|bone|ragdoll|skinning|skin|flesh|hair|strand|cosserat|ipc|人体|骨骼|蒙皮|肌肉|软组织|头发|毛发|防穿透",
    "CharacterScene3D::humanoidWithHair CharacterScene3D::withIpcContact CharacterScene3D::withTargetPoseAt BoneDesc SkinnedMeshDesc HairSystemDesc skeletonMeshFromCharacterFrame skinnedMeshFromCharacterFrame hairMeshFromCharacterFrame",
    "storm graphics",
    """auto traj = CharacterScene3D::humanoidWithHair(20U, 6U)
    .withWind({2.5, 0.0, 0.4})
    .withIpcContact(true, 0.012, 0.0, 0.25)
    .simulate(12U, 12U);
auto skelMesh = skeletonMeshFromCharacterFrame(traj.finalFrame(), traj.boneParents);
auto skinMesh = skinnedMeshFromCharacterFrame(traj.finalFrame());
auto hairMesh = hairMeshFromCharacterFrame(traj.finalFrame());
return traj.empty() || !traj.finalFrame().ipcCollisionFree || skelMesh.vertexCount() == 0U || skinMesh.vertexCount() == 0U || hairMesh.vertexCount() == 0U;""",
    "100% powered by Jolt Physics + IPC Toolkit; bridge returns renderer-agnostic Mesh3d so users choose Vortex, Vector, or custom art.",
)

recipe(
    "storm_vehicle_and_openfoam_multiphysics",
    "storm",
    "vehicle+cfd+vof+shockwave",
    "jolt_vehicle+openfoam_interfoam+rhocentralfoam",
    "Storm 车辆动力学（Jolt 原生悬架/变速箱/差速器）与 OpenFOAM 工业多求解器（interFoam VOF / buoyantBoussinesqPimpleFoam / rhoCentralFoam 激波）",
    "storm|vehicle|car|suspension|tire|gearbox|differential|interfoam|vof|buoyant|rhocentralfoam|shockwave|supersonic|车辆|汽车|悬架|轮胎|差速器|两相流|热对流|超音速激波",
    "VehicleScene3D::sportsCar VehicleScene3D::offroadSuv VehicleScene3D::withControlAt vehicleChassisMeshFromFrame vehicleWheelsMeshFromFrame OpenFoamScene2D::thermalConvectionCavity OpenFoamScene2D::compressibleBlastWave FoamSolverKind FoamTurbulenceModel",
    "storm modeling",
    """auto drive = VehicleScene3D::sportsCar()
    .withControlAt(0U, 1.0, 0.15)
    .simulate(60U, 30U);
auto chassis = vehicleChassisMeshFromFrame(drive.finalFrame());
auto wheels = vehicleWheelsMeshFromFrame(drive.finalFrame());
auto thermal = OpenFoamScene2D::thermalConvectionCavity(16U, 16U).simulate(15U);
auto shock = OpenFoamScene2D::compressibleBlastWave(24U, 24U).simulate(15U);
return drive.empty() || chassis.vertexCount() == 0U || wheels.vertexCount() == 0U || thermal.temperatureK.empty() || shock.pressurePa.empty();""",
    "Zero hand-written physics algorithms: VehicleScene3D uses Jolt VehicleConstraint/WheeledVehicleController; LiquidScene3D uses OpenFOAM interFoam VOF; OpenFoamScene2D dispatches icoFoam/pimpleFoam/buoyantBoussinesqPimpleFoam/rhoCentralFoam.",
)

recipe(
    "storm_mechanical_mechanisms_chrono_jolt",
    "storm",
    "mechanism+constraints+gear+motor",
    "chrono+jolt",
    "Storm 工业机械机构与约束装置（Chrono 曲柄滑块/齿轮箱/四连杆/万向节/滚珠丝杠/伺服电机 + Jolt 滑轮/齿轮齿条/锥铰）",
    "storm|mechanism|crank slider|gear|gearbox|four bar|linkage|universal joint|screw|leadscrew|pulley|rack and pinion|motor|rsda|cylindrical|planar|机械机构|曲柄滑块|齿轮传动|齿轮箱|四连杆|万向节|滚珠丝杠|螺旋副|滑轮|齿轮齿条|伺服电机|扭转弹簧",
    "ChronoScene3D::crankSliderMechanism ChronoScene3D::gearTrainMechanism ChronoScene3D::fourBarLinkage ChronoScene3D::universalJointDriveshaft ChronoScene3D::addGearTransmission ChronoScene3D::addScrewJoint ChronoScene3D::addRotaryMotorSpeed ChronoScene3D::addLinearMotorSpeed ChronoScene3D::addRotationalSpringDamper Joint3DKind",
    "storm",
    """auto crank = ChronoScene3D::crankSliderMechanism(0.25, 0.70, 6.2831853).simulate(80U);
auto gears = ChronoScene3D::gearTrainMechanism(2.0, 6.0).simulate(60U);
auto fourBar = ChronoScene3D::fourBarLinkage().simulate(60U);
auto pulley = PhysicsScene3D{}
    .withGravity({0.0, -9.81, 0.0})
    .addBody("wA", {.motionType = BodyMotionType::Dynamic, .shape = {.kind = Shape3DKind::Box, .halfExtents = {0.1, 0.1, 0.1}}, .position = {-0.5, 1.0, 0.0}, .massKg = 1.0})
    .addBody("wB", {.motionType = BodyMotionType::Dynamic, .shape = {.kind = Shape3DKind::Box, .halfExtents = {0.1, 0.1, 0.1}}, .position = {0.5, 1.0, 0.0}, .massKg = 3.0})
    .addJoint("wA", "wB", {.kind = Joint3DKind::Pulley, .anchorAMeters = {-0.5, 1.1, 0.0}, .anchorBMeters = {0.5, 1.1, 0.0}, .fixedPointAMeters = {-0.5, 2.5, 0.0}, .fixedPointBMeters = {0.5, 2.5, 0.0}, .ratio = 1.0})
    .simulate(30U);
return crank.empty() || gears.empty() || fourBar.empty() || pulley.empty();""",
    "100% native Project Chrono 10.0.0 (RTLD_LOCAL plugin) and Jolt Physics constraints; zero hand-written constraint solvers.",
)

recipe(
    "vector_modeling_viz_factory_and_shadow_inline_math",
    "render",
    "vector+charts+primitives+math",
    "vector+shadow+typst",
    "Vector 通用 2D/3D 建模与科学可视化工厂（圆/弧/弹簧/标注/热力图/等值线/直方图/箱线图/极坐标/雷达图）+ Shadow 单行 Typst 轮廓公式",
    "vector|circle|arc|rect|polygon|line|spring|torsionSpring|dimension|planeGrid|vectorArrows|heatmap2d|contourPlot2d|histogram|boxPlot|polarPlot|radarChart|InlineMath|compileTypstMathOutlines|建模工厂|弹簧|尺寸标注|等值线|直方图|极坐标|雷达图|单行公式|数学轮廓",
    "Vector::circle Vector::arc Vector::rect Vector::polygon Vector::line Vector::spring Vector::torsionSpring Vector::dimension Vector::planeGrid Vector::vectorArrows Vector::heatmap2d Vector::contourPlot2d Vector::histogram Vector::boxPlot Vector::polarPlot Vector::radarChart InlineMath compileTypstMathOutlines",
    "modeling shadow",
    """auto wheel = Vector::circle({.radiusMeters = 0.8, .innerRadiusMeters = 0.25, .spokeCount = 6U});
auto arcArrow = Vector::arc({.radiusMeters = 1.0, .startAngleDeg = 10.0, .endAngleDeg = 140.0, .arrowEnd = true});
auto coil = Vector::spring({.startMeters = {-1.5, 0.0, 0.0}, .endMeters = {1.5, 0.0, 0.0}, .coils = 8U});
auto hist = Vector::histogram({.samples = {1.0, 1.5, 2.0, 2.2, 2.5, 3.0, 3.8}, .binCount = 5U});
auto formulaOutlines = stucanvas::shadow::compileTypstMathOutlines("I = sum_(i=1)^n m_i r_i^2", 28.0);
auto hud = stucanvas::shadow::Row(
    stucanvas::shadow::Text("Formula: "),
    stucanvas::shadow::InlineMath("E_k = 1/2 I omega^2")
).toSvgXDocument();
return wheel.empty() || arcArrow.empty() || coil.empty() || hist.empty() || formulaOutlines.width <= 0.0 || hud.width <= 0.0;""",
    "Zero scene-specific boilerplate: all Vector primitives work in any 3D plane (default XY), and Shadow InlineMath extracts tight-bounded Typst vector outlines with process-local caching.",
)

recipe(
    "storm_calculix_full_industrial_fea",
    "storm",
    "fea+buckling+dynamic+thermal+contact+shell+beam+fsi",
    "calculix+openfoam",
    "Storm CalculiX 2.23 全套工业有限元（屈曲/瞬态动力学/简谐扫频/热传导与热力耦合/多体接触与预紧力/超弹性与碳纤维各向异性/六面体与壳梁单元/离心力气压与OpenFOAM流固耦合）",
    "storm|fea|calculix|buckle|buckling|dynamic|transient|harmonic|steady state|heat transfer|thermal|film|radiate|contact|tie|pretension|arruda boyce|orthotropic|carbon fiber|creep|hex|c3d20r|shell|s8r|beam|b32|rigid body|centrifugal|pressure|symmetry|mpc|fsi|openfoam|屈曲|瞬态动力学|扫频|热传导|热力耦合|接触|预紧力|碳纤维|各向异性|蠕变|六面体|壳单元|梁单元|离心力|气压|流固耦合",
    "FeaScene3D::withHexBoxMesh FeaScene3D::withShellGridMesh FeaScene3D::withBeamChain FeaScene3D::addPart FeaScene3D::withDynamicTime FeaScene3D::withHarmonicSweep FeaScene3D::withCentrifugalLoad FeaScene3D::withPressureBox FeaScene3D::withSymmetryPlane FeaScene3D::withRigidBodyBox FeaScene3D::withMpcEquation FeaScene3D::withTemperatureBox FeaScene3D::withConvectionFilmBox FeaScene3D::withRadiationBox FeaScene3D::withTieContact FeaScene3D::withSurfaceContact FeaScene3D::withPretensionBox FeaScene3D::withFluidLoadFromOpenFoam FeaAnalysisKind FeaMaterialKind",
    "storm",
    """auto hexRes = FeaScene3D{}
    .withHexBoxMesh(4, 2, 2, {0.0, -0.05, -0.05}, {1.0, 0.05, 0.05}, true)
    .withMaterialPreset(FeaMaterialPreset::CarbonFiberComposite)
    .withFixedBox({-0.01, -0.1, -0.1}, {0.01, 0.1, 0.1})
    .withPressureBox({0.0, 0.04, -0.1}, {1.0, 0.06, 0.1}, {0.0, 1.0, 0.0}, 50000.0)
    .solve();
auto buckle = FeaScene3D{}
    .withBoxMesh(6, 2, 2, {0.0, -0.02, -0.02}, {1.0, 0.02, 0.02})
    .withMaterialPreset(FeaMaterialPreset::SteelA36)
    .withAnalysis(FeaAnalysisKind::Buckling)
    .withFixedBox({-0.01, -0.05, -0.05}, {0.01, 0.05, 0.05})
    .withForceBox({0.99, -0.05, -0.05}, {1.01, 0.05, 0.05}, {-1000.0, 0.0, 0.0})
    .solve();
auto thermal = FeaScene3D{}
    .withHexBoxMesh(4, 2, 2, {0.0, 0.0, 0.0}, {0.2, 0.05, 0.05}, false)
    .withMaterialPreset(FeaMaterialPreset::Aluminum6061)
    .withAnalysis(FeaAnalysisKind::HeatTransfer)
    .withTemperatureBox({-0.01, -0.01, -0.01}, {0.01, 0.06, 0.06}, 400.0)
    .withConvectionFilmBox({0.19, -0.01, -0.01}, {0.21, 0.06, 0.06}, 50.0, 300.0)
    .solve();
return hexRes.empty() || buckle.bucklingLoadFactors.empty() || thermal.temperaturesK.empty();""",
    "100% native CalculiX 2.23 industrial solver (C3D10/C3D20R/S8R/B32, buckling, dynamic, harmonic, thermal/coupled, contact/tie, orthotropic/Arruda-Boyce/creep, centrifugal/pressure/MPC, OpenFOAM FSI).",
)

# Keep bookmarks valid without advertising render backends missing from Scene3DBackend.
LEGACY = {"render_filament_pbr": "render_vortex", "render_cycles_pathtrace": "render_vortex"}

_INDEX_CACHE: dict[str, tuple[tuple[int, int], dict]] = {}


def _api_json_path() -> Path:
    return ROOT / "api" / "api.json"


def load_api_index() -> dict:
    """Load the C++26 reflection-generated api/api.json (cached by path + mtime/size)."""
    path = _api_json_path()
    if not path.is_file():
        return {
            "schema_version": 1,
            "generator": "missing",
            "stats": {},
            "diff": {},
            "types": [],
            "enums": [],
            "aliases": [],
            "functions": [],
            "type_conversions": [],
        }
    st = path.stat()
    sig = (st.st_mtime_ns, st.st_size)
    key = str(path)
    cached = _INDEX_CACHE.get(key)
    if cached and cached[0] == sig:
        return cached[1]
    data = json.loads(path.read_text(encoding="utf-8"))
    _INDEX_CACHE[key] = (sig, data)
    return data


def symbols():
    """Return normalized symbol records directly from the C++26 compiler-reflected api/api.json."""
    data = load_api_index()
    out = []

    methods_by_owner: dict[str, list[dict]] = {}
    for fn in data.get("functions", []):
        src = fn.get("source", {})
        rec = {
            "type": "function",
            "id": fn.get("id", ""),
            "name": fn["name"],
            "qualified": fn["qualified"],
            "namespace": fn.get("namespace", ""),
            "owner": fn.get("owner", ""),
            "kind": fn.get("kind", "function"),
            "signature": fn["signature"],
            "fbip": bool(fn.get("fbip", False)),
            "static": bool(fn.get("static", False)),
            "const": bool(fn.get("const", False)),
            "chainable": bool(fn.get("chainable", False)),
            "return_type": fn.get("return_type", ""),
            "parameters": fn.get("parameters", []),
            "required_arguments": fn.get("required_arguments", 0),
            "file": src.get("file", ""),
            "line": src.get("line", 0),
        }
        if "receiver" in fn:
            rec["receiver"] = fn["receiver"]
        if "doc" in fn:
            rec["doc"] = fn["doc"]
        out.append(rec)
        if fn.get("owner_qualified"):
            methods_by_owner.setdefault(fn["owner_qualified"], []).append(rec)

    for t in data.get("types", []):
        src = t.get("source", {})
        field_sigs = []
        for fld in t.get("fields", []):
            fsrc = fld.get("source", {})
            fsig = fld.get("signature", f"{fld['type']} {fld['name']};")
            field_sigs.append(fsig)
            out.append({
                "type": "field",
                "name": fld["name"],
                "qualified": fld["qualified"],
                "field_type": fld["type"],
                "signature": fsig,
                "file": fsrc.get("file", ""),
                "line": fsrc.get("line", 0),
            })
        trec = {
            "type": "struct",
            "name": t["name"],
            "qualified": t["qualified"],
            "namespace": t.get("namespace", ""),
            "fields": field_sigs,
            "methods": methods_by_owner.get(t["qualified"], []),
            "file": src.get("file", ""),
            "line": src.get("line", 0),
        }
        if "bases" in t:
            trec["bases"] = t["bases"]
        if "doc" in t:
            trec["doc"] = t["doc"]
        out.append(trec)

    for en in data.get("enums", []):
        src = en.get("source", {})
        erec = {
            "type": "enum",
            "name": en["name"],
            "qualified": en["qualified"],
            "namespace": en.get("namespace", ""),
            "underlying_type": en.get("underlying_type", ""),
            "values": en.get("values", []),
            "file": src.get("file", ""),
            "line": src.get("line", 0),
        }
        if "doc" in en:
            erec["doc"] = en["doc"]
        out.append(erec)

    for al in data.get("aliases", []):
        src = al.get("source", {})
        out.append({
            "type": "alias",
            "name": al["name"],
            "qualified": al["qualified"],
            "namespace": al.get("namespace", ""),
            "target_type": al.get("target_type", ""),
            "signature": al.get("signature", ""),
            "file": src.get("file", ""),
            "line": src.get("line", 0),
        })

    for tm in data.get("templates", []):
        src = tm.get("source", {})
        trec = {
            "type": tm.get("kind", "template"),
            "name": tm["name"],
            "qualified": tm["qualified"],
            "namespace": tm.get("namespace", ""),
            "owner": tm.get("owner", ""),
            "signature": tm.get("signature", ""),
            "file": src.get("file", ""),
            "line": src.get("line", 0),
        }
        if "doc" in tm:
            trec["doc"] = tm["doc"]
        out.append(trec)

    for v in data.get("variables", []):
        src = v.get("source", {})
        out.append({
            "type": "variable",
            "name": v["name"],
            "qualified": v["qualified"],
            "namespace": v.get("namespace", ""),
            "owner": v.get("owner", ""),
            "value_type": v.get("type", ""),
            "signature": v.get("signature", ""),
            "file": src.get("file", ""),
            "line": src.get("line", 0),
        })

    return out


def lookup(query):
    return _lookup(query, symbols())


def _lookup(query, snapshot):
    suffix = "::" + query.strip().lstrip(":").replace(".", "::").casefold()
    hits = [s for s in snapshot if ("::" + s["qualified"].casefold()).endswith(suffix)]
    # A type and its constructors share a name. Type lookup should show one summary.
    types = [s for s in hits if s["type"] not in ("function", "field")]
    return types or hits


def compact(item):
    return {k: v for k, v in item.items() if k not in ("fields", "methods")}


def summary(item):
    return {k: item[k] for k in ("id", "domain", "kind", "backend", "title")}


def describe(name, limit=10):
    hits = lookup(name)
    if len(hits) == 1:
        return hits[0]
    if not hits and name.strip():
        hits = [
            s for s in symbols() if name.casefold() in s["qualified"].casefold() and s["type"] != "function"
        ]
    if not hits:
        return {"match": None, "name": name}
    return {"match_count": len(hits), "matches": hits[:limit]}


def show(target):
    key = LEGACY.get(target, target)
    for r in RECIPES:
        if r["id"] == key:
            if target != key:
                return {
                    **r,
                    "requested_id": target,
                    "migration": "Scene3DBackend currently exposes Vortex only. This example targets Vortex.",
                }
            return r
    return describe(target)


def terms(query):
    return re.findall(r"[a-z0-9_.:]+|[\u3400-\u9fff]+", query.casefold())


def score_recipe(r, tokens):
    keywords = [w.casefold() for w in r["keywords"]]
    title = (r["title"] + " " + r["id"]).casefold()
    api = " ".join(r["entry_apis"]).casefold()
    score = 0
    for word in tokens:
        if word == r["id"]:
            score += 20
        elif word in keywords:
            score += 12
        elif word in title:
            score += 9
        elif word in api or word in " ".join(keywords):
            score += 5
        elif word in r["backend"] or word in r["kind"]:
            score += 3
        elif re.search(r"[\u3400-\u9fff]", word):
            score += sum(4 for k in keywords if len(k) >= 2 and k in word)
    return score


def score_symbol_doc(s, tokens):
    doc = s.get("doc")
    if not doc:
        return 0
    aliases = [a.casefold() for a in doc.get("aliases", [])]
    desc = (doc.get("description", "") + " " + doc.get("usage", "")).casefold()
    score = 0
    for word in tokens:
        if word in aliases:
            score += 16
        elif any(word in a or (len(a) >= 2 and a in word) for a in aliases):
            score += 10
        elif word in desc:
            score += 6
    return score


def find_conversion_paths(from_type: str, to_type: str, max_hops: int = 3, limit: int = 5):
    """Find shortest type conversion chains via BFS over compiler-reflected type_conversions."""
    data = load_api_index()
    edges = data.get("type_conversions", [])
    adj: dict[str, list[dict]] = {}
    canonical: dict[str, str] = {}
    for e in edges:
        adj.setdefault(e["from"], []).append(e)
        canonical[e["from"].casefold()] = e["from"]
        canonical[e["to"].casefold()] = e["to"]

    src = canonical.get(from_type.strip().split("::")[-1].casefold())
    dst = canonical.get(to_type.strip().split("::")[-1].casefold())
    if not src or not dst:
        return {
            "from": from_type,
            "to": to_type,
            "match": None,
            "reason": "Unknown source or target type in reflected conversion graph.",
        }
    if src == dst:
        return {"from": src, "to": dst, "match_count": 1, "paths": [[{"note": "identity"}]]}

    paths: list[list[dict]] = []
    queue: deque[tuple[str, list[dict], set[str]]] = deque([(src, [], {src})])
    while queue and len(paths) < limit:
        node, trail, visited = queue.popleft()
        if len(trail) >= max_hops:
            continue
        for edge in adj.get(node, []):
            nxt = edge["to"]
            if nxt == dst:
                paths.append(trail + [edge])
                if len(paths) >= limit:
                    break
            elif nxt not in visited and len(trail) + 1 < max_hops:
                queue.append((nxt, trail + [edge], visited | {nxt}))

    if not paths:
        return {
            "from": src,
            "to": dst,
            "match": None,
            "reason": f"No conversion path found within {max_hops} hops.",
        }
    return {"from": src, "to": dst, "match_count": len(paths), "paths": paths}


def find(query="", domain="", kind="", backend="", from_type="", to_type="", limit=5):
    if from_type and to_type:
        return find_conversion_paths(from_type, to_type, limit=limit)

    tokens = terms(query)
    if not tokens and not from_type:
        return {"match": None, "reason": "empty query"}

    filters = {"domain": domain.casefold(), "kind": kind.casefold(), "backend": backend.casefold()}
    ranked = []
    if tokens and not from_type:
        for r in RECIPES:
            if all(val in r[k].casefold() for k, val in filters.items()):
                score = score_recipe(r, tokens)
                if score:
                    ranked.append(
                        {
                            **summary(r),
                            "score": score,
                            "entry_apis": r["entry_apis"],
                            "next_cmd": "python3 ai_api.py show " + r["id"],
                        }
                    )
        ranked.sort(key=lambda r: (-r["score"], r["id"]))

    exact = []
    doc_hits = []
    others = []
    if not backend and not kind:
        ns = {"geometry": "modeling", "backend": "timeline"}.get(filters["domain"], filters["domain"])
        from_cf = from_type.strip().split("::")[-1].casefold()
        for s in symbols():
            if from_cf:
                owner_cf = s.get("owner", "").casefold()
                if owner_cf != from_cf:
                    continue
            if ns and ns not in s["qualified"].split("::")[1]:
                continue
            key = s["qualified"].casefold()
            if tokens and ("::" + key).endswith("::" + query.strip().casefold().replace(".", "::")):
                exact.append(compact(s))
            else:
                dscore = score_symbol_doc(s, tokens) if tokens else 0
                if dscore > 0:
                    doc_hits.append((dscore, compact(s)))
                elif not tokens or all(t in key for t in tokens):
                    others.append(compact(s))

    doc_hits.sort(key=lambda x: (-x[0], x[1]["qualified"]))
    doc_ranked = [item for _, item in doc_hits]

    if from_type:
        hits = exact + doc_ranked + others
    elif not any("::" in t or "." in t for t in tokens):
        # Merge recipe matches and documented API alias matches by relevance score
        combined = [(r["score"], 0, r["id"], r) for r in ranked] + [
            (sc, 1, item["qualified"], item) for sc, item in doc_hits
        ]
        combined.sort(key=lambda x: (-x[0], x[1], x[2]))
        hits = [item for _, _, _, item in combined] + exact + others
    else:
        hits = exact + doc_ranked + ranked + others
    if hits:
        return {"match_count": len(hits), "matches": hits[:limit]}
    return {
        "query": query,
        "match": None,
        "reason": "No matching recipe or indexed declaration. Check spelling, filters and module source.",
    }


def _semantic_python() -> str:
    env_py = os.environ.get("STUCANVAS_SEMANTIC_PYTHON", "").strip()
    if env_py:
        return env_py
    venv_py = ROOT / ".venv-semantic" / "bin" / "python"
    if venv_py.exists():
        return str(venv_py)
    return sys.executable


def semantic_search(
    query: str = "",
    build: bool = False,
    limit: int = 8,
    from_type: str = "",
    kind: str = "",
    fbip_only: bool = False,
    min_score: float = 0.0,
    all_overloads: bool = False,
    device: str = "cuda",
    model: str = "",
):
    script = ROOT / "scripts" / "ai_semantic.py"
    cmd = [_semantic_python(), "-B", str(script), "--root", str(ROOT), "--device", device]
    if model:
        cmd.extend(["--model", model])
    if build:
        cmd.append("--build")
    else:
        if not query.strip():
            return {"match": None, "reason": "empty query"}
        cmd.extend(["--query", query, "--limit", str(limit)])
        if from_type:
            cmd.extend(["--from", from_type])
        if kind:
            cmd.extend(["--kind", kind])
        if fbip_only:
            cmd.append("--fbip")
        if min_score > 0.0:
            cmd.extend(["--min-score", str(min_score)])
        if all_overloads:
            cmd.append("--all-overloads")
    proc = subprocess.run(cmd, capture_output=True, text=True)
    if proc.returncode != 0:
        err = (proc.stderr or proc.stdout).strip()
        return {"ok": False, "error": err or f"ai_semantic.py exited with code {proc.returncode}"}
    return json.loads(proc.stdout)


def spec():
    data = load_api_index()
    return {
        "language": "C++26",
        "reflection_generator": data.get("generator", "stucanvas_api_reflect"),
        "entry": "import stucanvas;",
        "commands": [
            'find "mesh reduction"',
            'find "simplify" --from Mesh3d',
            "find --from PointCloud3d --to Volume3d",
            'semantic "hollow out a CAD solid with wall thickness" --limit 8',
            'find "simulate cloth blowing in the wind" --semantic --limit 8',
            "semantic --build",
            "show render_vortex --cpp",
            "api Mesh3d --fbip",
            "api Mesh3d::simplify",
            "struct DrawRequest",
            "list",
            "check",
            "check --undocumented",
            "check --stale",
            "diff",
        ],
        "rules": [
            "C++26 compiler reflection (api/api.generated.json -> api/api.json) is the sole source of truth for API declarations.",
            "Rebuild index after C++ module changes: cmake --build build-gcc-dev --target stucanvas_api_index",
            "Use stucanvas::modeling for Mesh3d, Brep3d, Volume3d, PointCloud3d, SvgX2d and Vector.",
            "FBIP: capture the return value. Lvalues branch by copy. Chain temporaries; never pass the explicit this parameter.",
            "Use designated initializers in field order. Check enum values and units with api before writing calls.",
            "Use ArtStore + DrawRequest.items + GraphicsHub::cmdDraw. Keep the store alive. Export with exportPng.",
        ],
        "stats": data.get("stats", {}),
        "modules": {p.stem: p.name for p in sorted(ROOT.glob("src/*.cppm"))},
        "recipes": [r["id"] for r in RECIPES],
    }


def check(undocumented: bool = False, stale: bool = False):
    data = load_api_index()
    snapshot = symbols()
    if undocumented:
        missing_docs = sorted({
            f"{f['owner']}::{f['name']}"
            for f in data.get("functions", [])
            if f.get("fbip") and "doc" not in f
        })
        return {
            "ok": True,
            "undocumented_fbip_count": len(missing_docs),
            "undocumented_fbip": missing_docs,
        }
    if stale:
        stale_list = data.get("diff", {}).get("stale_descriptions", [])
        return {
            "ok": len(stale_list) == 0,
            "stale_count": len(stale_list),
            "stale_descriptions": stale_list,
        }
    missing = {r["id"]: [e for e in r["entry_apis"] if not _lookup(e, snapshot)] for r in RECIPES}
    missing = {k: v for k, v in missing.items() if v}
    stale_list = data.get("diff", {}).get("stale_descriptions", [])
    stored_hashes = data.get("source_hashes", {})
    outdated_modules = []
    if stored_hashes:
        current_hashes = {
            str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(ROOT.glob("src/*.cppm"))
        }
        for mod in sorted(set(stored_hashes) | set(current_hashes)):
            if stored_hashes.get(mod) != current_hashes.get(mod):
                outdated_modules.append(mod)
    return {
        "ok": (not missing) and (not stale_list) and (not outdated_modules),
        "recipes": len(RECIPES),
        "declarations": len(snapshot),
        "stats": data.get("stats", {}),
        "missing": missing,
        "stale_descriptions": stale_list,
        "outdated_modules": outdated_modules,
    }


def diff():
    data = load_api_index()
    return {
        "generator": data.get("generator", ""),
        "stats": data.get("stats", {}),
        "diff": data.get("diff", {}),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("spec", help="Compact agent instructions")
    sub.add_parser("list", help="List recipes")
    sub.add_parser("diff", help="Show API additions, removals, and signature changes from last reflection build")
    chk = sub.add_parser("check", help="Check recipe entry points, undocumented FBIP APIs, or stale descriptions")
    chk.add_argument("--undocumented", action="store_true", help="List FBIP methods missing human descriptions")
    chk.add_argument("--stale", action="store_true", help="List stale entries in api/api.descriptions.json")
    for action in ("show", "struct", "api"):
        cmd = sub.add_parser(action, help="Recipe ID or exported type, enum, alias or overloaded function")
        cmd.add_argument("name")
        if action == "show":
            cmd.add_argument("--cpp", action="store_true", help="Print only the C++ source for a recipe")
        if action == "api":
            cmd.add_argument("--fbip", action="store_true", help="Show only value-returning chain methods")
    search = sub.add_parser("find", help="Search English/Chinese recipes, reflected APIs, or type conversion paths")
    search.add_argument("query", nargs="?", default="")
    for flag in ("domain", "kind", "backend"):
        search.add_argument("--" + flag, default="")
    search.add_argument("--from", dest="from_type", default="", help="Filter by receiver/input type or conversion source")
    search.add_argument("--to", dest="to_type", default="", help="Target type for automatic conversion path search")
    search.add_argument("--semantic", action="store_true", help="Run GPU semantic vector similarity search via api/api.semantic.db")
    search.add_argument("--fbip", action="store_true", help="With --semantic, restrict candidates to FBIP methods")
    search.add_argument("--device", default="cuda", help="With --semantic, compute device (cuda, auto, cpu)")
    search.add_argument("--limit", type=int, default=5)
    sem = sub.add_parser("semantic", help="GPU-accelerated semantic vector database build and multi-candidate matching")
    sem.add_argument("query", nargs="?", default="", help="Natural language query (English or Chinese)")
    sem.add_argument("--build", action="store_true", help="Build or rebuild api/api.semantic.db on GPU")
    sem.add_argument("--from", dest="from_type", default="", help="Filter candidates by owner/receiver type")
    sem.add_argument("--kind", default="", help="Filter candidates by kind (function, type, enum, template, recipe)")
    sem.add_argument("--fbip", action="store_true", help="Restrict candidates to FBIP chainable methods")
    sem.add_argument("--limit", type=int, default=8, help="Number of ranked candidates to return")
    sem.add_argument("--min-score", type=float, default=0.0, help="Minimum cosine similarity threshold")
    sem.add_argument("--all-overloads", action="store_true", help="Do not collapse duplicate overload names")
    sem.add_argument("--device", default="cuda", help="Compute device: cuda (default), auto, or cpu")
    sem.add_argument("--model", default="", help="Optional SentenceTransformer model override")
    args = parser.parse_args()
    if args.cmd == "find":
        if args.limit < 1:
            parser.error("--limit must be positive")
        if args.semantic:
            out = semantic_search(
                query=args.query,
                limit=args.limit,
                from_type=args.from_type,
                kind=args.kind,
                fbip_only=args.fbip,
                device=args.device,
            )
        else:
            out = find(args.query, args.domain, args.kind, args.backend, args.from_type, args.to_type, args.limit)
    elif args.cmd == "semantic":
        if not args.build and args.limit < 1:
            parser.error("--limit must be positive")
        if not args.build and not args.query.strip():
            parser.error("semantic requires a query string or --build")
        out = semantic_search(
            query=args.query,
            build=args.build,
            limit=args.limit,
            from_type=args.from_type,
            kind=args.kind,
            fbip_only=args.fbip,
            min_score=args.min_score,
            all_overloads=args.all_overloads,
            device=args.device,
            model=args.model,
        )
    elif args.cmd == "list":
        out = {"count": len(RECIPES), "recipes": list(map(summary, RECIPES))}
    elif args.cmd == "spec":
        out = spec()
    elif args.cmd == "check":
        out = check(undocumented=args.undocumented, stale=args.stale)
    elif args.cmd == "diff":
        out = diff()
    elif args.cmd == "show":
        out = show(args.name)
        if args.cpp:
            if "recipe" not in out:
                parser.error("--cpp requires a recipe id from list")
            if "migration" in out:
                print(out["migration"], file=sys.stderr)
            print(out["recipe"])
            return 0
    else:
        out = describe(args.name)
        if getattr(args, "fbip", False):
            if "methods" not in out:
                parser.error("--fbip requires an exact class or struct name")
            out = {
                "qualified": out["qualified"],
                "methods": [m["signature"] for m in out["methods"] if m["fbip"]],
            }
    print(json.dumps(out, ensure_ascii=False, indent=2))
    return 1 if out.get("ok") is False else 0


if __name__ == "__main__":
    raise SystemExit(main())
