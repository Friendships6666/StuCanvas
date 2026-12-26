"""Regression tests for the live, build-independent API guide."""

import json
import subprocess
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ai_api as api


class DiscoveryTests(unittest.TestCase):
    def test_every_recipe_resolves(self):
        self.assertEqual(api.check()["missing"], {})
        self.assertEqual(len({r["id"] for r in api.RECIPES}), len(api.RECIPES))
        for item in api.RECIPES:
            self.assertNotIn("GeometryGraph", item["recipe"])
            self.assertNotIn("GeoArtDag", item["recipe"])
            self.assertIn("import stucanvas;", item["recipe"])
        self.assertIn("migration", api.show("render_cycles_pathtrace"))

    def test_keywords_and_filters(self):
        for term, key in {
            "vortex": "render_vortex",
            "V8发动机渲染": "render_vortex",
            "openpbr": "openpbr",
            "FBIP": "fbip",
            "SVGX 布尔": "2d_svgx_geometry",
            "网格水密性检查": "geometry_inspect",
            "typst": "typst",
            "车削": "revolve_polygon",
            "圆角长方体": "rounded_box",
            "brep": "3d_brep_cad",
            "玻璃拟态": "shadow_art_components",
            "RingGauge": "shadow_art_components",
            "shadow 表格": "shadow_html_table",
            "图论": "shadow_graph_theory",
            "热力图": "shadow_scientific_plots",
            "箱线图": "shadow_stats_and_lists",
            "shadow 书写动画": "shadow_animations",
            "MatCap 光栅化": "vector_3d_raster",
            "3D 向量场": "vector_field_and_arrows",
            "双向绑定 全息": "vector_fbip_animations",
            "Vortex 双向绑定 材质动画": "vortex_bidirectional_art",
            "资源艺术绑定 RenderObject": "render_object_fbip",
            "3D 柱状图 饼图": "vector_3d_charts",
            "3D 曲面 网络图": "vector_3d_graph_and_surface",
            "区间算术 点云艺术": "interval_pointcloud_art",
            "程序化建模 自动UV 放样": "procedural_modeling_uv_noise",
            "后期处理 泛光 色调映射": "photographic_postprocess",
            "FBIP物理 跨进程缓存": "physics_fbip_cross_process_cache",
            "布料 裙子 丝绸 风场": "physics_cloth_wind_simulation",
            "IPC 旗帜 空气动力学": "physics_ipc_airflow",
            "关节 铰链 弹簧 射线检测": "physics_joints_and_raycast",
            "多物理场 Chrono OpenLB OpenFOAM": "multiphysics_fbip_six_backends",
            "Storm 有限元 应力云图 弹塑性": "storm_industrial_fea_calculix_cgal",
            "Storm 流体 气体 卡门涡街 火焰": "storm_fluid_gas_cfd_simulation",
            "Storm 液体 溃坝 湍流 温度 爆炸冲击波": "storm_liquid_thermal_turbulence_blast",
            "Storm 人体 骨骼 蒙皮 头发 IPC": "storm_character_skeleton_skin_hair_ipc",
            "Storm 车辆 悬架 差速器 超音速激波": "storm_vehicle_and_openfoam_multiphysics",
            "Storm 机械机构 曲柄滑块 齿轮箱 四连杆 万向节 滑轮": "storm_mechanical_mechanisms_chrono_jolt",
        }.items():
            with self.subTest(term=term):
                self.assertEqual(api.find(term, limit=1)["matches"][0]["id"], key)
        self.assertIsNone(api.find("vortex", domain="sound")["match"])
        self.assertIsNone(api.find("Mesh3d::box", backend="nonexistent")["match"])
        self.assertIsNone(api.find("  ")["match"])
        self.assertEqual(
            api.find("cube", domain="geometry", kind="mesh")["matches"][0]["id"], "3d_mesh_primitive"
        )

    def test_declarations(self):
        self.assertEqual(len(api.describe("Point3d")["fields"]), 3)
        self.assertIn("Vortex = 1", api.describe("Scene3DBackend")["values"])
        self.assertIn("imguiCallback", " ".join(api.describe("DrawRequest")["fields"]))
        self.assertNotIn("designatedInitOnly", " ".join(api.describe("DrawRequest")["fields"]))
        self.assertEqual(api.describe("PlotInterval")["type"], "alias")
        self.assertIn("1280", api.describe("DrawRequest.width")["signature"])
        self.assertEqual(api.describe("Mesh3D")["name"], "Mesh3d")
        self.assertEqual(api.describe("Mesh3d.scale")["match_count"], 2)
        self.assertIsNone(api.describe("GraphicsHub::drawImGui")["match"])
        self.assertFalse(api.lookup("Mesh3d::applyTranslateImpl"))
        self.assertFalse(api.lookup("OcctShapeHolder"))
        self.assertNotIn("return ", api.describe("Mat4d::identity")["signature"])
        self.assertIn("customShader = nullptr", api.describe("GraphicsHub::cmdBlendImages")["signature"])
        for t in ["Mesh3d", "Brep3d", "SvgX2d", "Volume3d", "Vector", "RenderObject", "VectorArtNode", "OpenPbrMaterialNode", "AnimeMaterialNode", "VolumeMaterialNode", "PointCloud3d", "TextureCanvas", "PostProcessConfig", "PhysicsScene3D", "PhysicsScene2D", "FluidScene3D", "ChronoScene3D", "LatticeBoltzmann2D", "OpenFoamScene2D", "LiquidScene3D", "CharacterScene3D", "VehicleScene3D", "FeaScene3D", "Element", "Style"]:
            self.assertTrue(any(m["fbip"] for m in api.describe(t)["methods"]), t)
        for t in ["Mesh3d", "Brep3d", "SvgX2d"]:
            for method in ["placeAt", "subtract", "intersect", "unite"]:
                hits = api.lookup(t + "::" + method)
                self.assertTrue(hits)
                for hit in hits:
                    self.assertTrue(hit["fbip"])
                    self.assertIn(
                        method, (api.ROOT / hit["file"]).read_text().splitlines()[hit["line"] - 1]
                    )

    def test_cpp_output(self):
        code = subprocess.check_output(
            [sys.executable, "-B", str(api.ROOT / "ai_api.py"), "show", "render_vortex", "--cpp"],
            text=True,
        )
        self.assertEqual(code.strip(), api.show("render_vortex")["recipe"])

    def test_cli(self):
        for args in [
            ("list",),
            ("spec",),
            ("check",),
            ("show", "render_vortex"),
            ("api", "Mesh3d", "--fbip"),
            ("struct", "Point3d"),
            ("find", "vortex"),
        ]:
            out = subprocess.check_output(
                [sys.executable, "-B", str(api.ROOT / "ai_api.py"), *args], cwd=api.ROOT / "tests"
            )
            self.assertTrue(json.loads(out))


if __name__ == "__main__":
    unittest.main()
