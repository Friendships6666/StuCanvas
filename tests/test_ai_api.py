"""Regression tests for the C++26 Reflection-driven API discovery guide."""

import json
import subprocess
import sys
import unittest
from tempfile import TemporaryDirectory
from unittest.mock import patch
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import ai_api as api


class DiscoveryTests(unittest.TestCase):
    def test_reflection_index_tracks_live_updates(self):
        with TemporaryDirectory() as directory, patch.object(api, "ROOT", Path(directory)):
            api_dir = api.ROOT / "api"
            api_dir.mkdir()
            self.assertEqual(api.symbols(), [])
            path = api_dir / "api.json"
            path.write_text(json.dumps({
                "schema_version": 1,
                "types": [{"name": "Red", "namespace": "demo", "qualified": "demo::Red", "fields": [], "source": {"file": "src/test.cppm", "line": 1}}],
                "enums": [], "aliases": [], "functions": [], "type_conversions": [],
            }))
            self.assertTrue(api.lookup("demo::Red"))
            path.write_text(json.dumps({
                "schema_version": 1,
                "types": [{"name": "Sky", "namespace": "demo", "qualified": "demo::Sky", "fields": [], "source": {"file": "src/test.cppm", "line": 1}}],
                "enums": [], "aliases": [], "functions": [], "type_conversions": [],
            }))
            self.assertFalse(api.lookup("demo::Red"))
            self.assertTrue(api.lookup("demo::Sky"))
            path.unlink()
            self.assertEqual(api.symbols(), [])

    def test_reflection_metadata_and_type_conversions(self):
        simp = api.describe("Mesh3d::simplify")
        self.assertTrue(simp["fbip"])
        self.assertTrue(simp["chainable"])
        self.assertEqual(simp["receiver"]["passing"], "value")
        self.assertEqual(simp["required_arguments"], 0)
        self.assertEqual(simp["parameters"][0]["name"], "targetEdgeRatio")
        self.assertTrue(simp["parameters"][0]["has_default"])
        self.assertIn("doc", simp)

        # Natural-language alias search ranks Mesh3d::simplify #1
        res = api.find("mesh reduction", limit=1)
        self.assertEqual(res["matches"][0]["qualified"], "stucanvas::modeling::Mesh3d::simplify")

        # Receiver-filtered search
        from_mesh = api.find("simplify", from_type="Mesh3d", limit=3)
        self.assertTrue(any(m["qualified"].endswith("Mesh3d::simplify") for m in from_mesh["matches"]))

        # Automatic BFS type-conversion pathfinding from reflected graph
        p2v = api.find(from_type="PointCloud3d", to_type="Volume3d", limit=3)
        self.assertGreaterEqual(p2v["match_count"], 1)
        s2v = api.find(from_type="SvgX2d", to_type="Volume3d", limit=3)
        self.assertGreaterEqual(s2v["match_count"], 1)
        self.assertEqual(s2v["paths"][0][0]["api"], "SvgX2d::toMesh3d")
        self.assertEqual(s2v["paths"][0][1]["api"], "Mesh3d::toVolume")

        # Check undocumented (100% FBIP coverage), stale (0), and diff
        self.assertTrue(api.check(stale=True)["ok"])
        self.assertEqual(api.check(undocumented=True)["undocumented_fbip_count"], 0)
        self.assertEqual(api.diff()["stats"]["fbip_methods"], 792)

        # Verify templates, operators, variables, and base classes are reflected
        self.assertEqual(api.describe("LambdaSelector")["type"], "class_template")
        self.assertEqual(api.describe("ModelGroup::of")["type"], "method_template")
        self.assertEqual(api.describe("shadow::Row")["type"], "function_template")
        self.assertEqual(api.describe("TimeSpan::operator+")["name"], "operator+")
        self.assertIn("std::runtime_error", api.describe("StuCanvasError")["bases"])

        # Strict index hygiene invariants: zero {aka} noise, zero unresolved defaults, zero duplicate IDs,
        # zero verbose stdlib string spellings, zero outdated modules, qualified --from/--to supported
        idx = api.load_api_index()
        funcs = idx["functions"]
        self.assertEqual(sum(1 for f in funcs if "{aka" in f["signature"]), 0)
        self.assertEqual(sum(1 for f in funcs if "= ..." in f["signature"]), 0)
        self.assertEqual(sum(1 for f in funcs if "__cxx11::basic_string" in f["signature"] or "basic_string_view<char>" in f["signature"]), 0)
        self.assertEqual(len({f["id"] for f in funcs}), len(funcs))
        self.assertEqual(api.check()["outdated_modules"], [])
        q2v = api.find(from_type="stucanvas::modeling::PointCloud3d", to_type="stucanvas::modeling::Volume3d", limit=2)
        self.assertGreaterEqual(q2v["match_count"], 1)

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
            "Vector 建模工厂 弹簧 等值线 雷达图 单行公式": "vector_modeling_viz_factory_and_shadow_inline_math",
            "Storm CalculiX 屈曲 瞬态动力学 热力耦合 接触 壳单元 离心力": "storm_calculix_full_industrial_fea",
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
            ("check", "--undocumented"),
            ("check", "--stale"),
            ("diff",),
            ("show", "render_vortex"),
            ("api", "Mesh3d", "--fbip"),
            ("api", "Mesh3d::simplify"),
            ("struct", "Point3d"),
            ("find", "vortex"),
            ("find", "mesh reduction"),
            ("find", "--from", "SvgX2d", "--to", "Volume3d"),
        ]:
            out = subprocess.check_output(
                [sys.executable, "-B", str(api.ROOT / "ai_api.py"), *args], cwd=api.ROOT / "tests"
            )
            self.assertTrue(json.loads(out))


    def test_gpu_semantic_vector_search(self):
        db_path = api.ROOT / "api" / "api.semantic.db"
        if not db_path.exists():
            self.skipTest("api/api.semantic.db not built")

        # 1. English semantic query returns multiple GPU-ranked candidates with Brep3d::shell & Mesh3d::shell at top
        en = api.semantic_search("hollow out a CAD solid with wall thickness", limit=5)
        self.assertIn("cuda", en["device"].lower())
        self.assertEqual(en["match_count"], 5)
        top_qualified = [m["qualified"] for m in en["matches"]]
        self.assertIn("stucanvas::modeling::Brep3d::shell", top_qualified[:3])
        self.assertIn("stucanvas::modeling::Mesh3d::shell", top_qualified[:3])
        scores = [m["semantic_score"] for m in en["matches"]]
        self.assertEqual(scores, sorted(scores, reverse=True))

        # 2. Cross-lingual Chinese query + receiver/FBIP filter via CLI `find --semantic`
        raw = subprocess.check_output(
            [
                sys.executable,
                "-B",
                str(api.ROOT / "ai_api.py"),
                "find",
                "简化三角网格降低面数",
                "--semantic",
                "--from",
                "Mesh3d",
                "--fbip",
                "--limit",
                "4",
            ],
            cwd=api.ROOT / "tests",
        )
        zh = json.loads(raw)
        self.assertIn("cuda", zh["device"].lower())
        self.assertEqual(zh["match_count"], 4)
        self.assertTrue(all(m["fbip"] and m["owner"] == "Mesh3d" for m in zh["matches"]))
        self.assertIn("stucanvas::modeling::Mesh3d::simplify", [m["qualified"] for m in zh["matches"][:3]])


if __name__ == "__main__":
    unittest.main()
