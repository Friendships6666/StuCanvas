import json
import math
import os
import sys
import numpy as np
import bpy
from mathutils import Vector

argv = sys.argv
out_dir = argv[argv.index("--") + 1] if "--" in argv else "cycles_parity_output"
cases_path = os.path.join(out_dir, "cases.json")
with open(cases_path, "r") as f:
    data = json.load(f)

W = data["width"]
H = data["height"]
SAMPLES = data["samples"]
BOUNCES = data["bounces"]

# Mapping from Cycles NodeType name -> Blender ShaderNode bl_idname
CYCLES_TO_BLENDER = {
    "sky_texture": "ShaderNodeTexSky",
    "environment_texture": "ShaderNodeTexEnvironment",
    "image_texture": "ShaderNodeTexImage",
    "gradient_texture": "ShaderNodeTexGradient",
    "noise_texture": "ShaderNodeTexNoise",
    "gabor_texture": "ShaderNodeTexGabor",
    "voronoi_texture": "ShaderNodeTexVoronoi",
    "white_noise_texture": "ShaderNodeTexWhiteNoise",
    "wave_texture": "ShaderNodeTexWave",
    "magic_texture": "ShaderNodeTexMagic",
    "checker_texture": "ShaderNodeTexChecker",
    "brick_texture": "ShaderNodeTexBrick",
    "normal": "ShaderNodeNormal",
    "mapping": "ShaderNodeMapping",
    "rgb_to_bw": "ShaderNodeRGBToBW",
    "metallic_bsdf": "ShaderNodeBsdfMetallic",
    "glossy_bsdf": "ShaderNodeBsdfGlossy",
    "glass_bsdf": "ShaderNodeBsdfGlass",
    "refraction_bsdf": "ShaderNodeBsdfRefraction",
    "toon_bsdf": "ShaderNodeBsdfToon",
    "sheen_bsdf": "ShaderNodeBsdfSheen",
    "diffuse_bsdf": "ShaderNodeBsdfDiffuse",
    "principled_bsdf": "ShaderNodeBsdfPrincipled",
    "translucent_bsdf": "ShaderNodeBsdfTranslucent",
    "transparent_bsdf": "ShaderNodeBsdfTransparent",
    "ray_portal_bsdf": "ShaderNodeBsdfRayPortal",
    "subsurface_scattering": "ShaderNodeSubsurfaceScattering",
    "emission": "ShaderNodeEmission",
    "background_shader": "ShaderNodeBackground",
    "holdout": "ShaderNodeHoldout",
    "ambient_occlusion": "ShaderNodeAmbientOcclusion",
    "absorption_volume": "ShaderNodeVolumeAbsorption",
    "scatter_volume": "ShaderNodeVolumeScatter",
    "volume_coefficients": "ShaderNodeVolumeCoefficients",
    "principled_volume": "ShaderNodeVolumePrincipled",
    "geometry": "ShaderNodeNewGeometry",
    "texture_coordinate": "ShaderNodeTexCoord",
    "uvmap": "ShaderNodeUVMap",
    "light_path": "ShaderNodeLightPath",
    "light_falloff": "ShaderNodeLightFalloff",
    "object_info": "ShaderNodeObjectInfo",
    "volume_info": "ShaderNodeVolumeInfo",
    "vertex_color": "ShaderNodeVertexColor",
    "particle_info": "ShaderNodeParticleInfo",
    "point_info": "ShaderNodePointInfo",
    "value": "ShaderNodeValue",
    "color": "ShaderNodeRGB",
    "add_closure": "ShaderNodeAddShader",
    "mix_closure": "ShaderNodeMixShader",
    "invert": "ShaderNodeInvert",
    "mix": "ShaderNodeMixRGB",
    "mix_color": "ShaderNodeMix",
    "mix_float": "ShaderNodeMix",
    "mix_vector": "ShaderNodeMix",
    "mix_vector_non_uniform": "ShaderNodeMix",
    "combine_color": "ShaderNodeCombineColor",
    "combine_xyz": "ShaderNodeCombineXYZ",
    "separate_color": "ShaderNodeSeparateColor",
    "separate_xyz": "ShaderNodeSeparateXYZ",
    "get_vector_component": "ShaderNodeVectorMath",  # handled specially if needed
    "gamma": "ShaderNodeGamma",
    "brightness_contrast": "ShaderNodeBrightContrast",
    "hsv": "ShaderNodeHueSaturation",
    "attribute": "ShaderNodeAttribute",
    "camera_info": "ShaderNodeCameraData",
    "fresnel": "ShaderNodeFresnel",
    "layer_weight": "ShaderNodeLayerWeight",
    "wireframe": "ShaderNodeWireframe",
    "wavelength": "ShaderNodeWavelength",
    "blackbody": "ShaderNodeBlackbody",
    "map_range": "ShaderNodeMapRange",
    "vector_map_range": "ShaderNodeMapRange",
    "clamp": "ShaderNodeClamp",
    "math": "ShaderNodeMath",
    "boolean_math": "FunctionNodeBooleanMath",
    "integer_math": "FunctionNodeIntegerMath",
    "vector_math": "ShaderNodeVectorMath",
    "vector_rotate": "ShaderNodeVectorRotate",
    "vector_transform": "ShaderNodeVectorTransform",
    "bump": "ShaderNodeBump",
    "rgb_curves": "ShaderNodeRGBCurve",
    "vector_curves": "ShaderNodeVectorCurve",
    "float_curve": "ShaderNodeFloatCurve",
    "rgb_ramp": "ShaderNodeValToRGB",
    "set_normal": "ShaderNodeSetNormal",
    "normal_map": "ShaderNodeNormalMap",
    "radial_tiling": "ShaderNodeRadialTiling",
    "tangent": "ShaderNodeTangent",
    "bevel": "ShaderNodeBevel",
    "displacement": "ShaderNodeDisplacement",
    "vector_displacement": "ShaderNodeVectorDisplacement",
    "raycast": "ShaderNodeRaycast",
    "scene_time": "ShaderNodeSceneTime",
    "aov_output": "ShaderNodeOutputAOV",
}


def setup_scene():
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "OPTIX"
    prefs.refresh_devices()
    for d in prefs.devices:
        d.use = (d.type == "OPTIX")
    if not any(d.use for d in prefs.devices):
        raise RuntimeError("Blender parity requires an available OptiX GPU")
    scene.cycles.device = "GPU"
    scene.cycles.samples = SAMPLES
    scene.cycles.use_adaptive_sampling = True
    scene.cycles.adaptive_threshold = 0.0025
    scene.cycles.use_denoising = False
    scene.cycles.max_bounces = BOUNCES
    scene.cycles.diffuse_bounces = min(4, BOUNCES)
    scene.cycles.glossy_bounces = min(8, BOUNCES)
    scene.cycles.transmission_bounces = BOUNCES
    scene.cycles.volume_bounces = 2
    scene.cycles.volume_step_rate = 0.65
    scene.cycles.sample_clamp_indirect = 12.0
    scene.cycles.blur_glossy = 1.0
    scene.cycles.transparent_max_bounces = 8

    scene.render.resolution_x = W
    scene.render.resolution_y = H
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.color_mode = "RGBA"
    scene.render.image_settings.color_depth = "8"
    scene.view_settings.view_transform = "Standard"
    scene.view_settings.look = "None"

    # Camera matching StuCanvas: eye=(0,0,3), target=(0,0,0), up=(0,1,0), fov=45deg
    cam_data = bpy.data.cameras.new("Cam")
    cam_data.lens_unit = "FOV"
    cam_data.angle = math.radians(45.0)
    cam_data.clip_start = 0.01
    cam_data.clip_end = 1000.0
    cam_obj = bpy.data.objects.new("Cam", cam_data)
    scene.collection.objects.link(cam_obj)
    cam_obj.location = (0.0, 0.0, 3.0)
    direction = Vector((0.0, 0.0, 0.0)) - Vector((0.0, 0.0, 3.0))
    cam_obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
    scene.camera = cam_obj
    return scene


def build_mesh_obj(name, mdata):
    mesh = bpy.data.meshes.new(name)
    pos = mdata["positions"]
    idx = mdata["indices"]
    uvs = mdata["uvs"]
    verts = [(pos[i], pos[i + 1], pos[i + 2]) for i in range(0, len(pos), 3)]
    faces = [(idx[i], idx[i + 1], idx[i + 2]) for i in range(0, len(idx), 3)]
    mesh.from_pydata(verts, [], faces)
    mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
    if uvs:
        uv_layer = mesh.uv_layers.new(name="UVMap")
        for poly in mesh.polygons:
            for li in poly.loop_indices:
                vi = mesh.loops[li].vertex_index
                uv_layer.data[li].uv = (uvs[vi * 2], uvs[vi * 2 + 1])
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    mod = obj.modifiers.new(name="CreaseSplit", type="EDGE_SPLIT")
    mod.split_angle = math.radians(60.0)
    mod.use_edge_angle = True
    return obj


def load_textures():
    imgs = {}
    for tid_str, td in data["textures"].items():
        w, h = td["width"], td["height"]
        rgba = np.array(td["rgba"], dtype=np.float32).reshape((h, w, 4)) / 255.0
        img = bpy.data.images.new(f"tex_{tid_str}", width=w, height=h, alpha=True)
        img.colorspace_settings.name = td.get("colorSpace", "Non-Color")
        img.pixels.foreach_set(rgba.ravel())
        img.pack()
        imgs[int(tid_str)] = img
    return imgs


def find_socket(sockets, name, prefer_type=None):
    if prefer_type:
        for s in sockets:
            if (s.name == name or s.identifier == name) and s.type == prefer_type:
                return s
    for s in sockets:
        if s.name == name or s.identifier == name:
            return s
    # Handle numbered duplicate sockets like Value1/Value2, Vector1/Vector2, Boolean1/Boolean2
    import re
    m = re.match(r"^(.*?)\s*([123])$", name)
    if m:
        base, idx_str = m.group(1), int(m.group(2)) - 1
        matches = [s for s in sockets if s.name.lower() == base.lower()]
        if 0 <= idx_str < len(matches):
            return matches[idx_str]
    lname = name.lower().replace("_", " ")
    for s in sockets:
        if s.name.lower() == lname or s.identifier.lower() == lname:
            return s
    return None


def set_node_input(node, node_type, socket_name, val_obj, images):
    t = val_obj["type"]
    v = val_obj["v"]

    # Special property mappings in Blender Python API
    if node_type == "image_texture" and socket_name == "Interpolation":
        node.interpolation = v.capitalize() if v.lower() in ("closest", "cubic", "smart", "linear") else "Linear"
        return
    if node_type == "gradient_texture" and socket_name == "gradient_type":
        node.gradient_type = v.upper()
        return
    if node_type == "magic_texture" and socket_name == "Depth":
        node.turbulence_depth = int(v)
        return
    if node_type == "tangent" and socket_name in ("Axis", "Direction Type"):
        setattr(node, "axis" if socket_name == "Axis" else "direction_type", v.upper())
        return
    if node_type in ("glass_bsdf", "refraction_bsdf") and socket_name == "Distribution":
        node.distribution = v.upper()
        return
    if node_type in ("rgb_curves", "vector_curves") and socket_name == "Fac":
        socket_name = "Factor"
    if node_type == "math" and socket_name == "Type":
        node.operation = v.upper()
        return
    if node_type == "boolean_math" and socket_name == "Type":
        node.operation = v.upper()
        return
    if node_type == "integer_math" and socket_name == "Type":
        node.operation = v.upper()
        return
    if node_type == "vector_math" and socket_name == "Type":
        node.operation = v.upper()
        return
    if node_type == "vector_rotate" and socket_name == "Type":
        node.rotation_type = v.upper()
        return
    if node_type == "vector_transform" and socket_name in ("Type", "Convert From", "Convert To"):
        if socket_name == "Type":
            node.vector_type = v.upper()
        elif socket_name == "Convert From":
            node.convert_from = v.upper()
        elif socket_name == "Convert To":
            node.convert_to = v.upper()
        return
    if node_type == "mix_color" and socket_name == "Type":
        node.blend_type = v.upper()
        return
    if node_type == "combine_color" and socket_name == "Type":
        node.mode = v.upper()
        return
    if node_type == "normal_map" and socket_name == "Space":
        node.space = v.upper()
        return
    if node_type == "attribute" and socket_name == "Attribute":
        node.attribute_name = v
        return
    if node_type == "aov_output" and socket_name == "AOV Name":
        node.aov_name = v
        return
    if node_type == "sky_texture":
        if socket_name in ("Type", "sky_type"):
            node.sky_type = v.upper()
            return
        if socket_name == "Sun Elevation":
            node.sun_elevation = float(v)
            return
        if socket_name == "Sun Rotation":
            node.sun_rotation = float(v)
            return
    if node_type == "normal" and socket_name == "direction":
        node.outputs["Normal"].default_value = tuple(v)
        return
    if node_type == "value" and socket_name == "Value":
        node.outputs[0].default_value = float(v)
        return
    if node_type == "color" and socket_name == "Value":
        node.outputs[0].default_value = (v[0], v[1], v[2], 1.0)
        return
    if node_type == "rgb_ramp" and socket_name == "Ramp":
        cr = node.color_ramp
        while len(cr.elements) > 2:
            cr.elements.remove(cr.elements[-1])
        n = len(v)
        for i, c in enumerate(v):
            pos = i / max(1, n - 1)
            if i < len(cr.elements):
                el = cr.elements[i]
                el.position = pos
            else:
                el = cr.elements.new(pos)
            el.color = (c[0], c[1], c[2], 1.0)
        return
    if node_type == "rgb_ramp" and socket_name == "Ramp Alpha":
        cr = node.color_ramp
        for i, a in enumerate(v):
            if i < len(cr.elements):
                c = cr.elements[i].color
                cr.elements[i].color = (c[0], c[1], c[2], float(a))
        return
    if node_type in ("float_curve", "rgb_curves", "vector_curves") and socket_name in ("Curve", "Curves"):
        mapping = node.mapping
        mapping.use_clip = False
        # Cycles receives a uniform linear sample table; Blender needs matching straight segments.
        channels = [v] if node_type == "float_curve" else zip(*v)
        for curve, samples in zip(mapping.curves, channels):
            samples = list(samples)
            curve.points[0].location = (0.0, samples[0])
            curve.points[-1].location = (1.0, samples[-1])
            for i, value in enumerate(samples[1:-1], 1):
                curve.points.new(i / (len(samples) - 1), value)
            for point in curve.points:
                point.handle_type = "VECTOR"
        mapping.update()
        return

    # Typed socket disambiguation for ShaderNodeMix / ShaderNodeMapRange
    prefer_type = None
    if node_type in ("mix_color", "mix_float", "mix_vector", "mix_vector_non_uniform"):
        want = "RGBA" if node_type == "mix_color" else ("VALUE" if node_type == "mix_float" else "VECTOR")
        if socket_name in ("A", "B"):
            prefer_type = want
        elif socket_name == "Factor":
            prefer_type = "VECTOR" if node_type == "mix_vector_non_uniform" else "VALUE"
    elif node_type == "vector_map_range":
        mapping = {
            "From_Min_FLOAT3": "From Min",
            "From_Max_FLOAT3": "From Max",
            "To_Min_FLOAT3": "To Min",
            "To_Max_FLOAT3": "To Max",
        }
        socket_name = mapping.get(socket_name, socket_name)
        if socket_name in ("Vector", "From Min", "From Max", "To Min", "To Max"):
            prefer_type = "VECTOR"
        # Set directly on matching vector socket index if multiple exist
        sock = find_socket(node.inputs, socket_name, "VECTOR")
        if sock is not None and t == "float3":
            sock.default_value = (v[0], v[1], v[2])
            return

    sock = find_socket(node.inputs, socket_name, prefer_type)
    if sock is None:
        return
    if t in ("float", "int"):
        if sock.type == "INT":
            sock.default_value = int(v)
        elif sock.type == "BOOLEAN":
            sock.default_value = bool(v)
        elif sock.type == "RGBA":
            sock.default_value = (float(v), float(v), float(v), 1.0)
        else:
            sock.default_value = float(v)
    elif t == "bool":
        sock.default_value = bool(v)
    elif t == "float3":
        if sock.type == "RGBA":
            sock.default_value = (v[0], v[1], v[2], 1.0)
        else:
            sock.default_value = (v[0], v[1], v[2])
    elif t == "float4":
        sock.default_value = tuple(v)


def build_blender_graph(tree, gdata, is_world, images, scene_time=0.0):
    tree.nodes.clear()
    out_node = tree.nodes.new("ShaderNodeOutputWorld" if is_world else "ShaderNodeOutputMaterial")
    node_map = {0: out_node}
    type_map = {0: "output"}

    for nd in gdata["nodes"]:
        nid = nd["id"]
        ntype = nd["type"]
        type_map[nid] = ntype
        if ntype == "get_vector_component":
            # In Blender, use SeparateXYZ
            bn = tree.nodes.new("ShaderNodeSeparateXYZ")
            node_map[nid] = bn
            continue
        if ntype == "scene_time" and not hasattr(bpy.types, "ShaderNodeSceneTime"):
            # This fixture only consumes Seconds. A scalar at the fixture time is the reference.
            bn = tree.nodes.new("ShaderNodeValue")
            bn.outputs[0].default_value = scene_time
            node_map[nid] = bn
            continue
        if ntype == "set_normal" and not hasattr(bpy.types, "ShaderNodeSetNormal"):
            # The fixture feeds one constant direction directly to its only BSDF's Normal.
            bn = tree.nodes.new("ShaderNodeCombineXYZ")
            direction = next(inp["value"]["v"] for inp in nd["inputs"] if inp["socket"] == "Direction")
            for axis, value in zip("XYZ", direction):
                bn.inputs[axis].default_value = value
            node_map[nid] = bn
            continue
        bl_id = CYCLES_TO_BLENDER.get(ntype)
        if not bl_id:
            raise RuntimeError(f"Unmapped Cycles node type: {ntype}")
        bn = tree.nodes.new(bl_id)
        if ntype == "mix_color":
            bn.data_type = "RGBA"
        elif ntype == "mix_float":
            bn.data_type = "FLOAT"
        elif ntype == "mix_vector":
            bn.data_type = "VECTOR"
            bn.factor_mode = "UNIFORM"
        elif ntype == "mix_vector_non_uniform":
            bn.data_type = "VECTOR"
            bn.factor_mode = "NON_UNIFORM"
        elif ntype == "vector_map_range":
            bn.data_type = "FLOAT_VECTOR"
        if nd["textureId"] != 0 and nd["textureId"] in images:
            bn.image = images[nd["textureId"]]
        for inp in nd["inputs"]:
            set_node_input(bn, ntype, inp["socket"], inp["value"], images)
        node_map[nid] = bn

    for lk in gdata["links"]:
        fn = node_map[lk["fromNode"]]
        tn = node_map[lk["toNode"]]
        ftype = type_map[lk["fromNode"]]
        ttype = type_map[lk["toNode"]]
        out_name = lk["output"]
        in_name = lk["input"]

        if ftype == "get_vector_component" and out_name == "Value":
            idx = 0
            for nd in gdata["nodes"]:
                if nd["id"] == lk["fromNode"]:
                    for inp in nd["inputs"]:
                        if inp["socket"] == "Index":
                            idx = int(inp["value"]["v"])
            out_name = ["X", "Y", "Z"][min(max(idx, 0), 2)]

        if ftype == "scene_time" and fn.bl_idname == "ShaderNodeValue":
            if out_name != "Seconds":
                raise RuntimeError("The equivalent scene time reference only supports Seconds")
            out_name = "Value"
        if ftype == "set_normal" and fn.bl_idname == "ShaderNodeCombineXYZ":
            if out_name != "Normal" or in_name != "Normal" or ttype != "diffuse_bsdf":
                raise RuntimeError("The equivalent normal reference only supports the single Diffuse BSDF fixture")
            out_name = "Vector"

        # Output socket aliases
        if ftype == "mix" and out_name == "Color":
            out_name = "Color"
        elif ftype in ("mix_color", "mix_float", "mix_vector", "mix_vector_non_uniform") and out_name == "Result":
            # ShaderNodeMix has multiple Result sockets; pick matching type
            want = "RGBA" if ftype == "mix_color" else ("VALUE" if ftype == "mix_float" else "VECTOR")
            fout = next((s for s in fn.outputs if s.name == "Result" and s.type == want), fn.outputs[0])
            fin = find_socket(tn.inputs, in_name)
            if fin is not None:
                tree.links.new(fout, fin)
            continue
        elif ftype == "vector_map_range" and out_name == "Vector":
            fout = next((s for s in fn.outputs if s.type == "VECTOR" and s.enabled), fn.outputs[1])
            fin = find_socket(tn.inputs, in_name)
            if fin is not None:
                tree.links.new(fout, fin)
            continue
        elif ftype in ("add_closure", "mix_closure") and out_name == "Closure":
            out_name = "Shader"
        elif ftype == "boolean_math" and out_name == "Boolean":
            fout = fn.outputs[0]
            fin = find_socket(tn.inputs, in_name)
            if fin is not None:
                tree.links.new(fout, fin)
            continue

        if ttype in ("mix_color", "mix_float", "mix_vector", "mix_vector_non_uniform"):
            want = "RGBA" if ttype == "mix_color" else ("VALUE" if ttype == "mix_float" else "VECTOR")
            if in_name in ("A", "B"):
                fin = next((s for s in tn.inputs if s.name == in_name and s.type == want), None)
            elif in_name == "Factor":
                f_want = "VECTOR" if ttype == "mix_vector_non_uniform" else "VALUE"
                fin = next((s for s in tn.inputs if s.name == "Factor" and s.type == f_want), None)
            else:
                fin = find_socket(tn.inputs, in_name)
        elif ttype == "vector_map_range":
            fin = find_socket(tn.inputs, in_name, "VECTOR" if in_name == "Vector" else None)
        elif ttype == "add_closure" and in_name in ("Closure1", "Closure2"):
            fin = tn.inputs[0 if in_name == "Closure1" else 1]
        elif ttype == "mix_closure" and in_name in ("Closure1", "Closure2"):
            fin = tn.inputs[1 if in_name == "Closure1" else 2]
        else:
            fin = find_socket(tn.inputs, in_name)

        fout = find_socket(fn.outputs, out_name)
        if fout is not None and fin is not None:
            tree.links.new(fout, fin)
        else:
            raise RuntimeError(f"Missing link socket: {ftype}.{out_name} -> {ttype}.{in_name}")


def load_png_rgba(path):
    img = bpy.data.images.load(path, check_existing=False)
    arr = np.array(img.pixels[:], dtype=np.float32).reshape((img.size[1], img.size[0], 4))
    bpy.data.images.remove(img)
    return arr * 255.0


def main():
    scene = setup_scene()
    objs = {
        "cube": build_mesh_obj("cube", data["meshes"]["cube"]),
        "sphere": build_mesh_obj("sphere", data["meshes"]["sphere"]),
        "light_panel": build_mesh_obj("light_panel", data["meshes"]["light_panel"]),
        "backdrop": build_mesh_obj("backdrop", data["meshes"]["backdrop"]),
    }
    images = load_textures()

    # Light panel material
    light_mat = bpy.data.materials.new("light_mat")
    light_mat.use_nodes = True
    light_mat.node_tree.nodes.clear()
    l_out = light_mat.node_tree.nodes.new("ShaderNodeOutputMaterial")
    l_em = light_mat.node_tree.nodes.new("ShaderNodeEmission")
    l_em.inputs["Color"].default_value = (1.0, 1.0, 1.0, 1.0)
    l_em.inputs["Strength"].default_value = 30.0
    light_mat.node_tree.links.new(l_em.outputs["Emission"], l_out.inputs["Surface"])
    objs["light_panel"].data.materials.append(light_mat)

    # Backdrop material
    back_mat = bpy.data.materials.new("back_mat")
    back_mat.use_nodes = True
    back_mat.node_tree.nodes.clear()
    b_out = back_mat.node_tree.nodes.new("ShaderNodeOutputMaterial")
    b_em = back_mat.node_tree.nodes.new("ShaderNodeEmission")
    b_chk = back_mat.node_tree.nodes.new("ShaderNodeTexChecker")
    b_chk.inputs["Color1"].default_value = (0.85, 0.25, 0.15, 1.0)
    b_chk.inputs["Color2"].default_value = (0.15, 0.35, 0.85, 1.0)
    b_chk.inputs["Scale"].default_value = 6.0
    back_mat.node_tree.links.new(b_chk.outputs["Color"], b_em.inputs["Color"])
    back_mat.node_tree.links.new(b_em.outputs["Emission"], b_out.inputs["Surface"])
    objs["backdrop"].data.materials.append(back_mat)

    world = bpy.data.worlds.new("World")
    scene.world = world
    world.use_nodes = True

    mat = bpy.data.materials.new("TestMat")
    mat.use_nodes = True

    report_lines = [
        f"# StuCanvas vs Blender {bpy.app.version_string} Cycles Parity Report",
        "",
        "| # | Node Type | Status | RGB MAE (0–255) | Max RGB Diff | Alpha MAE | Note |",
        "|---:|---|---|---:|---:|---:|---|",
    ]
    matched = 0
    warned = 0
    errors = 0
    defaults = 0

    for c in data["cases"]:
        stem = c["stem"]
        ntype = c["nodeType"]
        mname = c["mesh"]
        print(f"Blender rendering {stem}...", flush=True)

        for k, o in objs.items():
            o.hide_render = True
        if mname in objs:
            o = objs[mname]
            o.hide_render = False
            o.color = tuple(c["objectColor"])
            o.pass_index = int(c["objectPassId"])
            o.data.materials.clear()
            o.data.materials.append(mat)
        if c["withBackdrop"]:
            objs["backdrop"].hide_render = False
        if c["withLight"]:
            objs["light_panel"].hide_render = False

        scene.render.film_transparent = bool(c["transparentFilm"])
        scene.frame_set(int(c["sceneFrame"]))

        # AOV / Pass setup
        vl = scene.view_layers[0]
        while len(vl.aovs) > 0:
            vl.aovs.remove(vl.aovs[0])
        scene.compositing_node_group = None
        pass_kind = c.get("passName", {5: "aov_color", 6: "aov_value"}.get(c["passKind"], "combined"))
        if pass_kind in ("aov_color", "aov_value") and c["aovName"]:
            aov = vl.aovs.add()
            aov.name = c["aovName"]
            aov.type = "COLOR" if pass_kind == "aov_color" else "VALUE"
            nt = bpy.data.node_groups.new("Parity AOV", "CompositorNodeTree")
            scene.compositing_node_group = nt
            nt.interface.new_socket(name="Image", in_out="OUTPUT", socket_type="NodeSocketColor")
            rl = nt.nodes.new("CompositorNodeRLayers")
            comp = nt.nodes.new("NodeGroupOutput")
            nt.links.new(rl.outputs[c["aovName"]], comp.inputs["Image"])

        mat.pass_index = int(c["materialPassId"])
        err_note = ""
        equivalence = ""
        if ntype == "scene_time" and not hasattr(bpy.types, "ShaderNodeSceneTime"):
            equivalence = "Equivalent reference: scalar Seconds at the fixture time"
        if ntype == "set_normal" and not hasattr(bpy.types, "ShaderNodeSetNormal"):
            equivalence = "Equivalent reference: direct Diffuse BSDF normal input"
        try:
            build_blender_graph(world.node_tree, c["worldGraph"], True, images)
            if mname != "none":
                build_blender_graph(mat.node_tree, c["matGraph"], False, images, c["sceneTime"])
        except Exception as e:
            err_note = f"Graph error: {e}"

        bl_path = os.path.join(out_dir, f"{stem}_blender.png")
        sc_path = os.path.join(out_dir, f"{stem}_stucanvas.png")
        if not err_note:
            scene.render.filepath = bl_path
            bpy.ops.render.render(write_still=True)

            sc_rgba = load_png_rgba(sc_path)
            bl_rgba = load_png_rgba(bl_path)
            diff = np.abs(sc_rgba[:, :, :3] - bl_rgba[:, :, :3])
            alpha_mae = float(np.abs(sc_rgba[:, :, 3] - bl_rgba[:, :, 3]).mean())
            mae = float(np.mean(diff))
            max_d = float(np.max(diff))
            status = "PASS" if mae < 8.0 else ("CLOSE" if mae < 20.0 else "DIFF")
            default_reason = c.get("defaultOnlyReason", "")
            if status == "PASS" and default_reason:
                status = "DEFAULT ONLY"
                equivalence = default_reason
                defaults += 1
            elif status == "PASS":
                matched += 1
            else:
                warned += 1
            report_lines.append(
                f"| {c['index']} | `{ntype}` | {status} | {mae:.2f} | {max_d:.1f} | {alpha_mae:.2f} | {equivalence} |"
            )
        else:
            errors += 1
            report_lines.append(
                f"| {c['index']} | `{ntype}` | ERROR | - | - | - | {err_note.strip()} |"
            )

    report_lines.append("")
    report_lines.append(f"Summary: **{matched}** PASS (MAE < 8), **{warned}** CLOSE/DIFF, **{defaults}** DEFAULT ONLY, **{errors}** ERROR out of **{len(data['cases'])}** nodes.")
    with open(os.path.join(out_dir, "PARITY_REPORT.md"), "w") as rf:
        rf.write("\n".join(report_lines) + "\n")
    print(f"Done! PASS={matched}, CLOSE/DIFF={warned}, DEFAULT ONLY={defaults}, ERROR={errors}")


if __name__ == "__main__":
    main()
