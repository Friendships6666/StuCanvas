#!/usr/bin/env python3
"""Unified Blender/Cycles reference for the Vortex earth scene (tests/vortex_earth_xian_la_video.cpp).

Builds the EXACT same scene as the Vortex earth video frame (geometry, UV mapping, textures,
surface/cloud/volume materials, sun, environment, camera, sampling/bounces), renders in Cycles
to a linear EXR, so the two renderers can be compared under matched conditions.

Run:
  blender -b --python scripts/earth_unified_blender.py -- \
      --frame mid --spp 16 --denoise none --out exports/earth_unified/mid/cycles_s16_raw.exr
"""
import argparse
import json
import math
import os
import sys
import time

import bpy
import numpy as np
from mathutils import Matrix, Vector

ROOT = "/home/friendships666/StuCanvas-Reborn"


def parse_args():
    argv = sys.argv
    argv = argv[argv.index("--") + 1:] if "--" in argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--frame", choices=["start", "mid", "end"], default="mid")
    ap.add_argument("--spp", type=int, default=16)
    ap.add_argument("--denoise", choices=["none", "oidn", "optix", "optix_nog"], default="none")
    ap.add_argument("--denoise-passes", default="RGB_ALBEDO_NORMAL")
    ap.add_argument("--res", type=int, nargs=2, default=[2560, 1440])
    ap.add_argument("--out", default="")
    ap.add_argument("--multi", action="store_true", help="also save multilayer EXR with denoising passes")
    ap.add_argument("--dump-guides", default="", help="write Denoising Albedo/Normal passes via compositor to this path prefix")
    ap.add_argument("--variant", choices=["fixed", "legacy"], default="fixed")
    ap.add_argument("--texdir", default="")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max-bounces", type=int, default=8)
    ap.add_argument("--volume-bounces", type=int, default=2)
    ap.add_argument("--atmo-density-mult", type=float, default=2.0)
    ap.add_argument("--no-atmo", action="store_true")
    ap.add_argument("--no-vol-shader-nodes-test", action="store_true")
    return ap.parse_args(argv)


def make_uv_sphere(name, radius, lon_segs, lat_segs):
    """Exact port of makeUvSphere() from tests/vortex_earth_xian_la_video.cpp.

    Vertex (ix,iy): u=ix/lon, v=iy/lat, lat=v*pi, lon=(u-0.5)*2*pi,
    n=(sin(lat)sin(lon), cos(lat), sin(lat)cos(lon)).
    UV stored with flipped V (Blender v=0 is bottom of image, CUDA v=0 is top row).
    """
    ix = np.arange(lon_segs + 1, dtype=np.float64)
    iy = np.arange(lat_segs + 1, dtype=np.float64)
    u = ix / lon_segs
    v = iy / lat_segs
    lon = (u - 0.5) * 2.0 * math.pi
    lat = v * math.pi
    sin_lat = np.sin(lat)[:, None]
    cos_lat = np.cos(lat)[:, None]
    nx = sin_lat * np.sin(lon)[None, :]
    ny = cos_lat * np.ones((1, lon_segs + 1))
    nz = sin_lat * np.cos(lon)[None, :]
    pos = np.stack([nx, ny, nz], axis=-1) * radius
    verts = pos.reshape(-1, 3).astype(np.float32)

    stride = lon_segs + 1
    gy, gx = np.meshgrid(np.arange(lat_segs), np.arange(lon_segs), indexing="ij")
    gy = gy.ravel()
    gx = gx.ravel()
    i00 = gy * stride + gx
    i10 = (gy + 1) * stride + gx
    i11 = (gy + 1) * stride + gx + 1
    i01 = gy * stride + gx + 1

    m1 = gy > 0
    tris1 = np.stack([i00[m1], i10[m1], i11[m1]], axis=-1)
    m2 = (gy + 1) < lat_segs
    tris2 = np.stack([i00[m2], i11[m2], i01[m2]], axis=-1)
    tris = np.concatenate([tris1, tris2], axis=0).astype(np.int32) if len(tris1) or len(tris2) else np.zeros((0, 3), np.int32)
    # interleave order like C++ (t1,t2 per cell) does not matter for geometry
    return verts, tris


def create_mesh_object(name, verts, tris, material=None):
    mesh = bpy.data.meshes.new(name)
    nv = len(verts)
    nt = len(tris)
    mesh.vertices.add(nv)
    mesh.vertices.foreach_set("co", verts.ravel())
    mesh.loops.add(nt * 3)
    mesh.loops.foreach_set("vertex_index", tris.ravel().astype(np.int32))
    mesh.polygons.add(nt)
    mesh.polygons.foreach_set("loop_start", np.arange(0, nt * 3, 3, dtype=np.int32))
    mesh.polygons.foreach_set("loop_total", np.full(nt, 3, dtype=np.int32))
    mesh.update(calc_edges=True)
    mesh.polygons.foreach_set("use_smooth", np.ones(nt, dtype=bool))
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    if material is not None:
        mesh.materials.append(material)
    return obj


def set_uvs(obj, radius, lon_segs, lat_segs):
    """UV = (u, 1 - v) with vortex uv (u,v) computed from local sphere coordinates."""
    mesh = obj.data
    ix = np.arange(lon_segs + 1, dtype=np.float64)
    iy = np.arange(lat_segs + 1, dtype=np.float64)
    u_grid = ix / lon_segs
    v_grid = 1.0 - iy / lat_segs
    uu, vv = np.meshgrid(u_grid, v_grid, indexing="xy")
    vuv = np.stack([uu, vv], axis=-1).reshape(-1, 2).astype(np.float32)
    loops = np.empty(len(mesh.loops), dtype=np.int32)
    mesh.loops.foreach_get("vertex_index", loops)
    loop_uv = vuv[loops]
    layer = mesh.uv_layers.new(name="UVMap")
    layer.data.foreach_set("uv", loop_uv.ravel())
    mesh.update()


def rot_y_then_z(yaw_deg, tilt_deg):
    cy, sy = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    cz, sz = math.cos(math.radians(tilt_deg)), math.sin(math.radians(tilt_deg))
    # Rz(tilt) * Ry(yaw), column-major layout per vortex makeRotationYThenZColMajor
    m = Matrix(((cz * cy, -sz, cz * sy, 0.0),
                (sz * cy, cz, sz * sy, 0.0),
                (-sy, 0.0, cy, 0.0),
                (0.0, 0.0, 0.0, 1.0)))
    return m


def load_image(path, colorspace):
    img = bpy.data.images.load(path, check_existing=False)
    img.colorspace_settings.name = colorspace
    return img


def make_math(nt, op, v0=None, v1=None, clamp=False):
    n = nt.nodes.new("ShaderNodeMath")
    n.operation = op
    n.use_clamp = clamp
    if v0 is not None:
        if hasattr(v0, "is_output") or hasattr(v0, "node"):
            nt.links.new(v0, n.inputs[0])
        else:
            n.inputs[0].default_value = v0
    if v1 is not None:
        if hasattr(v1, "is_output") or hasattr(v1, "node"):
            nt.links.new(v1, n.inputs[1])
        else:
            n.inputs[1].default_value = v1
    return n


def make_map_range(nt, value_link, fmin, fmax, tmin, tmax, interp="LINEAR"):
    n = nt.nodes.new("ShaderNodeMapRange")
    n.clamp = True
    n.interpolation_type = interp
    nt.links.new(value_link, n.inputs["Value"])
    n.inputs["From Min"].default_value = fmin
    n.inputs["From Max"].default_value = fmax
    n.inputs["To Min"].default_value = tmin
    n.inputs["To Max"].default_value = tmax
    return n


def make_earth_material(texdir, params, variant):
    mat = bpy.data.materials.new("EarthUnified")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

    if variant == "fixed":
        # Fixed scene (matches tests/vortex_earth_xian_la_video.cpp):
        # base color = 4K ocean-masked albedo texture, roughness = remapped mask,
        # emission = Blackbody(3500K) * raw nightlights texture.
        tex_c = nt.nodes.new("ShaderNodeTexImage")
        tex_c.image = load_image(os.path.join(texdir, "earth_color_albedo_4k.png"), "sRGB")
        tex_c.interpolation = "Linear"
        tex_c.extension = "REPEAT"
        nt.links.new(tex_c.outputs["Color"], bsdf.inputs["Base Color"])

        tex_r = nt.nodes.new("ShaderNodeTexImage")
        tex_r.image = load_image(os.path.join(texdir, "earth_roughness_fixed_4k.png"), "Non-Color")
        tex_r.interpolation = "Linear"
        tex_r.extension = "REPEAT"
        sep_r = nt.nodes.new("ShaderNodeSeparateColor")
        nt.links.new(tex_r.outputs["Color"], sep_r.inputs["Color"])
        nt.links.new(sep_r.outputs["Red"], bsdf.inputs["Roughness"])

        tex_n = nt.nodes.new("ShaderNodeTexImage")
        tex_n.image = load_image(os.path.join(texdir, "earth_nightlights_4k.png"), "Non-Color")
        tex_n.interpolation = "Linear"
        tex_n.extension = "REPEAT"
        sep_n = nt.nodes.new("ShaderNodeSeparateColor")
        nt.links.new(tex_n.outputs["Color"], sep_n.inputs["Color"])
        nt.links.new(sep_n.outputs["Red"], bsdf.inputs["Emission Strength"])
        bb = nt.nodes.new("ShaderNodeBlackbody")
        bb.inputs["Temperature"].default_value = 3500.0
        nt.links.new(bb.outputs["Color"], bsdf.inputs["Emission Color"])
        bsdf.inputs["IOR"].default_value = params["earthIor"]
    else:
        # Legacy unified baseline (2K textures, roughness map used directly).
        tex_c = nt.nodes.new("ShaderNodeTexImage")
        tex_c.image = load_image(os.path.join(texdir, "earth_color_2k.png"), "sRGB")
        tex_c.interpolation = "Linear"
        tex_c.extension = "REPEAT"
        mul = nt.nodes.new("ShaderNodeMixRGB")
        mul.blend_type = "MULTIPLY"
        mul.inputs["Fac"].default_value = 1.0
        nt.links.new(tex_c.outputs["Color"], mul.inputs["Color1"])
        mul.inputs["Color2"].default_value = (*params["earthBaseColorTint"], 1.0)
        mul.use_clamp = True
        nt.links.new(mul.outputs["Color"], bsdf.inputs["Base Color"])

        tex_r = nt.nodes.new("ShaderNodeTexImage")
        tex_r.image = load_image(os.path.join(texdir, "earth_roughness_2k.png"), "Non-Color")
        tex_r.interpolation = "Linear"
        tex_r.extension = "REPEAT"
        sep_r = nt.nodes.new("ShaderNodeSeparateColor")
        nt.links.new(tex_r.outputs["Color"], sep_r.inputs["Color"])
        nt.links.new(sep_r.outputs["Red"], bsdf.inputs["Roughness"])

        tex_n = nt.nodes.new("ShaderNodeTexImage")
        tex_n.image = load_image(os.path.join(texdir, "earth_nightlights_masked_2k.png"), "sRGB")
        tex_n.interpolation = "Linear"
        tex_n.extension = "REPEAT"
        mul_e = nt.nodes.new("ShaderNodeMixRGB")
        mul_e.blend_type = "MULTIPLY"
        mul_e.inputs["Fac"].default_value = 1.0
        nt.links.new(tex_n.outputs["Color"], mul_e.inputs["Color1"])
        mul_e.inputs["Color2"].default_value = (*params["emissiveColor"], 1.0)
        nt.links.new(mul_e.outputs["Color"], bsdf.inputs["Emission Color"])
        bsdf.inputs["Emission Strength"].default_value = params["emissiveIntensity"]
        bsdf.inputs["IOR"].default_value = params["earthIor"]

    bsdf.inputs["Metallic"].default_value = 0.0
    bsdf.inputs["Alpha"].default_value = 1.0
    return mat


def make_cloud_material(texdir, params, variant):
    mat = bpy.data.materials.new("CloudUnified")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    bsdf = nt.nodes.new("ShaderNodeBsdfPrincipled")
    nt.links.new(bsdf.outputs["BSDF"], out.inputs["Surface"])

    if variant == "fixed":
        tex_a = nt.nodes.new("ShaderNodeTexImage")
        tex_a.image = load_image(os.path.join(texdir, "earth_clouds_alpha_4k.png"), "Non-Color")
        tex_a.interpolation = "Linear"
        tex_a.extension = "REPEAT"
        nt.links.new(tex_a.outputs["Alpha"], bsdf.inputs["Alpha"])
        bsdf.inputs["Base Color"].default_value = (0.8, 0.8, 0.8, 1.0)
        bsdf.inputs["Roughness"].default_value = 1.0
    else:
        tex_a = nt.nodes.new("ShaderNodeTexImage")
        tex_a.image = load_image(os.path.join(texdir, "earth_clouds_2k.png"), "Non-Color")
        tex_a.interpolation = "Linear"
        tex_a.extension = "REPEAT"
        sep = nt.nodes.new("ShaderNodeSeparateColor")
        nt.links.new(tex_a.outputs["Color"], sep.inputs["Color"])
        nt.links.new(sep.outputs["Red"], bsdf.inputs["Alpha"])
        bsdf.inputs["Base Color"].default_value = (1.0, 1.0, 1.0, 1.0)
        bsdf.inputs["Roughness"].default_value = params["cloudRoughness"]

    bsdf.inputs["Metallic"].default_value = 0.0
    mat.surface_render_method = "DITHERED"
    return mat


def make_atmosphere_material(params):
    """Volume Scatter (phase=Rayleigh), density = smoothstep(0.98,1.025,r)*exp(-3.5h)*(1-h)*2.0
    with h=clamp((r-1)/0.055,0,1), r=|world position|."""
    mat = bpy.data.materials.new("AtmoUnified")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new("ShaderNodeOutputMaterial")
    vol = nt.nodes.new("ShaderNodeVolumeScatter")
    vol.phase = "RAYLEIGH"
    vol.inputs["Color"].default_value = (*params["atmoScatterColor"], 1.0)
    nt.links.new(vol.outputs["Volume"], out.inputs["Volume"])

    geo = nt.nodes.new("ShaderNodeNewGeometry")
    vlen = nt.nodes.new("ShaderNodeVectorMath")
    vlen.operation = "LENGTH"
    nt.links.new(geo.outputs["Position"], vlen.inputs[0])
    r = vlen.outputs["Value"]

    inner_r = params["atmoInnerR"] - 0.02  # 0.98
    fade_hi = params["atmoInnerR"] + 0.025  # 1.025
    outer = params["atmoOuterR"]  # 1.055
    thick = outer - params["atmoInnerR"]  # 0.055

    inner = make_map_range(nt, r, inner_r, fade_hi, 0.0, 1.0, "SMOOTHSTEP")
    h = make_map_range(nt, r, params["atmoInnerR"], outer, 0.0, 1.0, "LINEAR")
    neg35h = make_math(nt, "MULTIPLY", h.outputs["Result"], -3.5)
    expo = make_math(nt, "EXPONENT", neg35h.outputs["Value"])
    one_minus_h = make_math(nt, "SUBTRACT", 1.0, h.outputs["Result"])
    d1 = make_math(nt, "MULTIPLY", inner.outputs["Result"], expo.outputs["Value"])
    d2 = make_math(nt, "MULTIPLY", d1.outputs["Value"], one_minus_h.outputs["Value"])
    d3 = make_math(nt, "MULTIPLY", d2.outputs["Value"], params["atmoDensityScale"])
    nt.links.new(d3.outputs["Value"], vol.inputs["Density"])
    return mat


def make_atmosphere_cube(params):
    extent = params["atmoOuterR"] + 0.03
    v = np.array([[-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
                  [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1]], dtype=np.float32) * extent
    tris = np.array([[0, 2, 1], [0, 3, 2], [4, 5, 6], [4, 6, 7],
                     [0, 1, 5], [0, 5, 4], [2, 3, 7], [2, 7, 6],
                     [1, 2, 6], [1, 6, 5], [3, 0, 4], [3, 4, 7]], dtype=np.int32)
    return v, tris


def main():
    args = parse_args()
    texdir = args.texdir or os.path.join(ROOT, "exports/earth_unified", args.frame)
    with open(os.path.join(texdir, "frame_params.json")) as f:
        params = json.load(f)
    out_path = args.out or os.path.join(texdir, f"cycles_s{args.spp}_{args.denoise}.exr")
    os.makedirs(os.path.dirname(out_path), exist_ok=True)

    t0 = time.time()
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene

    # ---- Render settings (matching Vortex earth video) ----
    scene.render.engine = "CYCLES"
    scene.render.resolution_x = args.res[0]
    scene.render.resolution_y = args.res[1]
    scene.render.resolution_percentage = 100
    scene.render.film_transparent = False
    scene.render.image_settings.file_format = "OPEN_EXR"
    scene.render.image_settings.color_mode = "RGB"
    scene.render.image_settings.color_depth = "32"
    scene.render.image_settings.exr_codec = "ZIP"
    scene.render.filepath = out_path

    scene.view_settings.view_transform = "AgX"
    scene.view_settings.look = "None"
    scene.view_settings.exposure = 0.0
    scene.view_settings.gamma = 1.0
    scene.display_settings.display_device = "sRGB"

    cyc = scene.cycles
    cyc.samples = args.spp
    cyc.use_adaptive_sampling = False
    cyc.use_denoising = args.denoise != "none"
    if args.denoise == "oidn":
        cyc.denoiser = "OPENIMAGEDENOISE"
        cyc.denoising_input_passes = args.denoise_passes
        cyc.denoising_prefilter = "ACCURATE"
    elif args.denoise in ("optix", "optix_nog"):
        cyc.denoiser = "OPTIX"
        cyc.denoising_input_passes = "RGB" if args.denoise == "optix_nog" else args.denoise_passes
    cyc.max_bounces = args.max_bounces
    cyc.diffuse_bounces = 4
    cyc.glossy_bounces = 4
    cyc.transmission_bounces = 4
    cyc.volume_bounces = args.volume_bounces
    cyc.transparent_max_bounces = 8
    cyc.volume_step_rate = 1.0
    cyc.volume_max_steps = 1024
    cyc.volume_biased = False
    cyc.sample_clamp_direct = 0.0
    cyc.sample_clamp_indirect = 10.0
    cyc.pixel_filter_type = "BLACKMAN_HARRIS"
    cyc.filter_width = 1.5
    cyc.seed = args.seed
    cyc.use_animated_seed = False
    cyc.use_light_tree = True

    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "OPTIX"
    prefs.refresh_devices()
    for d in prefs.devices:
        d.use = d.type in ("OPTIX", "CUDA")
    cyc.device = "GPU"

    # ---- World (Vortex ConstantColor skyColor * iblIntensity) ----
    world = bpy.data.worlds.new("WorldUnified")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    sky = params["skyColor"]
    ibl = params["iblIntensity"]
    bg.inputs["Color"].default_value = (sky[0] * ibl, sky[1] * ibl, sky[2] * ibl, 1.0)
    bg.inputs["Strength"].default_value = 1.0

    # ---- Camera ----
    cam_data = bpy.data.cameras.new("CameraUnified")
    cam_data.type = "PERSP"
    cam_data.sensor_fit = "VERTICAL"
    cam_data.sensor_height = 24.0
    cam_data.sensor_width = 36.0
    vfov = math.radians(params["fovDeg"])  # vortex fovDegrees is vertical FOV
    cam_data.lens = 12.0 / math.tan(vfov * 0.5)
    cam_data.clip_start = 0.05
    cam_data.clip_end = 1000.0
    cam_obj = bpy.data.objects.new("CameraUnified", cam_data)
    bpy.context.collection.objects.link(cam_obj)
    eye = Vector(params["camEye"])
    target = Vector(params["camTarget"])
    up_h = Vector(params["camUp"])
    fwd = (target - eye).normalized()
    right = fwd.cross(up_h).normalized()
    upc = right.cross(fwd).normalized()
    cam_mat = Matrix(((right.x, upc.x, -fwd.x, eye.x),
                      (right.y, upc.y, -fwd.y, eye.y),
                      (right.z, upc.z, -fwd.z, eye.z),
                      (0.0, 0.0, 0.0, 1.0)))
    cam_obj.matrix_world = cam_mat
    scene.camera = cam_obj

    # ---- Sun (Vortex directional light) ----
    sun_data = bpy.data.lights.new("SunUnified", type="SUN")
    sun_data.energy = params["sunIntensity"]
    sun_data.color = tuple(params["sunColor"])
    sun_data.angle = math.radians(params["sunAngularDiameterDeg"])
    sun_obj = bpy.data.objects.new("SunUnified", sun_data)
    bpy.context.collection.objects.link(sun_obj)
    travel = Vector(params["sunTravelDir"]).normalized()
    quat = (-travel).to_track_quat("Z", "Y")
    sun_obj.rotation_euler = quat.to_euler()

    # ---- Earth ----
    earth_mat = make_earth_material(texdir, params, args.variant)
    verts, tris = make_uv_sphere("earth", params["earthRadius"], 512, 256)
    earth = create_mesh_object("EarthUnified", verts, tris, earth_mat)
    set_uvs(earth, params["earthRadius"], 512, 256)
    earth.matrix_world = rot_y_then_z(params["yawDeg"], params["tiltDeg"])

    # ---- Clouds ----
    cloud_mat = make_cloud_material(texdir, params, args.variant)
    verts_c, tris_c = make_uv_sphere("cloud", params["cloudRadius"], 384, 192)
    cloud = create_mesh_object("CloudUnified", verts_c, tris_c, cloud_mat)
    set_uvs(cloud, params["cloudRadius"], 384, 192)
    cloud.matrix_world = rot_y_then_z(params["cloudYawDeg"], params["tiltDeg"])
    cloud.visible_shadow = (args.variant == "legacy")  # fixed scene: clouds cast shadows like Blender reference

    # ---- Atmosphere volume ----
    if not args.no_atmo:
        params_atmo = dict(params)
        params_atmo["atmoDensityScale"] = args.atmo_density_mult
        atmo_mat = make_atmosphere_material(params_atmo)
        av, at = make_atmosphere_cube(params_atmo)
        atmo = create_mesh_object("AtmoUnified", av, at, atmo_mat)
        atmo.matrix_world = Matrix.Identity(4)

    print(f"[earth_unified_blender] scene built in {time.time()-t0:.2f}s; "
          f"spp={args.spp} denoise={args.denoise} res={args.res} out={out_path}", flush=True)
    if args.dump_guides:
        bpy.context.view_layer.cycles.denoising_store_passes = True
        nt = bpy.data.node_groups.new("EarthComp", "CompositorNodeTree")
        scene.compositing_node_group = nt
        rl = nt.nodes.new("CompositorNodeRLayers")
        fo = nt.nodes.new("CompositorNodeOutputFile")
        fo.base_path = args.dump_guides
        fo.format.file_format = "OPEN_EXR"
        fo.format.color_depth = "32"
        for nm in ["Denoising Albedo", "Denoising Normal", "Noisy Image"]:
            if nm in rl.outputs:
                fo.file_slots.new(nm)
                nt.links.new(rl.outputs[nm], fo.inputs[-1])
                print("[earth_unified_blender] dumping pass:", nm, flush=True)
    t1 = time.time()
    bpy.ops.render.render(write_still=True)
    print(f"[earth_unified_blender] rendered in {time.time()-t1:.2f}s -> {out_path}", flush=True)
    if args.multi:
        # Save a multilayer EXR with the denoising feature passes (albedo/normal).
        bpy.context.view_layer.cycles.denoising_store_passes = True
        scene.render.image_settings.media_type = "MULTI_LAYER_IMAGE"
        scene.render.image_settings.file_format = "OPEN_EXR_MULTILAYER"
        scene.render.image_settings.color_depth = "32"
        scene.render.image_settings.exr_codec = "ZIP"
        scene.render.filepath = os.path.splitext(out_path)[0] + "_multi.exr"
        bpy.ops.render.render(write_still=True)
        print(f"[earth_unified_blender] multilayer EXR -> {scene.render.filepath}", flush=True)


if __name__ == "__main__":
    main()
