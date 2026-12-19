"""Cycles reference scenes for the Vortex volume matrix.

Usage:
  blender -b --factory-startup --python tests/cycles_volume_matrix.py -- \
      <case> <out.png> <vdb_path> [spp] [res_x] [res_y] [volume_bounces] [point_power]

Cases: smoke, smoke_back, rayleigh_smoke, homogeneous_fog, pure_absorption,
emission, rayleigh, overlap. Materials use Cycles Volume Coefficients + the
"density" attribute so the volume coefficients exactly match Vortex's
(scatter_color, absorption_color, density) coefficient model.
"""
import math
import sys
import time

import bpy
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
case = argv[0] if len(argv) > 0 else "smoke"
out_path = argv[1] if len(argv) > 1 else "/tmp/cycles_matrix.png"
vdb_path = argv[2] if len(argv) > 2 else "/tmp/volume_bench.vdb"
spp = int(argv[3]) if len(argv) > 3 else 32
res_x = int(argv[4]) if len(argv) > 4 else 960
res_y = int(argv[5]) if len(argv) > 5 else 540
volume_bounces = int(argv[6]) if len(argv) > 6 else 2
point_power = float(argv[7]) if len(argv) > 7 else 1800.0


def v2b(v):
    """Vortex Y-up -> Blender Z-up."""
    return Vector((v[0], -v[2], v[1]))


bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = "CYCLES"

prefs = bpy.context.preferences.addons["cycles"].preferences
prefs.compute_device_type = "OPTIX"
prefs.refresh_devices()
for dev in prefs.devices:
    dev.use = dev.type == "OPTIX"
scene.cycles.device = "GPU"

scene.cycles.samples = spp
scene.cycles.use_adaptive_sampling = False
scene.cycles.use_denoising = True
try:
    scene.cycles.denoiser = "OPTIX"
except Exception:
    scene.cycles.denoiser = "OPENIMAGEDENOISE"
scene.cycles.max_bounces = 6
scene.cycles.diffuse_bounces = 4
scene.cycles.glossy_bounces = 4
scene.cycles.transmission_bounces = 4
scene.cycles.volume_bounces = volume_bounces
scene.cycles.transparent_max_bounces = 8
scene.cycles.sample_clamp_direct = 0.0
scene.cycles.sample_clamp_indirect = 10.0
scene.render.use_persistent_data = True
scene.render.resolution_x = res_x
scene.render.resolution_y = res_y
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = "PNG"
scene.render.image_settings.color_mode = "RGBA"
scene.render.image_settings.color_depth = "8"
scene.view_settings.view_transform = "AgX"
scene.view_settings.look = "None"
scene.view_settings.exposure = 0.0
scene.view_settings.gamma = 1.0


def make_surface_mat(name, base_color, metallic, roughness):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*base_color, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    return mat


def combine_rgb(nodes, links, rgb):
    node = nodes.new("ShaderNodeCombineXYZ")
    node.inputs["X"].default_value = rgb[0]
    node.inputs["Y"].default_value = rgb[1]
    node.inputs["Z"].default_value = rgb[2]
    return node


def make_coeff_material(name, scatter, absorb, emission, g, phase, density_attr=None, density_scale=1.0):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    nodes = mat.node_tree.nodes
    links = mat.node_tree.links
    nodes.clear()
    out = nodes.new("ShaderNodeOutputMaterial")
    vol = nodes.new("ShaderNodeVolumeCoefficients")
    vol.phase = phase
    if phase == "HENYEY_GREENSTEIN":
        vol.inputs["Anisotropy"].default_value = g
    links.new(vol.outputs["Volume"], out.inputs["Volume"])

    if density_attr is not None:
        attr = nodes.new("ShaderNodeAttribute")
        attr.attribute_type = "GEOMETRY"
        attr.attribute_name = density_attr
        mul = nodes.new("ShaderNodeMath")
        mul.operation = "MULTIPLY"
        mul.inputs[1].default_value = density_scale
        links.new(attr.outputs["Fac"], mul.inputs[0])
        factor = mul.outputs["Value"]
    else:
        factor = None

    def set_vec(socket_name, rgb):
        color = combine_rgb(nodes, links, rgb)
        if factor is None:
            vol.inputs[socket_name].default_value = rgb
        else:
            scale = nodes.new("ShaderNodeVectorMath")
            scale.operation = "SCALE"
            links.new(color.outputs["Vector"], scale.inputs[0])
            links.new(factor, scale.inputs["Scale"])
            links.new(scale.outputs["Vector"], vol.inputs[socket_name])

    set_vec("Scatter Coefficients", scatter)
    set_vec("Absorption Coefficients", absorb)
    set_vec("Emission Coefficients", emission)
    return mat


def make_box_volume(name, bmin, bmax, mat):
    x0, y0, z0 = bmin
    x1, y1, z1 = bmax
    verts = [
        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
        (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
    ]
    faces = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(verts, [], faces)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    scene.collection.objects.link(obj)
    obj.data.materials.append(mat)
    return obj


def vortex_bounds_to_blender(bmin, bmax):
    # v2b(x, y, z) = (x, -z, y)
    return (bmin[0], -bmax[2], bmin[1]), (bmax[0], -bmin[2], bmax[1])


# Floor.
bpy.ops.mesh.primitive_cube_add(size=1.0, location=v2b((0.0, -1.35, 0.0)))
floor = bpy.context.active_object
floor.name = "Floor"
floor.scale = (12.0, 12.0, 0.2)
floor.data.materials.append(make_surface_mat("FloorMat", (0.42, 0.44, 0.48), 0.0, 0.72))

# Orange sphere.
bpy.ops.mesh.primitive_uv_sphere_add(segments=64, ring_count=32, radius=0.45, location=v2b((-0.85, -0.80, -0.55)))
sphere = bpy.context.active_object
sphere.name = "Orb"
bpy.ops.object.shade_smooth()
sphere.data.materials.append(make_surface_mat("OrbMat", (0.85, 0.35, 0.18), 0.15, 0.22))

FULL_MIN = (-1.2, -1.2, -1.2)
FULL_MAX = (1.2, 1.2, 1.2)
if case == "smoke" or case == "smoke_back" or case == "rayleigh_smoke" or case == "emission_smoke":
    bpy.ops.object.volume_import(filepath=vdb_path)
    vol_obj = bpy.context.active_object
    vol_obj.name = "Smoke"
    vol_obj.rotation_euler = (math.radians(90.0), 0.0, 0.0)
    g = -0.4 if case == "smoke_back" else 0.35
    phase = "RAYLEIGH" if case == "rayleigh_smoke" else "HENYEY_GREENSTEIN"
    if case == "emission_smoke":
        scatter = (0.2, 0.2, 0.2)
        absorb = (0.05, 0.05, 0.05)
        emission = (1.0 * 2.0, 0.45 * 2.0, 0.12 * 2.0)
    else:
        scatter = (0.82 * 3.6, 0.87 * 3.6, 0.94 * 3.6)
        absorb = (0.18 * 3.6, 0.19 * 3.6, 0.21 * 3.6)
        emission = (0.0, 0.0, 0.0)
    mat = make_coeff_material("SmokeMat", scatter, absorb, emission, g, phase,
                              density_attr="density", density_scale=1.0)
    vol_obj.data.materials.append(mat)
    print("volume object", vol_obj.name, "dims", tuple(vol_obj.dimensions))
else:
    if case == "homogeneous_fog":
        mat = make_coeff_material("FogMat", (0.8 * 0.8, 0.85 * 0.8, 0.90 * 0.8),
                                  (0.10 * 0.8, 0.12 * 0.8, 0.15 * 0.8), (0.0, 0.0, 0.0), 0.4, "HENYEY_GREENSTEIN")
        bmin, bmax = vortex_bounds_to_blender(FULL_MIN, FULL_MAX)
        make_box_volume("FogVolume", bmin, bmax, mat)
    elif case == "pure_absorption":
        mat = make_coeff_material("AbsorbMat", (0.0, 0.0, 0.0),
                                  (0.45, 0.25, 0.65), (0.0, 0.0, 0.0), 0.0, "HENYEY_GREENSTEIN")
        bmin, bmax = vortex_bounds_to_blender(FULL_MIN, FULL_MAX)
        make_box_volume("AbsorbVolume", bmin, bmax, mat)
    elif case == "emission":
        mat = make_coeff_material("EmissionMat", (0.10, 0.10, 0.10), (0.05, 0.05, 0.05),
                                  (1.0 * 2.0, 0.45 * 2.0, 0.12 * 2.0), 0.0, "HENYEY_GREENSTEIN")
        bmin, bmax = vortex_bounds_to_blender((-0.6, -0.6, -0.6), (0.6, 0.6, 0.6))
        make_box_volume("EmissionVolume", bmin, bmax, mat)
    elif case == "rayleigh":
        mat = make_coeff_material("RayleighMat", (0.9 * 0.7, 0.9 * 0.7, 1.0 * 0.7),
                                  (0.05 * 0.7, 0.05 * 0.7, 0.05 * 0.7), (0.0, 0.0, 0.0), 0.0, "RAYLEIGH")
        bmin, bmax = vortex_bounds_to_blender(FULL_MIN, FULL_MAX)
        make_box_volume("RayleighVolume", bmin, bmax, mat)
    elif case == "overlap":
        mat_a = make_coeff_material("OverlapA", (0.8 * 0.5, 0.2 * 0.5, 0.2 * 0.5),
                                    (0.05 * 0.5, 0.05 * 0.5, 0.05 * 0.5), (0.0, 0.0, 0.0), 0.0, "HENYEY_GREENSTEIN")
        mat_b = make_coeff_material("OverlapB", (0.2 * 0.6, 0.3 * 0.6, 0.9 * 0.6),
                                    (0.05 * 0.6, 0.05 * 0.6, 0.05 * 0.6), (0.0, 0.0, 0.0), 0.0, "HENYEY_GREENSTEIN")
        bmin, bmax = vortex_bounds_to_blender((-1.2, -1.2, -1.2), (0.2, 1.2, 1.2))
        make_box_volume("OverlapVolumeA", bmin, bmax, mat_a)
        # Inset in y/z so no faces are coplanar with volume A: Cycles' volume-stack
        # intersection skips a coincident second face, dropping one volume.
        bmin, bmax = vortex_bounds_to_blender((-0.6, -1.05, -1.05), (1.2, 1.05, 1.05))
        make_box_volume("OverlapVolumeB", bmin, bmax, mat_b)
    else:
        raise SystemExit(f"Unknown volume matrix case: {case}")

# World.
world = bpy.data.worlds.new("World")
scene.world = world
world.use_nodes = True
bg = world.node_tree.nodes.get("Background")
bg.inputs["Color"].default_value = (0.03, 0.04, 0.06, 1.0)
bg.inputs["Strength"].default_value = 0.25

# Point light.
light_data = bpy.data.lights.new(name="Key", type="POINT")
light_data.energy = point_power
light_data.color = (1.0, 0.95, 0.88)
light_data.shadow_soft_size = 0.35
light = bpy.data.objects.new(name="Key", object_data=light_data)
scene.collection.objects.link(light)
light.location = v2b((3.2, 4.2, 2.8))

# Camera.
cam_data = bpy.data.cameras.new("Camera")
cam_data.sensor_fit = "VERTICAL"
cam_data.angle = math.radians(40.0)
cam = bpy.data.objects.new("Camera", cam_data)
scene.collection.objects.link(cam)
eye = v2b((0.0, 0.85, 3.85))
target = v2b((0.0, -0.25, 0.0))
cam.location = eye
cam.rotation_euler = (target - eye).to_track_quat("-Z", "Y").to_euler()
scene.camera = cam

print(f"cycles volume matrix case={case} vdb={vdb_path} spp={spp} res={res_x}x{res_y}")
scene.render.filepath = "/tmp/cycles_volume_matrix_warm.png"
bpy.ops.render.render(write_still=True)

start = time.perf_counter()
scene.render.filepath = out_path
bpy.ops.render.render(write_still=True)
elapsed_ms = (time.perf_counter() - start) * 1000.0
print(f"CYCLES_VOLUME_MATRIX case={case} {res_x}x{res_y} {spp}spp: {elapsed_ms:.1f} ms -> {out_path}")
