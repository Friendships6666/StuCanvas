"""Reproducible Blender/Cycles comparison scene for Vortex's volume benchmark.

Usage:
  blender -b --factory-startup --python tests/cycles_volume_compare.py -- \
      /tmp/cycles_volume.png /tmp/volume_bench_opt2.vdb [point_power_watts]

The scene matches tests/vortex_volume_benchmark.cpp:
  - 1280x720, 64 fixed spp, AgX, exposure 0
  - camera eye (0,0.85,3.85), target (0,-0.25,0), vertical FOV 40 deg
  - floor, orange sphere, VDB smoke [-1.2,1.2]^3
  - point light (3.2,4.2,2.8), radius 0.35
  - scattering density 3.6*VDB, scatter color (0.82,0.87,0.94), absorption (0.18,0.19,0.21)
  - volume bounces 2, max bounces 6, OptiX GPU + OptiX/OIDN denoise
"""
import math
import sys
import time

import bpy
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
out_path = argv[0] if len(argv) > 0 else "/tmp/cycles_volume.png"
vdb_path = argv[1] if len(argv) > 1 else "/tmp/volume_bench_opt2.vdb"
# 1800 W is calibrated so Cycles and Vortex have nearly equal mean output luminance.
point_power = float(argv[2]) if len(argv) > 2 else 1800.0
spp = int(argv[3]) if len(argv) > 3 else 64
res_x = int(argv[4]) if len(argv) > 4 else 1280
res_y = int(argv[5]) if len(argv) > 5 else 720
volume_bounces = int(argv[6]) if len(argv) > 6 else 2
use_volume = not (len(argv) > 7 and argv[7] == "novol")


def v2b(v):
    """Vortex Y-up -> Blender Z-up."""
    return Vector((v[0], -v[2], v[1]))


# Clean scene.
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = "CYCLES"

# GPU device.
prefs = bpy.context.preferences.addons["cycles"].preferences
prefs.compute_device_type = "OPTIX"
prefs.refresh_devices()
for dev in prefs.devices:
    dev.use = dev.type == "OPTIX"
scene.cycles.device = "GPU"

# Sampling / bounces.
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

# Color management matching the Vortex AgX output.
scene.view_settings.view_transform = "AgX"
scene.view_settings.look = "None"
scene.view_settings.exposure = 0.0
scene.view_settings.gamma = 1.0


def make_material(name, base_color, metallic, roughness):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*base_color, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    return mat


# Floor.
bpy.ops.mesh.primitive_cube_add(size=1.0, location=v2b((0.0, -1.35, 0.0)))
floor = bpy.context.active_object
floor.name = "Floor"
floor.scale = (12.0, 12.0, 0.2)
floor.data.materials.append(make_material("FloorMat", (0.42, 0.44, 0.48), 0.0, 0.72))

# Orange sphere.
bpy.ops.mesh.primitive_uv_sphere_add(segments=64, ring_count=32, radius=0.45, location=v2b((-0.85, -0.80, -0.55)))
sphere = bpy.context.active_object
sphere.name = "Orb"
bpy.ops.object.shade_smooth()
sphere.data.materials.append(make_material("OrbMat", (0.85, 0.35, 0.18), 0.15, 0.22))

if use_volume:
    # Volume from OpenVDB. Imported data is Z-up; rotate once to match Vortex Y-up coordinates.
    bpy.ops.object.volume_import(filepath=vdb_path)
    vol_obj = bpy.context.active_object
    vol_obj.name = "Smoke"
    vol_obj.rotation_euler = (math.radians(90.0), 0.0, 0.0)

    vol_mat = bpy.data.materials.new("SmokeMat")
    vol_mat.use_nodes = True
    nodes = vol_mat.node_tree.nodes
    links = vol_mat.node_tree.links
    nodes.clear()
    out = nodes.new("ShaderNodeOutputMaterial")
    principled = nodes.new("ShaderNodeVolumePrincipled")
    principled.inputs["Color"].default_value = (0.82, 0.87, 0.94, 1.0)
    principled.inputs["Density"].default_value = 3.6
    principled.inputs["Anisotropy"].default_value = 0.35
    principled.inputs["Absorption Color"].default_value = (0.18, 0.19, 0.21, 1.0)
    links.new(principled.outputs["Volume"], out.inputs["Volume"])
    vol_obj.data.materials.append(vol_mat)
    print("volume object", vol_obj.name, "dims", tuple(vol_obj.dimensions), "materials", len(vol_obj.data.materials))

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

print(f"cycles scene: vdb={vdb_path} light_power={point_power:.3f} spp={spp} res={res_x}x{res_y}")

# Warm-up (pipeline + denoiser + persistent data initialization), excluded from timing.
scene.render.filepath = "/tmp/cycles_volume_warm.png"
bpy.ops.render.render(write_still=True)

start = time.perf_counter()
scene.render.filepath = out_path
bpy.ops.render.render(write_still=True)
elapsed_ms = (time.perf_counter() - start) * 1000.0
print(f"CYCLES_VOLUME_BENCHMARK {res_x}x{res_y} {spp}spp: {elapsed_ms:.1f} ms -> {out_path}")
