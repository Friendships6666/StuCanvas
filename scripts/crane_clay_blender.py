import math
import os
import bpy
import bmesh
from mathutils import Vector, Matrix

os.makedirs("export", exist_ok=True)

# Clean scene
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = 'CYCLES'
scene.cycles.samples = 48
scene.cycles.use_denoising = True
scene.render.resolution_x = 1600
scene.render.resolution_y = 960
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = 'PNG'
scene.render.filepath = os.path.abspath("export/crane_clay_blender.png")

# Try GPU Cycles if available, fallback to CPU
prefs = bpy.context.preferences.addons['cycles'].preferences
try:
    prefs.compute_device_type = 'CUDA'
    prefs.get_devices()
    for d in prefs.devices:
        d.use = True
    scene.cycles.device = 'GPU'
except Exception:
    scene.cycles.device = 'CPU'

# Clay White-Model Materials
def make_clay_mat(name, color, roughness=0.62):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*color, 1.0)
    bsdf.inputs["Metallic"].default_value = 0.04
    bsdf.inputs["Roughness"].default_value = roughness
    return mat

clay_mat = make_clay_mat("ClayWhite", (0.86, 0.87, 0.89), 0.60)
clay_dark = make_clay_mat("ClayDark", (0.58, 0.60, 0.64), 0.68)
floor_mat = make_clay_mat("StudioFloor", (0.16, 0.18, 0.22), 0.78)

col = bpy.context.collection

def link_mesh(name, bm, mat=clay_mat):
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    col.objects.link(obj)
    obj.data.materials.append(mat)
    return obj

def make_beveled_box(name, size, bevel_w=0.03, mat=clay_mat):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.0)
    bmesh.ops.scale(bm, vec=size, verts=bm.verts)
    if bevel_w > 0.0:
        bmesh.ops.bevel(bm, geom=list(bm.edges), offset=bevel_w, segments=2, affect='EDGES')
    return link_mesh(name, bm, mat)

def make_cylinder(name, r1, r2, depth, segs=24, mat=clay_mat):
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=segs, radius1=r1, radius2=r2, depth=depth)
    return link_mesh(name, bm, mat)

def make_gear(name, teeth, r_out, r_in, thick, r_bore, mat=clay_mat):
    bm = bmesh.new()
    step = 2.0 * math.pi / teeth
    outer_verts = []
    inner_verts = []
    for i in range(teeth):
        a0 = i * step
        for ang, rad in [
            (a0, r_in),
            (a0 + step * 0.22, r_in),
            (a0 + step * 0.34, r_out),
            (a0 + step * 0.66, r_out),
            (a0 + step * 0.78, r_in),
        ]:
            outer_verts.append(bm.verts.new((rad * math.cos(ang), rad * math.sin(ang), -thick * 0.5)))
    n = len(outer_verts)
    for i in range(n):
        ang = 2.0 * math.pi * i / n
        inner_verts.append(bm.verts.new((r_bore * math.cos(ang), r_bore * math.sin(ang), -thick * 0.5)))
    for i in range(n):
        inext = (i + 1) % n
        bm.faces.new((inner_verts[i], outer_verts[i], outer_verts[inext], inner_verts[inext]))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    res = bmesh.ops.extrude_face_region(bm, geom=list(bm.faces))
    ext_verts = [g for g in res['geom'] if isinstance(g, bmesh.types.BMVert)]
    bmesh.ops.translate(bm, verts=ext_verts, vec=(0.0, 0.0, thick))
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    return link_mesh(name, bm, mat)

def make_strut_between(name, p_a, p_b, radius, mat=clay_mat):
    a = Vector(p_a)
    b = Vector(p_b)
    d = b - a
    length = d.length
    obj = make_cylinder(name, radius, radius, max(length, 1e-4), segs=12, mat=mat)
    obj.location = (a + b) * 0.5
    if length > 1e-6:
        obj.rotation_mode = 'QUATERNION'
        obj.rotation_quaternion = d.normalized().to_track_quat('Z', 'Y')
    return obj

# Convert StuCanvas (Y-up, Z-forward) -> Blender (Z-up, Y-forward): (x, y, z)_sc -> (x, -z, y)_bl
def sc(x, y, z):
    return Vector((x, -z, y))

# 1. Studio Floor
floor = make_beveled_box("StudioFloor", (24.0, 24.0, 0.04), bevel_w=0.0, mat=floor_mat)
floor.location = (0.0, 0.0, -0.02)

# 2. Undercarriage & Carrier Cab
chassis = make_beveled_box("Chassis", (1.58, 4.40, 0.28), bevel_w=0.04)
chassis.location = sc(0.0, 0.56, 0.0)

cab = make_beveled_box("CarrierCab", (1.52, 1.02, 0.72), bevel_w=0.04)
cab.location = sc(0.0, 0.94, 1.72)

windshield = make_beveled_box("CarrierWindshield", (1.30, 0.08, 0.34), bevel_w=0.01, mat=clay_dark)
windshield.location = sc(0.0, 1.04, 2.21)

bumper = make_beveled_box("FrontBumper", (1.64, 0.20, 0.18), bevel_w=0.03)
bumper.location = sc(0.0, 0.45, 2.26)

for k in range(4):
    bar = make_beveled_box(f"GrilleBar_{k}", (1.15, 0.06, 0.03), bevel_w=0.005)
    bar.location = sc(0.0, 0.58 + k * 0.065, 2.22)

# 4 Axles + 8 Wheels
for idx_a, az in enumerate([-1.65, -0.75, 0.75, 1.65]):
    axle = make_cylinder(f"Axle_{idx_a}", 0.08, 0.08, 1.76, segs=16)
    axle.location = sc(0.0, 0.40, az)
    axle.rotation_euler = (0.0, math.pi * 0.5, 0.0)
    for side, sx in enumerate([-0.92, 0.92]):
        tire = make_cylinder(f"Tire_{idx_a}_{side}", 0.40, 0.40, 0.28, segs=28, mat=clay_dark)
        tire.location = sc(sx, 0.40, az)
        tire.rotation_euler = (0.0, math.pi * 0.5, 0.0)

        rim = make_gear(f"RimGear_{idx_a}_{side}", 12, 0.26, 0.21, 0.30, 0.08)
        rim.location = sc(sx, 0.40, az)
        rim.rotation_euler = (0.0, math.pi * 0.5, 0.0)

        hub = make_cylinder(f"Hub_{idx_a}_{side}", 0.11, 0.09, 0.33, segs=16)
        hub.location = sc(sx, 0.40, az)
        hub.rotation_euler = (0.0, math.pi * 0.5, 0.0)

# 4 Outriggers
outriggers = [
    (-0.76,  1.25, -1.62,  1.88, -0.62),
    ( 0.76,  1.25,  1.62,  1.88,  0.62),
    (-0.76, -1.25, -1.62, -1.88,  0.62),
    ( 0.76, -1.25,  1.62, -1.88, -0.62),
]
for idx_o, (bx, bz, px, pz, yaw) in enumerate(outriggers):
    arm = make_beveled_box(f"OutriggerArm_{idx_o}", (0.18, 1.15, 0.16), bevel_w=0.015)
    arm.location = sc(0.5 * (bx + px), 0.52, 0.5 * (bz + pz))
    arm.rotation_euler = (0.0, 0.0, yaw)

    barrel = make_cylinder(f"JackBarrel_{idx_o}", 0.085, 0.085, 0.52, segs=16)
    barrel.location = sc(px, 0.44, pz)
    piston = make_cylinder(f"JackPiston_{idx_o}", 0.055, 0.055, 0.48, segs=16)
    piston.location = sc(px, 0.24, pz)
    pad = make_cylinder(f"JackPad_{idx_o}", 0.25, 0.22, 0.06, segs=20)
    pad.location = sc(px, 0.03, pz)

# 3. Slewing Ring & Upper Rotating House
slew_gear = make_gear("SlewRing", 28, 0.68, 0.61, 0.12, 0.35)
slew_gear.location = sc(0.0, 0.74, -0.15)

slew_deg = 28.0
slew_rad = math.radians(slew_deg)
slew_mat = Matrix.Translation(sc(0.0, 0.76, -0.15)) @ Matrix.Rotation(slew_rad, 4, 'Z')

def place_slew(obj, lx, ly, lz):
    obj.matrix_world = slew_mat @ Matrix.Translation(sc(lx, ly, lz))

upper_deck = make_beveled_box("UpperDeck", (1.50, 2.35, 0.20), bevel_w=0.03)
place_slew(upper_deck, 0.0, 0.14, -0.15)

engine = make_beveled_box("EngineHouse", (1.28, 1.10, 0.64), bevel_w=0.04)
place_slew(engine, 0.0, 0.56, -0.58)

exhaust = make_cylinder("Exhaust", 0.045, 0.045, 0.42, segs=14)
place_slew(exhaust, -0.48, 0.96, -0.92)

for k in range(4):
    cw = make_beveled_box(f"Counterweight_{k}", (1.44, 0.62, 0.14), bevel_w=0.025)
    place_slew(cw, 0.0, 0.30 + k * 0.16, -1.42)

op_cab = make_beveled_box("OperatorCab", (0.66, 1.06, 0.88), bevel_w=0.03)
place_slew(op_cab, 0.84, 0.62, 0.42)

op_win = make_beveled_box("OperatorWin", (0.54, 0.06, 0.42), bevel_w=0.005, mat=clay_dark)
place_slew(op_win, 0.84, 0.74, 0.93)

# A-Frame Gantry & Backstays
g_top_l = slew_mat @ sc(-0.34, 1.85, -0.45)
g_top_r = slew_mat @ sc( 0.34, 1.85, -0.45)
make_strut_between("GantryFL", slew_mat @ sc(-0.46, 0.24,  0.15), g_top_l, 0.042)
make_strut_between("GantryFR", slew_mat @ sc( 0.46, 0.24,  0.15), g_top_r, 0.042)
make_strut_between("GantryRL", slew_mat @ sc(-0.46, 0.24, -1.05), g_top_l, 0.042)
make_strut_between("GantryRR", slew_mat @ sc( 0.46, 0.24, -1.05), g_top_r, 0.042)
make_strut_between("GantryTop", g_top_l, g_top_r, 0.045)
make_strut_between("BackstayL", g_top_l, slew_mat @ sc(-0.46, 0.78, -1.35), 0.020)
make_strut_between("BackstayR", g_top_r, slew_mat @ sc( 0.46, 0.78, -1.35), 0.020)

# 4. 11-Bay Lattice Boom + Twin Luffing Cylinders + Forestays
boom_pitch_rad = math.radians(44.0)
# In Blender Z-up (Y-forward is -Y_bl), pitching upward around X from -Y toward +Z is rotation(-boom_pitch_rad, 'X')
boom_mat = slew_mat @ Matrix.Translation(sc(0.0, 0.34, 0.35)) @ Matrix.Rotation(-boom_pitch_rad, 4, 'X')

pivot_blk = make_beveled_box("BoomPivot", (0.56, 0.48, 0.52), bevel_w=0.03)
pivot_blk.matrix_world = boom_mat

# Build 11-bay lattice boom using triangulated box bay wireframe in bmesh
bm_bay = bmesh.new()
bmesh.ops.create_cube(bm_bay, size=1.0)
bmesh.ops.scale(bm_bay, vec=(0.46, 0.50, 0.46), verts=bm_bay.verts)
bmesh.ops.triangulate(bm_bay, faces=list(bm_bay.faces))
bay_edges = [(Vector(e.verts[0].co), Vector(e.verts[1].co)) for e in bm_bay.edges]
bm_bay.free()

for b in range(11):
    bay_offset = boom_mat @ Matrix.Translation((0.0, -(0.48 + b * 0.50), 0.0))
    for ei, (va, vb) in enumerate(bay_edges):
        make_strut_between(f"BoomStrut_{b}_{ei}", bay_offset @ va, bay_offset @ vb, 0.018)

boom_head = make_beveled_box("BoomHead", (0.44, 0.52, 0.42), bevel_w=0.03)
boom_head.matrix_world = boom_mat @ Matrix.Translation(sc(0.0, 0.0, 5.95))

for si, sx in enumerate([-0.08, 0.08]):
    sh = make_cylinder(f"Sheave_{si}", 0.16, 0.16, 0.07, segs=24)
    sh.matrix_world = boom_mat @ Matrix.Translation(sc(sx, 0.0, 6.26)) @ Matrix.Rotation(math.pi * 0.5, 4, 'Y')

make_strut_between("ForestayL", g_top_l, boom_mat @ sc(-0.20, 0.22, 5.85), 0.018)
make_strut_between("ForestayR", g_top_r, boom_mat @ sc( 0.20, 0.22, 5.85), 0.018)

for si, sx in enumerate([-0.26, 0.26]):
    c_base = slew_mat @ sc(sx, 0.22, 0.78)
    c_top = boom_mat @ sc(sx, -0.20, 1.95)
    c_mid = c_base.lerp(c_top, 0.58)
    make_strut_between(f"LuffBarrel_{si}", c_base, c_mid, 0.065)
    make_strut_between(f"LuffPiston_{si}", c_mid, c_top, 0.038)

# 5. Hoist Cables, Hook Block, Curved J-Hook & Suspended Beam Load
tip_center = boom_mat @ sc(0.0, -0.02, 6.26)
hook_drop = 2.15
hook_z = max(0.95, tip_center.z - hook_drop)

for si, sx in enumerate([-0.07, 0.07]):
    make_strut_between(
        f"HoistCable_{si}",
        Vector((tip_center.x + sx, tip_center.y, tip_center.z)),
        Vector((tip_center.x + sx, tip_center.y, hook_z + 0.14)),
        0.014,
    )

hook_blk = make_beveled_box("HookBlock", (0.22, 0.16, 0.28), bevel_w=0.025)
hook_blk.location = (tip_center.x, tip_center.y, hook_z)

hook_neck = make_cylinder("HookNeck", 0.032, 0.032, 0.14, segs=14)
hook_neck.location = (tip_center.x, tip_center.y, hook_z - 0.18)

# Curved J-hook via Blender Bezier/Poly Curve with bevel depth
curve_data = bpy.data.curves.new("JHookCurve", type='CURVE')
curve_data.dimensions = '3D'
curve_data.bevel_depth = 0.028
curve_data.bevel_resolution = 4
spline = curve_data.splines.new('NURBS')
pts = [
    (0.0, 0.0, 0.0, 1.0),
    (0.0, 0.0, -0.10, 1.0),
    (0.06, 0.0, -0.18, 1.0),
    (0.13, 0.0, -0.15, 1.0),
    (0.15, 0.0, -0.07, 1.0),
]
spline.points.add(len(pts) - 1)
for i, pt in enumerate(pts):
    spline.points[i].co = pt
spline.use_endpoint_u = True
hook_obj = bpy.data.objects.new("JHook", curve_data)
col.objects.link(hook_obj)
hook_obj.location = (tip_center.x - 0.02, tip_center.y, hook_z - 0.22)
hook_obj.data.materials.append(clay_mat)

# Suspended Structural Beam + 4-leg Sling Pyramid
sling_top = Vector((tip_center.x, tip_center.y, hook_z - 0.38))
load_z = hook_z - 0.88
for ci, (dx, dy) in enumerate([(-0.62, -0.10), (-0.62, 0.10), (0.62, -0.10), (0.62, 0.10)]):
    make_strut_between(f"Sling_{ci}", sling_top, Vector((tip_center.x + dx, tip_center.y + dy, load_z + 0.11)), 0.010)

load_beam = make_beveled_box("LoadBeam", (1.50, 0.28, 0.22), bevel_w=0.02)
load_beam.location = (tip_center.x, tip_center.y, load_z)

# 6. Studio Lighting & Camera (matching StuCanvas framing)
world = bpy.data.worlds.new("ClayWorld")
scene.world = world
world.use_nodes = True
bg = world.node_tree.nodes.get("Background")
bg.inputs["Color"].default_value = (0.14, 0.16, 0.21, 1.0)
bg.inputs["Strength"].default_value = 0.85

key_data = bpy.data.lights.new("KeySun", type='SUN')
key_data.energy = 3.2
key_data.angle = math.radians(4.0)
key_obj = bpy.data.objects.new("KeySun", key_data)
col.objects.link(key_obj)
key_obj.rotation_mode = 'QUATERNION'
key_obj.rotation_quaternion = sc(-0.55, -0.82, -0.45).normalized().to_track_quat('-Z', 'Y')

fill_data = bpy.data.lights.new("FillSun", type='SUN')
fill_data.energy = 1.1
fill_data.color = (0.82, 0.90, 1.0)
fill_obj = bpy.data.objects.new("FillSun", fill_data)
col.objects.link(fill_obj)
fill_obj.rotation_mode = 'QUATERNION'
fill_obj.rotation_quaternion = sc(0.65, -0.35, 0.55).normalized().to_track_quat('-Z', 'Y')

cam_data = bpy.data.cameras.new("Cam")
cam_data.lens_unit = 'FOV'
cam_data.angle = math.radians(38.0)
cam_data.sensor_fit = 'VERTICAL'
cam_obj = bpy.data.objects.new("Cam", cam_data)
col.objects.link(cam_obj)
scene.camera = cam_obj

cam_yaw = 0.72
cam_dist = 12.60
cam_height = 3.55
cam_eye = sc(cam_dist * math.cos(cam_yaw), cam_height, cam_dist * math.sin(cam_yaw))
cam_tgt = sc(0.0, 2.55, 0.85)
cam_obj.location = cam_eye
cam_obj.rotation_mode = 'QUATERNION'
cam_obj.rotation_quaternion = (cam_tgt - cam_eye).normalized().to_track_quat('-Z', 'Y')

bpy.ops.render.render(write_still=True)
print("Rendered Blender clay crane to:", scene.render.filepath)
