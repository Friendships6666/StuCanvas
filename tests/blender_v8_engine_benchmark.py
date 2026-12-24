import math
import os
import sys
import time
import bpy
from mathutils import Euler, Matrix, Vector


def sc_pt(x, y, z):
    # Right-handed mapping from StuCanvas Y-up (x, y, z) to Blender Z-up (x, -z, y)
    return Vector((x, -z, y))


def make_pbr_mat(name, base_color, metallic=0.0, roughness=0.5, coat=0.0, coat_roughness=0.1):
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = (*base_color, 1.0)
    bsdf.inputs["Metallic"].default_value = metallic
    bsdf.inputs["Roughness"].default_value = roughness
    if "Coat Weight" in bsdf.inputs:
        bsdf.inputs["Coat Weight"].default_value = coat
        bsdf.inputs["Coat Roughness"].default_value = coat_roughness
    return mat


def assign_mat(obj, mat):
    if obj.data.materials:
        obj.data.materials[0] = mat
    else:
        obj.data.materials.append(mat)


def add_box(name, size, loc=(0, 0, 0), rot_deg=(0, 0, 0), mat=None):
    bpy.ops.mesh.primitive_cube_add(size=1.0, location=(0, 0, 0))
    obj = bpy.context.active_object
    obj.name = name
    obj.scale = (size[0], size[2], size[1])
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    obj.rotation_euler = Euler((math.radians(rot_deg[0]), math.radians(rot_deg[1]), math.radians(rot_deg[2])), "XYZ")
    obj.location = sc_pt(*loc)
    if mat:
        assign_mat(obj, mat)
    return obj


def add_cylinder(name, radius, depth, segs=48, loc=(0, 0, 0), rot_deg=(0, 0, 0), mat=None):
    bpy.ops.mesh.primitive_cylinder_add(vertices=segs, radius=radius, depth=depth, location=(0, 0, 0))
    obj = bpy.context.active_object
    obj.name = name
    obj.rotation_euler = Euler((math.radians(rot_deg[0]), math.radians(rot_deg[1]), math.radians(rot_deg[2])), "XYZ")
    obj.location = sc_pt(*loc)
    if mat:
        assign_mat(obj, mat)
    return obj


def add_cone(name, r1, r2, depth, segs=36, loc=(0, 0, 0), rot_deg=(0, 0, 0), mat=None):
    bpy.ops.mesh.primitive_cone_add(vertices=segs, radius1=r1, radius2=r2, depth=depth, location=(0, 0, 0))
    obj = bpy.context.active_object
    obj.name = name
    obj.rotation_euler = Euler((math.radians(rot_deg[0]), math.radians(rot_deg[1]), math.radians(rot_deg[2])), "XYZ")
    obj.location = sc_pt(*loc)
    if mat:
        assign_mat(obj, mat)
    return obj


def add_torus(name, major_r, minor_r, segs=32, loc=(0, 0, 0), rot_deg=(0, 0, 0), mat=None):
    bpy.ops.mesh.primitive_torus_add(
        major_segments=segs, minor_segments=max(12, segs // 2),
        major_radius=major_r, minor_radius=minor_r, location=(0, 0, 0)
    )
    obj = bpy.context.active_object
    obj.name = name
    obj.rotation_euler = Euler((math.radians(rot_deg[0]), math.radians(rot_deg[1]), math.radians(rot_deg[2])), "XYZ")
    obj.location = sc_pt(*loc)
    if mat:
        assign_mat(obj, mat)
    return obj


def add_pipe(name, pts_sc, radius, segs=20, mat=None):
    curve_data = bpy.data.curves.new(name=name + "_curve", type="CURVE")
    curve_data.dimensions = "3D"
    curve_data.bevel_depth = radius
    curve_data.bevel_resolution = max(4, segs // 4)
    curve_data.use_fill_caps = True
    spline = curve_data.splines.new("POLY")
    spline.points.add(len(pts_sc) - 1)
    for idx, p in enumerate(pts_sc):
        bp = sc_pt(*p)
        spline.points[idx].co = (bp.x, bp.y, bp.z, 1.0)
    obj = bpy.data.objects.new(name, curve_data)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    bpy.ops.object.convert(target="MESH")
    obj = bpy.context.active_object
    if mat:
        assign_mat(obj, mat)
    obj.select_set(False)
    return obj


def bool_subtract(base_obj, cutter_obj):
    mod = base_obj.modifiers.new(name="BoolCut", type="BOOLEAN")
    mod.operation = "DIFFERENCE"
    mod.solver = "EXACT"
    mod.object = cutter_obj
    bpy.context.view_layer.objects.active = base_obj
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(cutter_obj, do_unlink=True)


def set_bank_transform(obj, local_sc, bank_rot_x_deg, world_sc):
    # Match StuCanvas: translate(local) -> rotateX(bank_rot_x_deg) -> translate(world)
    # In Blender Z-up, StuCanvas +X rotation is +X rotation (since +Y->+Z, +Z->-Y)
    m_local = Matrix.Translation(sc_pt(*local_sc))
    m_rot = Matrix.Rotation(math.radians(bank_rot_x_deg), 4, "X")
    m_world = Matrix.Translation(sc_pt(*world_sc))
    obj.matrix_world = m_world @ m_rot @ m_local @ obj.matrix_world


def build_v8_scene(out_png):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    t_model0 = time.perf_counter()

    # 1. Materials
    floor_mat = make_pbr_mat("Floor", (0.10, 0.11, 0.13), metallic=0.05, roughness=0.28, coat=0.15, coat_roughness=0.18)
    cast_alum = make_pbr_mat("CastAlum", (0.72, 0.74, 0.77), metallic=0.92, roughness=0.32)
    dark_iron = make_pbr_mat("DarkIron", (0.16, 0.17, 0.19), metallic=0.85, roughness=0.42)
    red_cover = make_pbr_mat("RedCover", (0.78, 0.06, 0.06), metallic=0.35, roughness=0.20, coat=0.65, coat_roughness=0.08)
    chrome = make_pbr_mat("Chrome", (0.92, 0.93, 0.96), metallic=1.0, roughness=0.08)
    titanium = make_pbr_mat("Titanium", (0.76, 0.65, 0.50), metallic=1.0, roughness=0.18)
    rubber = make_pbr_mat("Rubber", (0.05, 0.055, 0.06), metallic=0.0, roughness=0.75)
    gold_bolt = make_pbr_mat("GoldBolt", (0.92, 0.72, 0.26), metallic=1.0, roughness=0.16)

    # 2. Floor, Oil Pan, Crankcase, Crankshaft
    add_box("Floor", (14.0, 0.10, 14.0), loc=(0.0, -0.05, 0.0), mat=floor_mat)
    add_box("OilPan", (0.56, 0.10, 0.26), loc=(0.0, 0.06, 0.0), mat=dark_iron)
    for k in range(4):
        add_box(f"PanFin_{k}", (0.52, 0.015, 0.28), loc=(0.0, 0.025 + k * 0.022, 0.0), mat=dark_iron)
    add_box("Crankcase", (0.54, 0.14, 0.24), loc=(0.0, 0.18, 0.0), mat=cast_alum)
    add_cylinder("Crankshaft", 0.055, 0.62, 48, loc=(0.0, 0.18, 0.0), rot_deg=(0.0, 90.0, 0.0), mat=chrome)

    # 3. Left & Right 90-degree Cylinder Banks + Heads + Valve Covers + Exhaust Headers
    for side in (-1, 1):
        s = float(side)
        bank_rot = s * 45.0
        x_stagger = 0.014 if side == 1 else -0.014
        world_off = (x_stagger, 0.19, s * 0.04)

        bank = add_box(f"Bank_{side}", (0.50, 0.22, 0.16), mat=cast_alum)
        for i in range(4):
            cx = -0.1725 + i * 0.115
            bore = add_cylinder(f"Bore_{side}_{i}", 0.043, 0.26, 36, loc=(cx, 0.02, 0.0))
            bool_subtract(bank, bore)
        set_bank_transform(bank, (0.0, 0.13, 0.0), bank_rot, world_off)

        head = add_box(f"Head_{side}", (0.51, 0.075, 0.185), mat=cast_alum)
        set_bank_transform(head, (0.0, 0.275, 0.0), bank_rot, world_off)

        cover = add_box(f"Cover_{side}", (0.49, 0.065, 0.165), mat=red_cover)
        set_bank_transform(cover, (0.0, 0.345, 0.0), bank_rot, world_off)

        for r in range(4):
            rib = add_box(f"Rib_{side}_{r}", (0.46, 0.012, 0.014), mat=chrome)
            set_bank_transform(rib, (0.0, 0.382, -0.054 + r * 0.036), bank_rot, world_off)

        for b in range(5):
            bolt = add_cylinder(f"Bolt_{side}_{b}", 0.008, 0.016, 16, mat=gold_bolt)
            set_bank_transform(bolt, (-0.21 + b * 0.105, 0.382, s * 0.072), bank_rot, world_off)

        for i in range(4):
            cx = x_stagger - 0.1725 + i * 0.115
            spine = [
                (cx, 0.36, s * 0.25),
                (cx, 0.33, s * 0.35),
                (cx * 0.72 - 0.06, 0.23, s * 0.38),
                (-0.18, 0.15, s * 0.32),
                (-0.33, 0.14, s * 0.28),
            ]
            add_pipe(f"Header_{side}_{i}", spine, 0.020, 20, mat=titanium)
        add_cylinder(f"Collector_{side}", 0.036, 0.14, 32, loc=(-0.36, 0.14, s * 0.28), rot_deg=(0.0, 90.0, 0.0), mat=titanium)

    # 4. Center V-Valley Intake Plenum, Fuel Rails & 8 Chrome Velocity Stacks
    add_box("Plenum", (0.46, 0.075, 0.16), loc=(0.0, 0.42, 0.0), mat=dark_iron)
    for side in (-1, 1):
        s = float(side)
        add_cylinder(f"FuelRail_{side}", 0.012, 0.46, 24, loc=(0.0, 0.46, s * 0.095), rot_deg=(0.0, 90.0, 0.0), mat=red_cover)
        for i in range(4):
            cx = -0.1725 + i * 0.115
            add_cone(f"Stack_{side}_{i}", 0.022, 0.030, 0.11, 36, loc=(cx, 0.505, s * 0.048), mat=chrome)
            add_torus(f"StackLip_{side}_{i}", 0.030, 0.0055, 24, loc=(cx, 0.560, s * 0.048), mat=chrome)

    # 5. Front Timing Cover, Pulleys & Serpentine Belt
    add_box("TimingCover", (0.055, 0.26, 0.28), loc=(0.295, 0.22, 0.0), mat=cast_alum)
    pulleys = [
        ("CrankPulley", 0.18, 0.00, 0.072, 0.036, dark_iron),
        ("WaterPump", 0.32, 0.00, 0.052, 0.030, chrome),
        ("CamGearR", 0.39, 0.17, 0.056, 0.028, dark_iron),
        ("CamGearL", 0.39, -0.17, 0.056, 0.028, dark_iron),
        ("Tensioner", 0.24, 0.14, 0.030, 0.026, chrome),
        ("Idler", 0.24, -0.14, 0.030, 0.026, chrome),
    ]
    for pname, py, pz, pr, pw, pmat in pulleys:
        add_cylinder(pname, pr, pw, 48, loc=(0.345, py, pz), rot_deg=(0.0, 90.0, 0.0), mat=pmat)
        add_cylinder(pname + "_Hub", pr * 0.35, pw + 0.012, 24, loc=(0.348, py, pz), rot_deg=(0.0, 90.0, 0.0), mat=gold_bolt)

    belt_loop = [
        (0.345, 0.11, 0.0), (0.345, 0.24, 0.165), (0.345, 0.44, 0.18),
        (0.345, 0.37, 0.0), (0.345, 0.44, -0.18), (0.345, 0.24, -0.165), (0.345, 0.11, 0.0),
    ]
    add_pipe("Belt", belt_loop, 0.011, 12, mat=rubber)

    # 6. Rear Flywheel with 6 Boolean Holes + Ring Gear
    flywheel = add_cylinder("Flywheel", 0.155, 0.036, 64, rot_deg=(0.0, 90.0, 0.0), mat=dark_iron)
    for i in range(6):
        a = i * math.pi / 3.0
        hole = add_cylinder(f"FlyHole_{i}", 0.026, 0.06, 24, loc=(0.0, 0.088 * math.cos(a), 0.088 * math.sin(a)), rot_deg=(0.0, 90.0, 0.0))
        bool_subtract(flywheel, hole)
    flywheel.location = sc_pt(-0.31, 0.18, 0.0)
    add_torus("RingGear", 0.158, 0.010, 48, loc=(-0.31, 0.18, 0.0), rot_deg=(0.0, 90.0, 0.0), mat=chrome)

    t_model1 = time.perf_counter()
    modeling_ms = (t_model1 - t_model0) * 1000.0

    # Mesh stats
    depsgraph = bpy.context.evaluated_depsgraph_get()
    total_verts, total_tris, mesh_count = 0, 0, 0
    for obj in bpy.data.objects:
        if obj.type == "MESH":
            mesh_count += 1
            me = obj.evaluated_get(depsgraph).to_mesh()
            me.calc_loop_triangles()
            total_verts += len(me.vertices)
            total_tris += len(me.loop_triangles)
            obj.evaluated_get(depsgraph).to_mesh_clear()

    # 7. World, Studio Area Lights & Camera
    scene = bpy.context.scene
    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    bg.inputs["Color"].default_value = (0.14, 0.16, 0.21, 1.0)
    bg.inputs["Strength"].default_value = 0.80

    def add_area_light(name, pos_sc, target_sc, color, energy, size):
        ldata = bpy.data.lights.new(name=name, type="AREA")
        ldata.energy = energy
        ldata.color = color
        ldata.shape = "SQUARE"
        ldata.size = size
        lobj = bpy.data.objects.new(name, ldata)
        bpy.context.collection.objects.link(lobj)
        lobj.location = sc_pt(*pos_sc)
        direction = sc_pt(*target_sc) - lobj.location
        lobj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()

    add_area_light("KeyLight", (1.5, 1.8, 1.6), (0.0, 0.25, 0.0), (1.0, 0.96, 0.90), 260.0, 1.6)
    add_area_light("RimLight", (-1.8, 1.4, -1.4), (0.0, 0.25, 0.0), (0.64, 0.82, 1.0), 200.0, 1.8)
    add_area_light("TopLight", (0.1, 2.3, 0.1), (0.0, 0.25, 0.0), (1.0, 0.99, 0.97), 160.0, 1.5)

    cam_data = bpy.data.cameras.new("Camera")
    cam_data.lens_unit = "FOV"
    cam_data.sensor_fit = "VERTICAL"
    cam_data.angle = math.radians(34.0)
    cam_obj = bpy.data.objects.new("Camera", cam_data)
    bpy.context.collection.objects.link(cam_obj)
    cam_obj.location = sc_pt(1.12, 0.72, 1.08)
    cam_dir = sc_pt(-0.02, 0.29, 0.0) - cam_obj.location
    cam_obj.rotation_euler = cam_dir.to_track_quat("-Z", "Y").to_euler()
    scene.camera = cam_obj

    # 8. Cycles OptiX Render Settings (1920x1080 @ 64 spp, 8 bounces, OptiX Denoise)
    scene.render.engine = "CYCLES"
    prefs = bpy.context.preferences.addons["cycles"].preferences
    prefs.compute_device_type = "OPTIX"
    prefs.get_devices()
    for dev in prefs.devices:
        dev.use = (dev.type == "OPTIX")
    scene.cycles.device = "GPU"
    scene.cycles.samples = 64
    scene.cycles.use_adaptive_sampling = False
    scene.cycles.max_bounces = 8
    scene.cycles.use_denoising = True
    scene.cycles.denoiser = "OPTIX"
    scene.render.resolution_x = 1920
    scene.render.resolution_y = 1080
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.filepath = out_png

    os.makedirs(os.path.dirname(out_png), exist_ok=True)
    t_r0 = time.perf_counter()
    bpy.ops.render.render(write_still=True)
    t_r1 = time.perf_counter()
    render_ms = (t_r1 - t_r0) * 1000.0

    print("=== Blender 5.3 Cycles OptiX V8 Engine Benchmark ===")
    print(f"Parts: {mesh_count} | Verts: {total_verts} | Tris: {total_tris}")
    print(f"Modeling time:    {modeling_ms:.2f} ms")
    print(f"Render (OptiX):   {render_ms:.2f} ms (1920x1080 @ 64 spp, OptiX Denoise)")
    print(f"Output PNG:       {out_png}")


if __name__ == "__main__":
    argv = sys.argv
    out_path = "/home/friendships666/StuCanvas-Reborn/output/v8_blender_cycles.png"
    if "--" in argv:
        idx = argv.index("--")
        if idx + 1 < len(argv):
            out_path = argv[idx + 1]
    build_v8_scene(out_path)
