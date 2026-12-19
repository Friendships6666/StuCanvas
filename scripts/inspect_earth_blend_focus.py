import bpy
import math
from mathutils import Vector

sc = bpy.context.scene
print('FRAME', sc.frame_current)
dg = bpy.context.evaluated_depsgraph_get()
sc.frame_set(sc.frame_current)
dg = bpy.context.evaluated_depsgraph_get()

print('--- evaluated object world transforms (frame %d) ---' % sc.frame_current)
for o in bpy.data.objects:
    oe = o.evaluated_get(dg)
    mw = oe.matrix_world
    loc = mw.translation
    print('OBJ', o.name, o.type)
    print('   loc', tuple(round(v, 4) for v in loc))
    print('   matrix_world', [tuple(round(v, 5) for v in row) for row in mw])
    if o.type == 'MESH':
        sc_x = math.sqrt(mw[0][0] ** 2 + mw[1][0] ** 2 + mw[2][0] ** 2)
        print('   world_scale=%.5f approx_world_radius=%.4f' % (sc_x, sc_x * max(v.co.length for v in o.data.vertices)))
    if o.type == 'LIGHT':
        ld = o.data
        print('   light', ld.type, 'energy', ld.energy, 'color', tuple(ld.color))
        if ld.type == 'SUN':
            # sun direction: local -Z rotated by matrix_world
            d = (mw.to_3x3() @ Vector((0, 0, -1))).normalized()
            print('   sun_dir_world (light travel dir, -Z)', tuple(round(v, 5) for v in d),
                  'angle_deg', round(math.degrees(ld.angle), 4), 'angle_rad', ld.angle)
    if o.type == 'CAMERA':
        cd = o.data
        print('   camera lens', cd.lens, 'sensor_width', cd.sensor_width, 'sensor_height', cd.sensor_height,
              'sensor_fit', cd.sensor_fit, 'angle_x_deg', round(math.degrees(cd.angle_x), 4),
              'angle', round(math.degrees(cd.angle), 4))
        fwd = (mw.to_3x3() @ Vector((0, 0, -1))).normalized()
        up = (mw.to_3x3() @ Vector((0, 1, 0))).normalized()
        print('   fwd', tuple(round(v, 4) for v in fwd), 'up', tuple(round(v, 4) for v in up))

print()
print('--- Material.001 socket detail ---')
m = bpy.data.materials['Material.001']
for n in m.node_tree.nodes:
    if n.bl_idname in ('ShaderNodeHueSaturation', 'ShaderNodeMapRange', 'ShaderNodeDisplacement',
                      'ShaderNodeBsdfPrincipled', 'ShaderNodeBlackbody'):
        print('NODE', n.bl_idname, n.name)
        for s in n.inputs:
            if s.is_linked:
                print('   IN[%s] id=%s LINKED from %s[%s]' % (s.name, s.identifier, s.links[0].from_node.name, s.links[0].from_socket.name))
            else:
                try:
                    print('   IN[%s] id=%s = %s' % (s.name, s.identifier, tuple(round(x, 5) for x in s.default_value) if hasattr(s.default_value, '__len__') else round(float(s.default_value), 5)))
                except Exception as e:
                    print('   IN[%s] id=%s err %s' % (s.name, s.identifier, e))
        for p in ('temperature', 'value'):
            if hasattr(n, p):
                print('   prop %s = %s' % (p, getattr(n, p)))
    if n.bl_idname == 'ShaderNodeTexImage':
        print('NODE', n.bl_idname, n.name, 'image', n.image.name if n.image else None,
              'colorspace', n.image.colorspace_settings.name if n.image else None,
              'interp', n.interpolation, 'ext', n.extension)
        for s in n.inputs:
            if s.is_linked:
                print('   IN[%s] LINKED from %s[%s]' % (s.name, s.links[0].from_node.name, s.links[0].from_socket.name))
        for s in n.outputs:
            print('   OUT', s.name, 'linked', s.is_linked, '->', [l.to_node.name + '.' + l.to_socket.name for l in s.links])

print()
print('--- Material (clouds) detail ---')
m = bpy.data.materials['Material']
for n in m.node_tree.nodes:
    print('NODE', n.bl_idname, n.name)
    if n.bl_idname == 'ShaderNodeTexImage':
        print('   image', n.image.name, 'colorspace', n.image.colorspace_settings.name, 'interp', n.interpolation, 'ext', n.extension)
        for s in n.outputs:
            print('   OUT', s.name, '->', [(l.to_node.name, l.to_socket.name) for l in s.links])
    if n.bl_idname in ('ShaderNodeSubsurfaceScattering', 'ShaderNodeDisplacement', 'ShaderNodeMixShader', 'ShaderNodeTexImage'):
        for s in n.inputs:
            if s.is_linked:
                print('   IN[%s] LINKED from %s[%s]' % (s.name, s.links[0].from_node.name, s.links[0].from_socket.name))
            else:
                try:
                    print('   IN[%s] = %s' % (s.name, tuple(round(x, 5) for x in s.default_value) if hasattr(s.default_value, '__len__') else round(float(s.default_value), 5)))
                except Exception:
                    pass

print()
print('--- Material.002 detail ---')
m = bpy.data.materials['Material.002']
for n in m.node_tree.nodes:
    print('NODE', n.bl_idname, n.name)
    for s in n.inputs:
        if s.is_linked:
            print('   IN[%s] LINKED from %s[%s]' % (s.name, s.links[0].from_node.name, s.links[0].from_socket.name))
        else:
            try:
                print('   IN[%s] = %s' % (s.name, tuple(round(x, 5) for x in s.default_value) if hasattr(s.default_value, '__len__') else round(float(s.default_value), 5)))
            except Exception:
                pass
    for s in n.outputs:
        print('   OUT', s.name, '->', [(l.to_node.name, l.to_socket.name) for l in s.links])

print()
print('--- texture presence check + uv stats ---')
import os
for img in bpy.data.images:
    base = os.path.basename(img.filepath)
    p = os.path.join('/home/friendships666/models/earth', base)
    print('IMAGE', base, 'models_exists', os.path.exists(p), 'normalized_path', os.path.normpath(bpy.path.abspath(img.filepath)))
for o in bpy.data.objects:
    if o.type == 'MESH':
        me = o.data
        uv = me.uv_layers[0].data
        us = [d.uv[0] for d in uv]
        vs = [d.uv[1] for d in uv]
        print('OBJ', o.name, 'UV range u', round(min(us), 3), round(max(us), 3), 'v', round(min(vs), 3), round(max(vs), 3),
              'n_uv', len(uv))
print('--- noise/remesh/modifier eval ---')
for o in bpy.data.objects:
    if o.type == 'MESH':
        oe = o.evaluated_get(dg)
        me = oe.data
        print('OBJ', o.name, 'eval verts', len(me.vertices), 'poly', len(me.polygons))

print('--- compositor / film ---')
print('use_nodes(comp)', getattr(sc, 'use_nodes', None), 'use_compositing', sc.render.use_compositing)
if getattr(sc, 'node_tree', None):
    for n in sc.node_tree.nodes:
        print('COMPNODE', n.bl_idname, n.name)
print('render border', sc.render.use_border, 'use_crop_to_border', sc.render.use_crop_to_border)
print('cycles other')
c = sc.cycles
for name in dir(c):
    if any(k in name.lower() for k in ('volume', 'denois', 'clamp', 'sample', 'adaptive', 'bounce', 'filter', 'seed', 'light_tree')):
        try:
            val = getattr(c, name)
            if not callable(val):
                print('  cycles.%s = %s' % (name, val))
        except Exception:
            pass
