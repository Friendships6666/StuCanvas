import bpy
import os
import sys


def v(x):
    try:
        return tuple(round(float(c), 5) for c in x)
    except Exception:
        return x


def node_input_value(sock):
    if not sock.is_linked:
        dv = sock.default_value
        try:
            return v(dv)
        except Exception:
            return repr(dv)
    return None


print('=== SCENE ===')
sc = bpy.context.scene
print('scene', sc.name, 'frame', sc.frame_current, 'range', sc.frame_start, sc.frame_end)
print('engine', sc.render.engine)
print('resolution', sc.render.resolution_x, sc.render.resolution_y, sc.render.resolution_percentage)
print('film_transparent', sc.render.film_transparent)
print('exposure', sc.view_settings.exposure, 'gamma', sc.view_settings.gamma,
      'view_transform', sc.view_settings.view_transform, 'look', sc.view_settings.look,
      'display', sc.display_settings.display_device)
print('file_format', sc.render.image_settings.file_format)
if hasattr(sc, 'cycles'):
    c = sc.cycles
    for name in ('samples', 'use_adaptive_sampling', 'adaptive_threshold', 'use_denoising', 'denoiser',
                 'denoising_input_passes', 'denoising_prefilter', 'device',
                 'max_bounces', 'diffuse_bounces', 'glossy_bounces', 'transmission_bounces',
                 'volume_bounces', 'transparent_max_bounces',
                 'volume_step_rate', 'volume_max_steps', 'volume_sampling', 'volume_preview_step_rate',
                 'use_light_tree', 'sample_clamp_direct', 'sample_clamp_indirect',
                 'blur_glossy', 'caustics_reflective', 'caustics_refractive',
                 'use_light_sampling', 'use_layer_samples', 'time_limit',
                 'seed', 'use_animated_seed', 'film_filter_type', 'filter_width', 'pixel_filter_type'):
        try:
            print('cycles.%s =' % name, getattr(c, name))
        except Exception as e:
            print('cycles.%s = <err %s>' % (name, e))
if hasattr(sc, 'eevee'):
    pass

print()
print('=== WORLD ===')
if sc.world:
    w = sc.world
    print('world', w.name, 'color', v(w.color), 'use_nodes', w.use_nodes)
    if w.use_nodes and w.node_tree:
        for n in w.node_tree.nodes:
            extra = []
            for s in n.inputs:
                if s.is_linked:
                    extra.append('%s<-linked' % s.name)
                else:
                    try:
                        extra.append('%s=%s' % (s.name, v(s.default_value)))
                    except Exception:
                        pass
            print('  WNODE', n.bl_idname, repr(n.name), repr(getattr(n, 'label', '')),
                  ' '.join(extra))
        for l in w.node_tree.links:
            print('  WLINK', l.from_node.name, l.from_socket.name, '->', l.to_node.name, l.to_socket.name)
        # also dump node properties that matter (e.g. texcoord)
        for n in w.node_tree.nodes:
            if n.bl_idname == 'ShaderNodeTexEnvironment' and getattr(n, 'image', None):
                print('  WENV image', n.image.filepath, tuple(n.image.size))

print()
print('=== OBJECTS ===')
for o in bpy.data.objects:
    info = ['OBJ', repr(o.name), o.type]
    info.append('loc=' + str(v(o.location)))
    info.append('rot_mode=' + o.rotation_mode)
    info.append('rot_euler=' + str(v(o.rotation_euler)))
    info.append('scale=' + str(v(o.scale)))
    info.append('dims=' + str(v(o.dimensions)))
    info.append('parent=' + (o.parent.name if o.parent else 'None'))
    info.append('hide_render=' + str(o.hide_render))
    if o.animation_data:
        ad = o.animation_data
        info.append('anim_action=' + (ad.action.name if ad.action else 'None'))
    if o.type == 'MESH':
        me = o.data
        info.append('verts=%d polys=%d uvs=%s' % (len(me.vertices), len(me.polygons), [uv.name for uv in me.uv_layers]))
        info.append('mats=' + str([m.name if m else None for m in me.materials]))
        info.append('mods=' + str([(m.name, m.type) for m in o.modifiers]))
        # bounding sphere radius in local space
        try:
            zs = [vt.co for vt in me.vertices]
            rmax = max((c.x * c.x + c.y * c.y + c.z * c.z) ** 0.5 for c in zs) if zs else 0.0
            cmin = [min(c[i] for c in zs) for i in range(3)] if zs else None
            cmax = [max(c[i] for c in zs) for i in range(3)] if zs else None
            info.append('local_rmax=%.4f' % rmax)
            info.append('local_bbox=%s..%s' % (v(cmin), v(cmax)))
        except Exception:
            pass
    if o.type == 'VOLUME':
        info.append('mats=' + str([m.name if m else None for m in o.data.materials]))
        info.append('filepath=' + str(getattr(o.data, 'filepath', '')))
    if o.type == 'LIGHT':
        ld = o.data
        info.append('light_type=%s energy=%s color=%s' % (ld.type, ld.energy, v(ld.color)))
        for attr in ('angle', 'size', 'size_y', 'shape'):
            if hasattr(ld, attr):
                info.append('%s=%s' % (attr, getattr(ld, attr)))
    if o.type == 'CAMERA':
        cd = o.data
        info.append('cam_type=%s lens=%s sensor=%s/%s angle=%s clip=%s/%s dof=%s' % (
            cd.type, cd.lens, cd.sensor_width, cd.sensor_height, round(cd.angle, 5),
            cd.clip_start, cd.clip_end, cd.dof.use_dof))
        if cd.dof.use_dof:
            info.append('fstop=%s focus_dist=%s' % (cd.dof.aperture_fstop, cd.dof.focus_distance))
    print(' '.join(info))

print()
print('=== ANIMATION / ACTIONS ===')
for act in bpy.data.actions:
    print('ACTION', act.name)
    try:
        fcs = list(act.fcurves)
    except Exception:
        fcs = []
        for layer in getattr(act, 'layers', []):
            for strip in getattr(layer, 'strips', []):
                for bag in getattr(strip, 'channelbags', []):
                    for fc in bag.fcurves:
                        fcs.append(fc)
    for fc in fcs:
        kps = [(round(k.co[0], 3), round(k.co[1], 5)) for k in fc.keyframe_points]
        print('  FCURVE', fc.data_path, fc.array_index, 'kps=', kps[:20])

print()
print('=== MATERIALS ===')
for m in bpy.data.materials:
    print('MAT', repr(m.name), 'use_nodes', m.use_nodes, 'blend_method', getattr(m, 'blend_method', None),
          'surface_render_method', getattr(m, 'surface_render_method', None),
          'users', m.users)
    if m.use_nodes and m.node_tree:
        for n in m.node_tree.nodes:
            line = ['  NODE', n.bl_idname, repr(n.name), 'label=' + repr(getattr(n, 'label', ''))]
            for attr in ('operation', 'blend_type', 'data_type', 'mode', 'interpolation', 'extension',
                         'projection', 'distribution', 'subsurface_method', 'feature', 'noise_dimensions',
                         'convert_from', 'convert_to', 'uv_map', 'space', 'vector_type', 'clamp_factor',
                         'clamp_result', 'weight', 'fac'):
                if hasattr(n, attr):
                    try:
                        val = getattr(n, attr)
                        if isinstance(val, (int, float, str, bool)):
                            line.append('%s=%s' % (attr, val))
                    except Exception:
                        pass
            if hasattr(n, 'image') and n.image:
                line.append('image=%r' % n.image.filepath)
                img = n.image
                line.append('img_size=%s' % (tuple(img.size),))
                line.append('img_colorspace=%s' % img.colorspace_settings.name)
                line.append('img_alpha_mode=%s' % img.alpha_mode)
            if hasattr(n, 'color_ramp') and n.color_ramp:
                cr = n.color_ramp
                line.append('ramp_interp=%s' % cr.interpolation)
                line.append('ramp_n=%d' % len(cr.elements))
                for e in cr.elements:
                    line.append('ramp[%.4f]=%s' % (e.position, v(e.color)))
            print(' '.join(line))
            for s in n.inputs:
                if s.is_linked:
                    print('    IN', s.name, '<- linked')
                else:
                    try:
                        print('    IN', s.name, '=', v(s.default_value))
                    except Exception:
                        pass
            for s in n.outputs:
                if hasattr(s, 'default_value'):
                    try:
                        print('    OUT', s.name, '=', v(s.default_value))
                    except Exception:
                        pass
        for l in m.node_tree.links:
            print('  MLINK', l.from_node.name, '[%s]' % l.from_socket.name,
                  '->', l.to_node.name, '[%s]' % l.to_socket.name)
        # identify the surface / volume output connections explicitly
    else:
        print('  (no nodes) diffuse_color', v(m.diffuse_color), 'metallic', m.metallic,
              'roughness', m.roughness)

print()
print('=== NODE GROUPS ===')
for g in bpy.data.node_groups:
    print('GROUP', g.name, g.bl_idname, 'nodes', len(g.nodes))
    for n in g.nodes:
        print('  GNODE', n.bl_idname, repr(n.name))
    for l in g.links:
        print('  GLINK', l.from_node.name, l.from_socket.name, '->', l.to_node.name, l.to_socket.name)

print()
print('=== IMAGES ===')
for img in bpy.data.images:
    print('IMAGE', repr(img.name), repr(img.filepath), tuple(img.size), 'colorspace=',
          img.colorspace_settings.name, 'alpha_mode=', img.alpha_mode, 'source=', img.source)

print()
print('=== LIGHTS ===')
for l in bpy.data.lights:
    extra = {}
    for attr in ('type', 'energy', 'color', 'angle', 'shape', 'size', 'size_y', 'shadow_soft_size'):
        if hasattr(l, attr):
            try:
                val = getattr(l, attr)
                extra[attr] = v(val) if attr == 'color' else val
            except Exception:
                pass
    print('LIGHT', repr(l.name), extra)

print()
print('=== COLLECTIONS ===')
for col in bpy.data.collections:
    print('COLL', repr(col.name), [o.name for o in col.objects], 'hide_render=', col.hide_render)
print('scene collection objects:', [o.name for o in sc.collection.all_objects])

print()
print('=== DONE ===')
