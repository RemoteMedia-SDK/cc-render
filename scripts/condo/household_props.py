"""Author detailed loose household props for the condo: the desk set, food, dishware, cutlery
and cookware. Each prop is its own GLB with colliders, grasp zones and a home in the condo.
Geometry and declared affordances only; no avatar motion, poses or object animation.

    blender --background --python-exit-code 1 --python scripts/condo/household_props.py -- OUTPUT_DIR

Writes scenes/toronto_condo/interaction-authoring/household/{<id>.glb, props.json,
household-props.blend} and inspection renders into OUTPUT_DIR (a new directory).
`household_scene.py` places the manifest into scene packages.
"""
import hashlib
import json
import math
import os
from pathlib import Path
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

sys.path.insert(0, str(Path(__file__).parent))
from tabletop_props import box as bevelled_box, material
from scene_export import export_selection

SCENE = Path(__file__).resolve().parents[2] / 'scenes/toronto_condo'
OUT = SCENE / 'interaction-authoring/household'
SOURCE = 'Original procedural condo household prop'
TAU = math.tau


# ---------------------------------------------------------------- materials

def surface(name, colour, roughness, metallic=0., alpha=None):
    result = material(name, colour, roughness)
    shader = result.node_tree.nodes['Principled BSDF']
    shader.inputs['Metallic'].default_value = metallic
    if alpha is not None:
        shader.inputs['Alpha'].default_value = alpha
        try:
            result.surface_render_method = 'BLENDED'
        except AttributeError:
            result.blend_method = 'BLEND'
    return result


def palette():
    rows = {
        'paper': ((.80, .76, .66), .9), 'linen_charcoal': ((.035, .037, .04), .85),
        'label_cream': ((.74, .69, .57), .8), 'ink': ((.02, .02, .025), .6),
        'ribbon': ((.45, .05, .04), .6), 'elastic': ((.01, .01, .012), .7),
        'wire': ((.6, .6, .62), .3, .9), 'chrome': ((.8, .8, .82), .15, 1.),
        'steel': ((.62, .62, .64), .32, 1.), 'brushed': ((.55, .55, .56), .4, 1.),
        'pen_navy': ((.02, .035, .09), .25), 'rubber': ((.02, .02, .022), .8),
        'glaze_cream': ((.78, .72, .60), .22), 'clay': ((.42, .22, .13), .85),
        'glaze_teal': ((.03, .17, .18), .3), 'glaze_white': ((.86, .85, .82), .18),
        'glaze_navy': ((.02, .04, .12), .25), 'glaze_sage': ((.24, .32, .25), .55),
        'glaze_ochre': ((.55, .33, .08), .3), 'coffee': ((.035, .012, .004), .2),
        'crema': ((.25, .12, .05), .4), 'cork': ((.42, .27, .14), .9),
        'walnut': ((.17, .08, .04), .55), 'walnut_dark': ((.06, .03, .015), .6),
        'beech': ((.55, .36, .18), .6), 'bamboo': ((.58, .42, .22), .55),
        'pom': ((.012, .012, .014), .45), 'nonstick': ((.03, .03, .032), .5),
        'enamel_black': ((.015, .015, .017), .35), 'glass': ((.75, .82, .85), .05, 0., .42),
        'glass_lid': ((.70, .78, .80), .05, 0., .32), 'nylon': ((.015, .015, .015), .6),
        'apple_red': ((.42, .03, .02), .35), 'apple_green': ((.33, .45, .06), .4),
        'apple_blush': ((.55, .12, .03), .35), 'orange': ((.80, .26, .01), .55),
        'stem': ((.12, .07, .03), .8), 'leaf': ((.06, .2, .03), .5),
        'lettuce': ((.30, .52, .10), .6), 'lettuce_dark': ((.10, .30, .05), .55),
        'pepper_red': ((.55, .02, .01), .2), 'pepper_yellow': ((.85, .55, .02), .2),
        'pepper_stem': ((.10, .22, .04), .6), 'carton_white': ((.85, .85, .83), .6),
        'milk_blue': ((.04, .18, .55), .5), 'juice_orange': ((.85, .38, .02), .25),
        'cap_green': ((.05, .35, .08), .45), 'pulp': ((.55, .52, .47), .95),
        'yogurt_white': ((.88, .88, .86), .5), 'foil': ((.75, .75, .78), .25, 1.),
        'strawberry': ((.75, .12, .25), .5), 'blueberry': ((.20, .08, .40), .5),
        'peach': ((.90, .45, .18), .5), 'vanilla': ((.85, .75, .45), .5),
        'butter': ((.92, .78, .30), .45), 'cheese': ((.85, .60, .12), .55),
        'rind': ((.55, .32, .06), .7), 'curry': ((.55, .28, .04), .7),
        'rice': ((.85, .82, .72), .8), 'lid_blue': ((.05, .25, .55), .45),
        'jam': ((.25, .01, .03), .15), 'lid_red': ((.55, .03, .03), .35, .6),
        'can_red': ((.60, .03, .03), .3, .6), 'can_teal': ((.02, .35, .33), .3, .6),
        'aluminium': ((.75, .75, .76), .25, 1.), 'gelato': ((.78, .70, .55), .45),
        'cocoa': ((.18, .08, .04), .5), 'peas_green': ((.08, .40, .10), .45),
        'cereal_yellow': ((.85, .62, .10), .5), 'cereal_red': ((.60, .08, .05), .5),
        'tin_black': ((.02, .02, .022), .55, .5), 'copper': ((.65, .30, .15), .3, 1.),
    }
    return {k: surface('Household '+k, *v) for k, v in rows.items()}


# ---------------------------------------------------------------- assemblies

def rt(v):
    """Blender (Z up) to runtime (Y up, Z south) coordinates."""
    return [round(float(v[0]), 5), round(float(v[2]), 5), round(float(-v[1]), 5)]


def world_blender(p):
    """Runtime world point to Blender."""
    return Vector((p[0], -p[2], p[1]))


class Prop:
    """One loose prop: origin at the centre of its resting base (runtime y = 0)."""

    def __init__(self, pid, label, mass, home, family, area, yaw=0., container=None):
        self.id, self.label, self.mass = pid, label, mass
        self.home, self.family, self.area, self.yaw = list(home), family, area, yaw
        self.container = container
        self.collection = bpy.data.collections.new(pid)
        bpy.context.scene.collection.children.link(self.collection)
        self.pivot = bpy.data.objects.new(pid, None)
        self.collection.objects.link(self.pivot)
        self.colliders, self.zones, self.grasp = [], [], None
        self.affords = []

    def adopt(self, obj, name=None):
        if name:
            obj.name = name
            if obj.data is not None:
                obj.data.name = name
        for old in list(obj.users_collection):
            old.objects.unlink(obj)
        self.collection.objects.link(obj)
        obj.parent = self.pivot
        obj['source'] = SOURCE
        return obj

    def box_collider(self, centre, size):
        self.colliders.append({'position': rt(centre), 'half_extents':
            [round(size[0]/2, 5), round(size[2]/2, 5), round(size[1]/2, 5)], 'cylinder': False})

    def cylinder_collider(self, centre_z, radius, height, x=0., y=0.):
        self.colliders.append({'position': rt((x, y, centre_z)),
            'half_extents': [round(radius, 5), round(height/2, 5), round(radius, 5)], 'cylinder': True})

    def zone(self, **zone):
        for key in ('center', 'a', 'b', 'half_extents'):
            if key in zone:
                zone[key] = [round(float(v), 5) for v in zone[key]]
        self.zones.append(zone)
        return zone


def finish_mesh(obj, mat, smooth=True):
    obj.data.materials.clear()
    if isinstance(mat, (list, tuple)):
        for m in mat:
            obj.data.materials.append(m)
    else:
        obj.data.materials.append(mat)
    for polygon in obj.data.polygons:
        polygon.use_smooth = smooth
    return obj


def mesh_object(name, vertices, faces):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.validate()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    bm.to_mesh(mesh)
    bm.free()
    return obj


def lathe(prop, name, profile, mat, segments=48, split=None, location=(0, 0, 0)):
    """Revolve (radius, height) around Z. `split` (profile index, material) pairs switch the
    material of every band from that profile segment on."""
    vertices, rings, faces, bands = [], [], [], []
    for radius, height in profile:
        ring = []
        for j in range(segments if radius else 1):
            angle = j * TAU / segments
            ring.append(len(vertices))
            vertices.append((radius*math.cos(angle), radius*math.sin(angle), height))
        rings.append(ring)
    for band, (lower, upper) in enumerate(zip(rings, rings[1:])):
        for j in range(segments):
            k = (j + 1) % segments
            if len(lower) == 1 and len(upper) == 1:
                continue
            if len(lower) == 1:
                faces.append((lower[0], upper[k], upper[j]))
            elif len(upper) == 1:
                faces.append((lower[j], lower[k], upper[0]))
            else:
                faces.append((lower[j], lower[k], upper[k], upper[j]))
            bands.append(band)
    obj = mesh_object(name, vertices, faces)
    mats = [mat] + [m for _, m in (split or [])]
    finish_mesh(obj, mats)
    if split:
        for polygon, band in zip(obj.data.polygons, bands):
            index = 0
            for n, (start, _) in enumerate(split):
                if band >= start:
                    index = n + 1
            polygon.material_index = index
    obj.location = location
    return prop.adopt(obj, name)


def block(prop, name, centre, size, mat, bevel=.0015):
    obj = bevelled_box(name, centre, size, mat, prop.collection)
    if bevel != .0015:
        obj.modifiers['Soft manufactured edge'].width = min(bevel, min(size)/2.2)
    return prop.adopt(obj, name)


def rounded_slab(prop, name, sx, sy, height, radius, mat, z0=0., centre=(0, 0), segments=8,
                 bevel=.002, hole=None):
    """A rounded rectangle extruded upward from z0. `hole` = inset (ring instead of slab)."""
    def outline(w, h, r):
        points = []
        for cx, cy, start in ((w/2-r, h/2-r, 0), (-w/2+r, h/2-r, .25), (-w/2+r, -h/2+r, .5), (w/2-r, -h/2+r, .75)):
            for i in range(segments+1):
                a = (start + i/segments/4) * TAU
                points.append((centre[0]+cx+r*math.cos(a), centre[1]+cy+r*math.sin(a)))
        return points
    bm = bmesh.new()
    outer = [bm.verts.new((x, y, z0)) for x, y in outline(sx, sy, radius)]
    if hole is None:
        face = bm.faces.new(outer)
        geom = bmesh.ops.extrude_face_region(bm, geom=[face])['geom']
        bmesh.ops.translate(bm, vec=(0, 0, height), verts=[v for v in geom if isinstance(v, bmesh.types.BMVert)])
    else:
        inner = [bm.verts.new((x, y, z0)) for x, y in outline(sx-2*hole, sy-2*hole, max(radius-hole, .002))]
        n = len(outer)
        faces = [bm.faces.new((outer[i], outer[(i+1) % n], inner[(i+1) % n], inner[i])) for i in range(n)]
        geom = bmesh.ops.extrude_face_region(bm, geom=faces)['geom']
        bmesh.ops.translate(bm, vec=(0, 0, height), verts=[v for v in geom if isinstance(v, bmesh.types.BMVert)])
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    finish_mesh(obj, mat, smooth=False)
    if bevel:
        mod = obj.modifiers.new('Soft edge', 'BEVEL')
        mod.width, mod.segments, mod.limit_method = min(bevel, height/2.5), 2, 'ANGLE'
        obj.modifiers.new('Face normals', 'WEIGHTED_NORMAL')
    return prop.adopt(obj, name)


def cylinder(prop, name, centre, radius, depth, mat, axis='Z', vertices=32, bevel=0.):
    rotation = {'Z': (0, 0, 0), 'X': (0, math.pi/2, 0), 'Y': (math.pi/2, 0, 0)}[axis]
    bpy.ops.mesh.primitive_cylinder_add(vertices=vertices, radius=radius, depth=depth,
                                        location=centre, rotation=rotation)
    obj = bpy.context.object
    finish_mesh(obj, mat, smooth=False)
    if bevel:
        mod = obj.modifiers.new('Soft edge', 'BEVEL')
        mod.width, mod.segments, mod.limit_method = bevel, 2, 'ANGLE'
        obj.modifiers.new('Face normals', 'WEIGHTED_NORMAL')
    return prop.adopt(obj, name)


def ellipsoid(prop, name, centre, radii, mat, segments=24, rings=16, rotation=(0, 0, 0)):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=segments, ring_count=rings, radius=1,
                                         location=centre, rotation=rotation)
    obj = bpy.context.object
    obj.scale = radii
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    finish_mesh(obj, mat)
    return prop.adopt(obj, name)


def torus(prop, name, centre, major, minor, mat, rotation=(0, 0, 0), segments=24):
    bpy.ops.mesh.primitive_torus_add(major_segments=segments, minor_segments=8,
        major_radius=major, minor_radius=minor, location=centre, rotation=rotation)
    obj = bpy.context.object
    finish_mesh(obj, mat)
    return prop.adopt(obj, name)


def tube(prop, name, points, radius, mat, flatten=1., resolution=4, bezier=True):
    curve = bpy.data.curves.new(name, 'CURVE')
    curve.dimensions = '3D'
    curve.bevel_depth, curve.bevel_resolution = radius, resolution
    curve.use_fill_caps = True
    if bezier:
        spline = curve.splines.new('BEZIER')
        spline.bezier_points.add(len(points)-1)
        for point, co in zip(spline.bezier_points, points):
            point.co = co
            point.handle_left_type = point.handle_right_type = 'AUTO'
    else:
        spline = curve.splines.new('POLY')
        spline.points.add(len(points)-1)
        for point, co in zip(spline.points, points):
            point.co = (*co, 1)
    obj = bpy.data.objects.new(name, curve)
    bpy.context.scene.collection.objects.link(obj)
    obj.data.materials.append(mat)
    convert(obj)
    if flatten != 1.:
        obj.data.transform(Matrix.Diagonal((1, flatten, 1, 1)))
    finish_mesh(obj, mat)
    return prop.adopt(obj, name)


def convert(obj):
    bpy.ops.object.select_all(action='DESELECT')
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.convert(target='MESH')
    return obj


def label(prop, name, text, size, location, rotation, mat, extrude=0.):
    curve = bpy.data.curves.new(name, 'FONT')
    curve.body, curve.align_x, curve.align_y, curve.size = text, 'CENTER', 'CENTER', size
    curve.extrude = extrude
    obj = bpy.data.objects.new(name, curve)
    bpy.context.scene.collection.objects.link(obj)
    obj.location, obj.rotation_euler = location, rotation
    curve.materials.append(mat)
    convert(obj)
    return prop.adopt(obj, name)


def outline_plate(prop, name, outline, thickness, mat, z=0.):
    """Flat polygon (Blender XY outline) extruded by thickness, bottom at z."""
    bm = bmesh.new()
    face = bm.faces.new([bm.verts.new((x, y, z)) for x, y in outline])
    geom = bmesh.ops.extrude_face_region(bm, geom=[face])['geom']
    bmesh.ops.translate(bm, vec=(0, 0, thickness), verts=[v for v in geom if isinstance(v, bmesh.types.BMVert)])
    bmesh.ops.recalc_face_normals(bm, faces=list(bm.faces))
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    finish_mesh(obj, mat, smooth=False)
    mod = obj.modifiers.new('Soft edge', 'BEVEL')
    mod.width, mod.segments, mod.limit_method = min(.0006, thickness/3), 1, 'ANGLE'
    return prop.adopt(obj, name)


def displace(obj, strength, size, seed=0):
    texture = bpy.data.textures.new(obj.name+' surface', 'CLOUDS')
    texture.noise_scale = size
    mod = obj.modifiers.new('Natural surface', 'DISPLACE')
    mod.texture, mod.strength, mod.mid_level = texture, strength, .5
    mod.texture_coords = 'LOCAL'
    obj.modifiers.new('Natural smoothing', 'SMOOTH').factor = .4
    return obj


# ---------------------------------------------------------------- shared zones

def upright_body(prop, radius, height, power=True, upright=True):
    zone = prop.zone(id='body', type='segment', a=[0, height*.3, 0], b=[0, height*.72, 0],
                     radius=radius, grip='power' if power else 'pinch')
    if upright:
        zone['upright'] = True
    prop.grasp = [0, round(height*.5, 4), 0]


def flat_edges(prop, half_x, half_z, y, grip='pinch'):
    """Four edges for edge or two-handed lifts: edge_px/edge_nx run along runtime z at
    x = +-half_x, edge_pz/edge_nz run along x at z = +-half_z."""
    for name, x in (('edge_px', half_x), ('edge_nx', -half_x)):
        prop.zone(id=name, type='segment', a=[x, y, -half_z*.7], b=[x, y, half_z*.7], radius=.015, grip=grip)
    for name, z in (('edge_pz', half_z), ('edge_nz', -half_z)):
        prop.zone(id=name, type='segment', a=[-half_x*.7, y, z], b=[half_x*.7, y, z], radius=.015, grip=grip)


# ---------------------------------------------------------------- desk

def notebook(p, home):
    prop = Prop('desk_notebook', 'Spiral desk notebook', .26, home, 'lift_flat', 'desk')
    w, d = .22, .28                                     # x across, y along the long edge
    block(prop, 'notebook_back_cover', (0, 0, .00075), (w, d, .0015), p['linen_charcoal'], .0006)
    block(prop, 'notebook_pages', (.003, 0, .0090), (w-.012, d-.008, .0150), p['paper'], .0008)
    block(prop, 'notebook_front_cover', (0, 0, .01725), (w, d, .0015), p['linen_charcoal'], .0006)
    for i in range(27):                                 # wire spiral along the binding edge
        y = -d/2 + .012 + i * (d - .024) / 26
        torus(prop, f'notebook_coil_{i:02d}', (-w/2+.003, y, .009), .0072, .0006, p['wire'],
              rotation=(math.pi/2, 0, 0), segments=16)
    block(prop, 'notebook_elastic', (w/2-.022, 0, .0182), (.0055, d+.002, .0006), p['elastic'], .0002)
    for y in (d/2+.0003, -d/2-.0003):
        block(prop, f'notebook_elastic_end_{y:+.3f}', (w/2-.022, y, .009), (.0055, .0006, .0186),
              p['elastic'], .0002)
    block(prop, 'notebook_ribbon', (.05, -d/2-.016, .0084), (.0055, .034, .0004), p['ribbon'], .0001)
    block(prop, 'notebook_label', (.004, .055, .01815), (.10, .036, .0003), p['label_cream'], .0001)
    label(prop, 'notebook_label_text', 'FIELD NOTES', .0095, (.004, .055, .0184), (0, 0, -math.pi/2),
          p['ink'])
    prop.box_collider((0, 0, .009), (w, d, .018))
    prop.zone(id='cover', type='support', center=[0, .018, 0], half_extents=[.10, .012, .13])
    prop.zone(id='body', type='box', center=[0, .009, 0], half_extents=[w/2, .009, d/2], grip='palm_top')
    flat_edges(prop, w/2, d/2, .009)
    prop.grasp = [0, .009, 0]
    return prop


def pen(p, home, yaw):
    prop = Prop('desk_pen', 'Click ballpoint pen', .012, home, 'lift_small', 'desk', yaw)
    r = .0045
    sections = [  # (profile in local height from the tip, material)
        ([(0, 0), (.0007, .0003), (.0010, .0035), (0, .0035)], 'chrome'),
        ([(0, .0035), (.0016, .0035), (.0040, .018), (.0042, .021), (0, .021)], 'pen_navy'),
        ([(0, .021), (.0043, .021), (r, .023), (r, .055), (.0043, .057), (0, .057)], 'rubber'),
        ([(0, .057), (.0042, .057), (.0042, .148), (0, .148)], 'pen_navy'),
        ([(0, .148), (.0043, .148), (.0043, .153), (0, .153)], 'chrome'),
        ([(0, .153), (.0030, .153), (.0028, .163), (.0018, .165), (0, .165)], 'pen_navy'),
    ]
    for n, (profile, mat) in enumerate(sections):
        obj = lathe(prop, f'pen_section_{n}', profile, p[mat], 24)
        obj.rotation_euler = (0, math.pi/2, 0)          # local height runs along +X
        obj.location = (-.0825, 0, r)
    for i in range(5):                                  # grip rings
        torus(prop, f'pen_grip_ring_{i}', (-.0825+.026+i*.0065, 0, r), r, .00045, p['rubber'],
              rotation=(0, math.pi/2, 0), segments=24)
    tube(prop, 'pen_clip', [(.030, 0, r+.0050), (.052, 0, r+.0052), (.070, 0, r+.0050), (.0735, 0, r+.0035),
                            (.0745, 0, r+.0010)], .0011, p['chrome'], flatten=1.8)
    ellipsoid(prop, 'pen_clip_bead', (.030, 0, r+.0047), (.0016, .0014, .0012), p['chrome'], 12, 8)
    label(prop, 'pen_barrel_print', 'GLIDE', .0035, (.010, -.0042, r), (math.pi/2, 0, 0), p['label_cream'])
    prop.box_collider((0, 0, r), (.165, .009, .009))
    prop.zone(id='barrel', type='segment', a=[-.055, r, 0], b=[.035, r, 0], radius=r, grip='pinch')
    prop.zone(id='tip', type='working_point', center=[-.0825, r, 0])
    prop.grasp = [-.03, r, 0]
    return prop


def mug(p, pid, label_text, home, yaw, area, glaze, inner, coffee=True, container=None):
    prop = Prop(pid, label_text, .32 if coffee else .28, home, 'lift_mug', area, yaw, container)
    profile = [(0, 0), (.036, 0), (.040, .003), (.043, .008), (.0445, .030), (.045, .095),
               (.0448, .100), (.0435, .1015), (.0415, .1005), (.040, .096), (.0395, .012),
               (.034, .009), (0, .009)]
    lathe(prop, pid+'_body', profile, p[glaze], 64, split=[(9, p[inner])])
    lathe(prop, pid+'_raw_foot', [(.0367, -.0001), (.0405, .0028), (.0434, .0078), (.0449, .016)],
          p['clay'], 64)
    tube(prop, pid+'_handle', [(.0405, 0, .083), (.066, 0, .089), (.080, 0, .067), (.077, 0, .038),
                               (.061, 0, .025), (.041, 0, .027)], .0056, p[glaze], flatten=.75)
    if coffee:
        lathe(prop, pid+'_coffee', [(0, .0805), (.0398, .0805), (.0398, .082), (0, .082)], p['coffee'], 48)
        torus(prop, pid+'_crema', (0, 0, .0821), .034, .0012, p['crema'], segments=40)
    prop.cylinder_collider(.05075, .045, .1015)
    prop.box_collider((.062, 0, .057), (.036, .012, .068))
    handle = prop.zone(id='handle', type='segment', a=[.074, .042, 0], b=[.074, .074, 0],
                       radius=.012, grip='power', palm=[-1, 0, 0])
    if coffee:
        handle['upright'] = True
    body = prop.zone(id='body', type='segment', a=[0, .03, 0], b=[0, .075, 0], radius=.045, grip='power')
    if coffee:
        body['upright'] = True
    prop.zone(id='rim', type='working_point', center=[-.045, .1, 0])
    prop.grasp = [.074, .058, 0]
    return prop


def coaster(p, home):
    prop = Prop('desk_coaster', 'Cork coaster', .015, home, 'lift_flat', 'desk')
    lathe(prop, 'coaster_disc', [(0, 0), (.049, 0), (.050, .001), (.050, .004), (.049, .005), (0, .005)],
          p['cork'], 48)
    prop.cylinder_collider(.0025, .05, .005)
    prop.zone(id='top', type='support', center=[0, .005, 0], half_extents=[.035, .015, .035])
    prop.zone(id='edge', type='point', center=[.05, .0025, 0], radius=.01, grip='pinch')
    prop.grasp = [.05, .0025, 0]
    return prop


# ---------------------------------------------------------------- island and hob

def cutting_board(p, home):
    prop = Prop('cutting_board', 'Walnut cutting board', 1.1, home, 'lift_flat', 'island')
    sx, sy, h = .28, .40, .025
    rounded_slab(prop, 'board_slab', sx, sy, h, .025, p['walnut'])
    rounded_slab(prop, 'board_juice_groove', sx-.036, sy-.036, .0016, .02, p['walnut_dark'],
                 z0=h-.0015, hole=.006, bevel=0)
    for y in (-sy/2+.03,):                                  # hanging hole, dark inset both faces
        cylinder(prop, 'board_hang_hole', (0, y, h/2), .011, h+.0004, p['walnut_dark'], vertices=24)
    prop.box_collider((0, 0, h/2), (sx, sy, h))
    prop.zone(id='surface', type='support', center=[0, h, 0], half_extents=[.12, .02, .17])
    flat_edges(prop, sx/2, sy/2, h/2, grip='pinch')
    prop.grasp = [sx/2, h/2, 0]
    return prop


def chef_knife(p, home, yaw):
    prop = Prop('chef_knife', 'Chef knife', .18, home, 'lift_small', 'island', yaw)
    zc = .009
    blade = [(-.165, -.004), (-.14, .006), (-.09, .015), (-.02, .019), (.04, .019), (.04, -.022),
             (.0, -.022), (-.06, -.019), (-.12, -.012)]
    outline_plate(prop, 'knife_blade', blade, .002, p['steel'], z=zc-.001)
    block(prop, 'knife_bolster', (.047, -.0015, zc), (.014, .040, .012), p['steel'], .002)
    handle = cylinder(prop, 'knife_handle', (.115, -.0015, zc), .0105, .125, p['pom'], axis='X', vertices=24,
                      bevel=.004)
    handle.scale = (.82, 1.15, 1)          # local X is world -Z after the X-axis turn
    for x in (.075, .113, .151):
        cylinder(prop, f'knife_rivet_{x:.3f}', (x, -.0015, zc+.0087), .0028, .0008, p['steel'], vertices=16)
    prop.box_collider((-.06, 0, zc), (.21, .044, .006))
    prop.box_collider((.11, -.0015, zc), (.13, .024, .018))
    prop.zone(id='handle', type='segment', a=[.065, zc, .0015], b=[.165, zc, .0015], radius=.011,
              grip='power', palm=[0, -1, 0])
    prop.zone(id='tip', type='working_point', center=[-.165, zc, .004])
    prop.grasp = [.115, zc, .0015]
    return prop


def fruit_bowl(p, home):
    prop = Prop('fruit_bowl', 'Stoneware fruit bowl', .6, home, 'lift_vase', 'island')
    profile = [(0, 0), (.05, 0), (.052, .004), (.048, .008), (.075, .02), (.11, .055), (.128, .08),
               (.130, .085), (.126, .0865), (.122, .081), (.105, .057), (.07, .023), (.04, .013), (0, .012)]
    lathe(prop, 'bowl_body', profile, p['glaze_teal'], 72, split=[(8, p['glaze_cream'])])
    prop.cylinder_collider(.006, .07, .012)
    for x, y, sx, sy in ((.118, 0, .012, .16), (-.118, 0, .012, .16), (0, .118, .16, .012), (0, -.118, .16, .012)):
        prop.box_collider((x, y, .0485), (sx, sy, .073))
    prop.zone(id='basin', type='support', center=[0, .012, 0], half_extents=[.06, .08, .06])
    for name, (x, z) in (('rim_px', (.128, 0)), ('rim_nx', (-.128, 0)), ('rim_pz', (0, .128)), ('rim_nz', (0, -.128))):
        prop.zone(id=name, type='point', center=[x, .08, z], radius=.02, grip='pinch')
    prop.grasp = [.128, .08, 0]
    return prop


def apple(p, pid, home, skin, container=None, area='island'):
    prop = Prop(pid, 'Apple', .18, home, 'lift_vase', area, container=container)
    body = ellipsoid(prop, pid+'_skin', (0, 0, .034), (.038, .038, .034), p[skin], 32, 20)
    for v in body.data.vertices:                         # stem and calyx dimples
        rxy = math.hypot(v.co.x, v.co.y)
        dip = .010 * math.exp(-(rxy/.011)**2)
        v.co.z += -dip if v.co.z > .034 else dip * .6
    tube(prop, pid+'_stem', [(0, 0, .058), (.002, 0, .068), (.005, .001, .075)], .0012, p['stem'])
    leaf = ellipsoid(prop, pid+'_leaf', (.012, .003, .072), (.013, .0055, .0009), p['leaf'], 12, 6,
                     rotation=(.3, -.5, .4))
    prop.cylinder_collider(.034, .036, .068)
    prop.zone(id='body', type='point', center=[0, .034, 0], radius=.038, grip='power')
    prop.grasp = [0, .034, 0]
    return prop


def orange(p, pid, home, container=None):
    prop = Prop(pid, 'Orange', .2, home, 'lift_vase', 'island', container=container)
    peel = ellipsoid(prop, pid+'_peel', (0, 0, .035), (.037, .037, .035), p['orange'], 40, 24)
    displace(peel, .0009, .004)
    ellipsoid(prop, pid+'_button', (0, 0, .0698), (.004, .004, .0012), p['pepper_stem'], 12, 6)
    prop.cylinder_collider(.035, .036, .070)
    prop.zone(id='body', type='point', center=[0, .035, 0], radius=.037, grip='power')
    prop.grasp = [0, .035, 0]
    return prop


def pot_walls(prop, radius, z0, z1, thickness=.006):
    span = radius * .72
    for x, y, sx, sy in ((radius, 0, thickness, 2*span), (-radius, 0, thickness, 2*span),
                         (0, radius, 2*span, thickness), (0, -radius, 2*span, thickness)):
        prop.box_collider((x, y, (z0+z1)/2), (sx, sy, z1-z0))


def saucepan(p, home, yaw):
    prop = Prop('saucepan', 'Steel saucepan', 1.0, home, 'lift_pan', 'hob', yaw)
    profile = [(0, 0), (.078, 0), (.083, .003), (.085, .008), (.085, .095), (.088, .099), (.088, .101),
               (.084, .101), (.081, .097), (.081, .007), (.076, .004), (0, .004)]
    lathe(prop, 'saucepan_body', profile, p['brushed'], 64, split=[(8, p['steel'])])
    lathe(prop, 'saucepan_capsule', [(0, -.0003), (.074, -.0003), (.076, .0015), (.0762, .003)],
          p['chrome'], 64)
    tube(prop, 'saucepan_handle', [(.084, 0, .086), (.12, 0, .092), (.20, 0, .102), (.27, 0, .108)],
         .0085, p['steel'], flatten=.62)
    block(prop, 'saucepan_handle_plate', (.090, 0, .080), (.010, .032, .036), p['steel'], .003)
    for z in (.071, .089):
        cylinder(prop, f'saucepan_rivet_{z:.3f}', (.0858, 0, z), .0035, .002, p['chrome'], axis='X', vertices=16)
    torus(prop, 'saucepan_hang_loop', (.262, 0, .1075), .010, .0025, p['steel'], segments=20)
    prop.cylinder_collider(.002, .085, .004)
    pot_walls(prop, .083, .004, .101)
    prop.box_collider((.18, 0, .098), (.19, .022, .016))
    prop.zone(id='handle', type='segment', a=[.13, .098, 0], b=[.26, .106, 0], radius=.012,
              grip='power', palm=[0, -1, 0], upright=True)
    prop.zone(id='basin', type='support', center=[0, .004, 0], half_extents=[.07, .09, .07])
    prop.zone(id='rim', type='support', center=[0, .101, 0], half_extents=[.07, .012, .07])
    prop.grasp = [.2, .102, 0]
    prop.affords.append({'action': 'cover', 'with': 'saucepan_lid', 'zone': 'rim'})
    return prop


def saucepan_lid(p, home, yaw):
    prop = Prop('saucepan_lid', 'Glass saucepan lid', .35, home, 'lift_small', 'hob', yaw)
    lathe(prop, 'lid_rim', [(0, .004), (.088, .004), (.091, .0045), (.0915, .008), (.088, .0095),
                            (.084, .0098), (0, .0098)], p['steel'], 64)
    lathe(prop, 'lid_dome', [(0, .009), (.084, .009), (.07, .016), (.04, .026), (0, .029),
                             (0, .032), (.04, .0285), (.07, .0185), (.085, .0105), (0, .0105)],
          p['glass_lid'], 64)
    lathe(prop, 'lid_seat', [(0, 0), (.083, 0), (.084, .004), (0, .004)], p['steel'], 64)
    lathe(prop, 'lid_knob', [(0, .030), (.011, .030), (.0105, .044), (.017, .048), (.018, .053),
                             (.015, .057), (0, .058)], p['pom'], 32)
    prop.cylinder_collider(.015, .091, .03)
    prop.cylinder_collider(.044, .016, .028)
    prop.zone(id='knob', type='segment', a=[0, .046, 0], b=[0, .056, 0], radius=.017, grip='pinch')
    prop.grasp = [0, .051, 0]
    return prop


def frying_pan(p, home, yaw):
    prop = Prop('frying_pan', 'Nonstick frying pan', .9, home, 'lift_pan', 'hob', yaw)
    profile = [(0, 0), (.105, 0), (.112, .004), (.125, .035), (.130, .045), (.127, .0465), (.121, .038),
               (.108, .0065), (.10, .004), (0, .004)]
    lathe(prop, 'pan_body', profile, p['enamel_black'], 72, split=[(5, p['nonstick'])])
    lathe(prop, 'pan_base_disc', [(0, -.0003), (.098, -.0003), (.100, .0015)], p['brushed'], 64)
    tube(prop, 'pan_handle', [(.124, 0, .040), (.16, 0, .050), (.25, 0, .064), (.335, 0, .074)],
         .0095, p['steel'], flatten=.55)
    torus(prop, 'pan_hang_loop', (.322, 0, .0735), .011, .0028, p['steel'], segments=20)
    for z in (.028, .044):
        cylinder(prop, f'pan_rivet_{z:.3f}', (.1255, 0, z), .0035, .002, p['chrome'], axis='X', vertices=16)
    prop.cylinder_collider(.002, .11, .004)
    pot_walls(prop, .121, .004, .045)
    prop.box_collider((.235, 0, .058), (.22, .024, .018))
    prop.zone(id='handle', type='segment', a=[.18, .052, 0], b=[.32, .072, 0], radius=.012,
              grip='power', palm=[0, -1, 0])
    prop.zone(id='basin', type='support', center=[0, .004, 0], half_extents=[.09, .04, .09])
    prop.grasp = [.25, .064, 0]
    return prop


# ---------------------------------------------------------------- fridge

def milk(p, home):
    prop = Prop('milk_carton', 'Milk carton', 1.05, home, 'lift_bottle', 'fridge', container='kitchen_fridge')
    s, h = .07, .195
    block(prop, 'milk_body', (0, 0, h/2), (s, s, h), p['carton_white'], .002)
    gable = mesh_object('milk_gable', [(-s/2, -s/2, h), (s/2, -s/2, h), (s/2, s/2, h), (-s/2, s/2, h),
                                       (0, -s/2, h+.038), (0, s/2, h+.038)],
                        [(0, 1, 2, 3), (0, 4, 5, 3), (1, 2, 5, 4), (0, 1, 4), (3, 5, 2)])
    finish_mesh(gable, p['carton_white'], smooth=False)
    prop.adopt(gable)
    block(prop, 'milk_fin', (0, 0, h+.044), (.004, s, .013), p['carton_white'], .0008)
    for side in range(4):                                 # printed band on every face
        a = side * math.pi/2
        block(prop, f'milk_band_{side}', (math.cos(a)*(s/2+.0002), math.sin(a)*(s/2+.0002), .115),
              (.0004 if side % 2 == 0 else s, s if side % 2 == 0 else .0004, .045), p['milk_blue'], .0001)
    label(prop, 'milk_label', 'MILK', .022, (s/2+.0006, 0, .115), (math.pi/2, 0, math.pi/2), p['carton_white'])
    label(prop, 'milk_fat', '2%', .012, (s/2+.0004, 0, .07), (math.pi/2, 0, math.pi/2), p['milk_blue'])
    cap = cylinder(prop, 'milk_cap', (.016, 0, h+.024), .011, .010, p['milk_blue'], vertices=24, bevel=.001)
    cap.rotation_euler = (0, math.radians(27), 0)
    prop.box_collider((0, 0, .1165), (s, s, .233))
    upright_body(prop, .04, h)
    prop.zone(id='spout', type='working_point', center=[.02, .225, 0])
    return prop


def juice(p, home):
    prop = Prop('orange_juice', 'Orange juice bottle', 1.0, home, 'lift_bottle', 'fridge',
                container='kitchen_fridge')
    profile = [(0, 0), (.034, 0), (.039, .002), (.042, .008), (.042, .165), (.039, .19), (.025, .215),
               (.0165, .228), (.0165, .240), (0, .240)]
    lathe(prop, 'juice_bottle', profile, p['juice_orange'], 48)
    lathe(prop, 'juice_cap', [(0, .236), (.0185, .236), (.019, .254), (.017, .257), (0, .257)],
          p['cap_green'], 36)
    for i in range(18):
        a = i * TAU / 18
        block(prop, f'juice_cap_ridge_{i:02d}', (math.cos(a)*.0189, math.sin(a)*.0189, .245),
              (.0015, .0015, .015), p['cap_green'], .0003)
    lathe(prop, 'juice_label', [(.0423, .06), (.0423, .14)], p['carton_white'], 48)
    label(prop, 'juice_label_text', 'ORANGE', .013, (.0428, 0, .105), (math.pi/2, 0, math.pi/2), p['juice_orange'])
    label(prop, 'juice_label_sub', 'no pulp', .007, (.0428, 0, .083), (math.pi/2, 0, math.pi/2), p['cap_green'])
    prop.cylinder_collider(.1285, .042, .257)
    upright_body(prop, .042, .20)
    prop.zone(id='cap', type='point', center=[0, .25, 0], radius=.02, grip='pinch')
    return prop


def eggs(p, home):
    prop = Prop('egg_carton', 'Carton of twelve eggs', .75, home, 'lift_flat', 'fridge',
                container='kitchen_fridge')
    lx, ly = .30, .105
    block(prop, 'eggs_base', (0, 0, .02), (lx, ly, .04), p['pulp'], .004)
    block(prop, 'eggs_lid', (0, 0, .0525), (lx+.004, ly+.004, .025), p['pulp'], .006)
    for i in range(6):
        for j in (-1, 1):
            ellipsoid(prop, f'eggs_dome_{i}_{j}', (-lx/2+.025+i*.05, j*.025, .064), (.021, .021, .012),
                      p['pulp'], 16, 8)
    block(prop, 'eggs_latch', (0, -ly/2-.004, .045), (.04, .006, .014), p['pulp'], .002)
    block(prop, 'eggs_sticker', (lx/2+.0024, 0, .052), (.0004, .075, .018), p['label_cream'], .0001)
    label(prop, 'eggs_sticker_text', '12 EGGS', .010, (lx/2+.0028, 0, .052), (math.pi/2, 0, math.pi/2), p['ink'])
    prop.box_collider((0, 0, .0385), (lx+.004, ly+.012, .077))
    prop.zone(id='body', type='box', center=[0, .0385, 0], half_extents=[lx/2, .0385, ly/2], grip='palm_top')
    prop.zone(id='near_end', type='box', center=[lx/2, .0385, 0], half_extents=[.012, .035, .05], grip='power')
    prop.zone(id='lid_latch', type='point', center=[0, .045, ly/2+.004], radius=.015, grip='pinch')
    prop.grasp = [lx/2, .0385, 0]
    return prop


def yogurt(p, pid, home, flavour, text):
    prop = Prop(pid, f'{text.title()} yogurt cup', .13, home, 'lift_bottle', 'fridge', container='kitchen_fridge')
    lathe(prop, pid+'_cup', [(0, 0), (.026, 0), (.028, .002), (.0335, .079), (.036, .080), (.036, .0825),
                             (0, .0825)], p['yogurt_white'], 40)
    lathe(prop, pid+'_band', [(.0293, .015), (.0329, .066)], p[flavour], 40)
    lathe(prop, pid+'_foil', [(0, .0825), (.036, .0825), (.0362, .0833), (0, .0833)], p['foil'], 40)
    label(prop, pid+'_text', text, .0085, (.0333, 0, .042), (math.pi/2, 0, math.pi/2), p['yogurt_white'])
    label(prop, pid+'_lid_text', text[:4], .011, (0, 0, .0835), (0, 0, -math.pi/2), p[flavour])
    prop.cylinder_collider(.04125, .035, .0825)
    upright_body(prop, .034, .0825)
    prop.zone(id='foil_tab', type='point', center=[.036, .083, 0], radius=.008, grip='pinch')
    return prop


def butter(p, home):
    prop = Prop('butter_dish', 'Covered butter dish', .45, home, 'lift_flat', 'fridge', container='kitchen_fridge')
    rounded_slab(prop, 'butter_tray', .19, .11, .008, .012, p['glaze_white'])
    rounded_slab(prop, 'butter_tray_lip', .19, .11, .006, .012, p['glaze_white'], z0=.008, hole=.007)
    block(prop, 'butter_block', (.012, 0, .029), (.125, .062, .042), p['butter'], .004)
    rounded_slab(prop, 'butter_cover_wall', .172, .094, .052, .010, p['glaze_white'], z0=.009, hole=.004)
    rounded_slab(prop, 'butter_cover_top', .172, .094, .005, .010, p['glaze_white'], z0=.061)
    lathe(prop, 'butter_cover_knob', [(0, .066), (.007, .066), (.006, .072), (.010, .076), (.009, .080),
                                      (0, .081)], p['glaze_white'], 24)
    prop.box_collider((0, 0, .0405), (.19, .11, .081))
    prop.zone(id='body', type='box', center=[0, .033, 0], half_extents=[.095, .033, .055], grip='palm_top')
    prop.zone(id='cover_knob', type='point', center=[0, .076, 0], radius=.012, grip='pinch')
    flat_edges(prop, .095, .055, .007)
    prop.grasp = [.095, .007, 0]
    return prop


def cheese(p, home):
    prop = Prop('cheese_wedge', 'Wedge of cheese', .25, home, 'lift_small', 'fridge', container='kitchen_fridge')
    radius, height, angle = .12, .055, math.radians(32)
    steps = 8
    arc = [(radius*math.cos(-angle/2 + angle*i/steps), radius*math.sin(-angle/2 + angle*i/steps)) for i in range(steps+1)]
    verts = [(0, 0, 0)] + [(x, y, 0) for x, y in arc] + [(0, 0, height)] + [(x, y, height) for x, y in arc]
    top0 = steps + 2
    faces = [tuple(range(steps+1, 0, -1)) + (0,), (top0,) + tuple(range(top0+1, top0+steps+2)),
             (0, 1, top0+1, top0), (0, top0, top0+steps+1, steps+1)]
    rind = [(i, i+1, top0+i+1, top0+i) for i in range(1, steps+1)]
    obj = mesh_object('cheese_body', verts, faces + rind)
    finish_mesh(obj, [p['cheese'], p['rind']], smooth=False)
    for polygon in obj.data.polygons[len(faces):]:
        polygon.material_index = 1
    obj.location = (-.06, 0, 0)
    prop.adopt(obj)
    prop.box_collider((0, 0, height/2), (.12, .068, height))
    prop.zone(id='body', type='box', center=[0, height/2, 0], half_extents=[.06, height/2, .034], grip='power')
    prop.grasp = [0, height/2, 0]
    return prop


def leftovers(p, home):
    prop = Prop('leftovers_container', 'Glass container of leftover curry', .7, home, 'lift_flat', 'fridge',
                container='kitchen_fridge')
    sx, sy = .18, .13
    rounded_slab(prop, 'leftovers_glass_floor', sx, sy, .005, .018, p['glass'], bevel=.001)
    rounded_slab(prop, 'leftovers_glass_wall', sx, sy, .055, .018, p['glass'], z0=.005, hole=.004, bevel=.001)
    rounded_slab(prop, 'leftovers_rice', sx-.012, sy-.012, .018, .014, p['rice'], z0=.005, bevel=.003)
    rounded_slab(prop, 'leftovers_curry', sx-.012, sy-.012, .016, .014, p['curry'], z0=.023, bevel=.004)
    rounded_slab(prop, 'leftovers_lid', sx+.004, sy+.004, .012, .02, p['lid_blue'], z0=.060, bevel=.003)
    for x, y, sxx, syy in ((sx/2+.004, 0, .004, .05), (-sx/2-.004, 0, .004, .05), (0, sy/2+.004, .05, .004),
                           (0, -sy/2-.004, .05, .004)):
        block(prop, f'leftovers_clip_{x:+.2f}_{y:+.2f}', (x, y, .060), (sxx, syy, .022), p['lid_blue'], .0015)
    prop.box_collider((0, 0, .036), (sx+.01, sy+.01, .072))
    prop.zone(id='body', type='box', center=[0, .036, 0], half_extents=[sx/2, .036, sy/2], grip='palm_top')
    flat_edges(prop, sx/2, sy/2, .036)
    prop.zone(id='lid_clip', type='point', center=[sx/2+.004, .060, 0], radius=.012, grip='pinch')
    prop.grasp = [sx/2, .036, 0]
    return prop


def jam(p, home):
    prop = Prop('jam_jar', 'Jar of raspberry jam', .45, home, 'lift_bottle', 'fridge', container='kitchen_fridge')
    lathe(prop, 'jam_glass', [(0, 0), (.032, 0), (.035, .004), (.035, .075), (.031, .082), (.031, .090),
                              (.028, .090), (.028, .083), (.031, .075), (.031, .006), (0, .006)], p['glass'], 48)
    lathe(prop, 'jam_contents', [(0, .006), (.0308, .006), (.0308, .072), (0, .072)], p['jam'], 40)
    lathe(prop, 'jam_lid', [(0, .087), (.0335, .087), (.034, .101), (.032, .103), (0, .103)], p['lid_red'], 48)
    lathe(prop, 'jam_label', [(.0353, .025), (.0353, .060)], p['label_cream'], 48)
    label(prop, 'jam_label_text', 'JAM', .013, (.0357, 0, .0425), (math.pi/2, 0, math.pi/2), p['lid_red'])
    prop.cylinder_collider(.0515, .035, .103)
    upright_body(prop, .035, .085, upright=False)
    prop.zone(id='lid', type='point', center=[0, .097, 0], radius=.02, grip='pinch')
    return prop


def soda(p, pid, home, colour, text):
    prop = Prop(pid, 'Can of sparkling soda', .37, home, 'lift_bottle', 'fridge', container='kitchen_fridge')
    profile = [(0, .006), (.020, .003), (.026, 0), (.031, .005), (.033, .012), (.033, .104), (.030, .114),
               (.027, .119), (.0275, .1215), (.026, .1222), (.025, .119), (0, .118)]
    lathe(prop, pid+'_can', profile, p['aluminium'], 48, split=[(4, p[colour]), (5, p['aluminium'])])
    block(prop, pid+'_tab', (.008, 0, .1195), (.022, .011, .0012), p['aluminium'], .0005)
    label(prop, pid+'_text', text, .014, (.0334, 0, .06), (math.pi/2, 0, math.pi/2), p['carton_white'])
    prop.cylinder_collider(.0611, .033, .1222)
    upright_body(prop, .033, .1222)
    prop.zone(id='tab', type='point', center=[.008, .121, 0], radius=.008, grip='pinch')
    return prop


def lettuce(p, home):
    prop = Prop('lettuce', 'Head of butter lettuce', .5, home, 'lift_vase', 'fridge', container='kitchen_fridge')
    head = ellipsoid(prop, 'lettuce_heart', (0, 0, .058), (.062, .062, .056), p['lettuce'], 32, 20)
    displace(head, .006, .025)
    for i in range(7):
        a = i * TAU / 7 + .3
        leaf = ellipsoid(prop, f'lettuce_leaf_{i}', (math.cos(a)*.04, math.sin(a)*.04, .045),
                         (.055, .045, .006), p['lettuce_dark'], 20, 10,
                         rotation=(0, -1.05, a))
        displace(leaf, .004, .015)
    prop.cylinder_collider(.06, .068, .12)
    prop.zone(id='body', type='point', center=[0, .06, 0], radius=.07, grip='power')
    prop.grasp = [0, .06, 0]
    return prop


def pepper(p, pid, home, skin):
    prop = Prop(pid, 'Bell pepper', .17, home, 'lift_vase', 'fridge', container='kitchen_fridge')
    body = ellipsoid(prop, pid+'_skin', (0, 0, .045), (.04, .04, .045), p[skin], 40, 24)
    for v in body.data.vertices:
        theta = math.atan2(v.co.y, v.co.x)
        lobe = 1 + .09 * math.cos(4 * theta) * max(0., 1 - abs(v.co.z - .045) / .06)
        v.co.x, v.co.y = v.co.x * lobe, v.co.y * lobe
        rxy = math.hypot(v.co.x, v.co.y)
        if v.co.z > .07:
            v.co.z -= .012 * math.exp(-(rxy/.016)**2)
    ellipsoid(prop, pid+'_calyx', (0, 0, .079), (.012, .012, .003), p['pepper_stem'], 16, 8)
    tube(prop, pid+'_stem', [(0, 0, .078), (.002, 0, .09), (.006, 0, .097)], .0035, p['pepper_stem'])
    prop.cylinder_collider(.045, .041, .09)
    prop.zone(id='body', type='point', center=[0, .045, 0], radius=.042, grip='power')
    prop.grasp = [0, .045, 0]
    return prop


def ice_cream(p, home):
    prop = Prop('ice_cream_tub', 'Tub of chocolate gelato', .55, home, 'lift_bottle', 'freezer',
                container='kitchen_fridge')
    lathe(prop, 'gelato_tub', [(0, 0), (.058, 0), (.06, .003), (.068, .078), (0, .078)], p['gelato'], 48,
          split=[(2, p['cocoa'])])
    lathe(prop, 'gelato_lid', [(0, .076), (.0705, .076), (.0712, .088), (.069, .090), (0, .090)], p['gelato'], 48)
    label(prop, 'gelato_text', 'GELATO', .016, (0, 0, .0905), (0, 0, -math.pi/2), p['cocoa'])
    prop.cylinder_collider(.045, .0712, .09)
    upright_body(prop, .068, .09, upright=False)
    prop.zone(id='lid', type='point', center=[0, .088, 0], radius=.03, grip='palm_top')
    return prop


def peas(p, home):
    prop = Prop('frozen_peas', 'Box of frozen peas', .45, home, 'lift_flat', 'freezer', container='kitchen_fridge')
    sx, sy, h = .20, .13, .04
    block(prop, 'peas_box', (0, 0, h/2), (sx, sy, h), p['peas_green'], .002)
    block(prop, 'peas_window', (.02, 0, h+.0002), (.09, .06, .0004), p['carton_white'], .0002)
    for n, (x, y) in enumerate([(-.0, -.012), (.02, .01), (.035, -.006), (.005, .016), (.045, .012)]):
        ellipsoid(prop, f'peas_pea_{n}', (x, y, h+.0006), (.0045, .0045, .001), p['lettuce'], 10, 6)
    label(prop, 'peas_text', 'GARDEN PEAS', .012, (-.06, 0, h+.0004), (0, 0, -math.pi/2), p['carton_white'])
    prop.box_collider((0, 0, h/2), (sx, sy, h))
    prop.zone(id='body', type='box', center=[0, h/2, 0], half_extents=[sx/2, h/2, sy/2], grip='palm_top')
    flat_edges(prop, sx/2, sy/2, h/2)
    prop.grasp = [sx/2, h/2, 0]
    return prop


# ---------------------------------------------------------------- drawers

def cutlery_tray(p, home):
    prop = Prop('cutlery_tray', 'Bamboo cutlery tray', .35, home, 'lift_flat', 'drawer',
                container='kitchen_drawer_0_2')
    sx, sy, h, wall = .30, .26, .045, .006
    block(prop, 'tray_floor', (0, 0, .0025), (sx, sy, .005), p['bamboo'], .001)
    walls = [((0, sy/2-wall/2), (sx, wall)), ((0, -sy/2+wall/2), (sx, wall)),
             ((sx/2-wall/2, 0), (wall, sy)), ((-sx/2+wall/2, 0), (wall, sy))]
    # Slots across Blender Y (runtime Z): knives, forks, spoons.
    slots = [('knife_slot', .078), ('fork_slot', .090), ('spoon_slot', .068)]
    y = -sy/2 + wall
    centres = {}
    for n, (name, width) in enumerate(slots):
        centres[name] = y + width/2
        y += width
        if n < len(slots) - 1:
            walls.append(((0, y + wall/2), (sx-2*wall, wall)))
            y += wall
    for n, ((cx, cy), (wx, wy)) in enumerate(walls):
        block(prop, f'tray_wall_{n}', (cx, cy, h/2), (wx, wy, h), p['bamboo'], .0012)
        prop.box_collider((cx, cy, h/2), (wx, wy, h))
    prop.box_collider((0, 0, .0025), (sx, sy, .005))
    for name, cy in centres.items():
        width = dict(slots)[name]
        prop.zone(id=name, type='support', center=rt((0, cy, .005)), half_extents=[.13, .03, width/2-.004])
    flat_edges(prop, sx/2, sy/2, h)
    prop.grasp = [sx/2, h, 0]
    return prop, {k: (-v) for k, v in centres.items()}     # runtime z offsets of the slots


def utensil_handle(prop, name, x0, x1, w0, w1, thickness, mat, z):
    """Flat tapering handle from x0 to x1 (width w0 -> w1), lying on its back."""
    outline = [(x0, -w0/2), (x1, -w1/2)] + [(x1 + w1/2*math.cos(a), w1/2*math.sin(a))
                                           for a in [(-math.pi/2 + i*math.pi/8) for i in range(1, 8)]] + [(x1, w1/2), (x0, w0/2)]
    return outline_plate(prop, name, outline, thickness, mat, z=z)


def table_knife(p, pid, home):
    prop = Prop(pid, 'Table knife', .07, home, 'lift_small', 'drawer', container='kitchen_drawer_0_2')
    blade = [(-.105, .0), (-.10, .008), (-.08, .0095), (-.01, .0095), (0, .006), (0, -.006), (-.01, -.0075),
             (-.08, -.0075), (-.10, -.006)]
    outline_plate(prop, pid+'_blade', blade, .0022, p['steel'], z=.0018)
    cylinder(prop, pid+'_bolster', (.003, 0, .0035), .0045, .008, p['steel'], axis='X', vertices=16)
    handle = cylinder(prop, pid+'_handle', (.055, 0, .0042), .0072, .10, p['steel'], axis='X', vertices=24, bevel=.003)
    handle.scale = (.58, 1.15, 1)
    prop.box_collider((-.0025, 0, .004), (.21, .02, .008))
    prop.zone(id='handle', type='segment', a=[.015, .004, 0], b=[.10, .004, 0], radius=.009, grip='power',
              palm=[0, -1, 0])
    prop.zone(id='tip', type='working_point', center=[-.105, .003, 0])
    prop.grasp = [.06, .004, 0]
    return prop


def fork(p, pid, home):
    prop = Prop(pid, 'Dinner fork', .045, home, 'lift_small', 'drawer', container='kitchen_drawer_0_2')
    utensil_handle(prop, pid+'_handle', -.01, .098, .006, .013, .0028, p['steel'], .0012)
    head = [(-.012, .0035), (-.03, .011), (-.045, .0125), (-.045, -.0125), (-.03, -.011), (-.012, -.0035)]
    outline_plate(prop, pid+'_neck', head, .0024, p['steel'], z=.0018)
    for i in range(4):
        y = -.0105 + i * .007
        outline_plate(prop, f'{pid}_tine_{i}', [(-.045, y-.0013), (-.092, y-.0011), (-.095, y),
                                                 (-.092, y+.0011), (-.045, y+.0013)], .0022, p['steel'], z=.0022)
    prop.box_collider((.0, 0, .004), (.19, .026, .008))
    prop.zone(id='handle', type='segment', a=[.01, .003, 0], b=[.09, .003, 0], radius=.008, grip='pinch')
    prop.zone(id='tines', type='working_point', center=[-.094, .003, 0])
    prop.grasp = [.06, .003, 0]
    return prop


def spoon(p, pid, home, scale=1.):
    prop = Prop(pid, 'Dessert spoon', .05*scale, home, 'lift_small', 'drawer', container='kitchen_drawer_0_2')
    utensil_handle(prop, pid+'_handle', -.012*scale, .098*scale, .006, .013, .0028, p['steel'], .0048)
    bpy.ops.mesh.primitive_uv_sphere_add(segments=32, ring_count=16, radius=1, location=(-.052*scale, 0, .0072))
    bowl = bpy.context.object
    bowl.scale = (.034*scale, .021*scale, .0068)
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    bm = bmesh.new()
    bm.from_mesh(bowl.data)
    bmesh.ops.delete(bm, geom=[v for v in bm.verts if v.co.z > .00001], context='VERTS')
    bm.to_mesh(bowl.data)
    bm.free()
    solid = bowl.modifiers.new('Spoon wall', 'SOLIDIFY')
    solid.thickness, solid.offset = .0012, -1
    finish_mesh(bowl, p['steel'])
    prop.adopt(bowl, pid+'_bowl')
    prop.box_collider((-.0125*scale, 0, .004), (.19*scale, .042*scale, .008))
    prop.zone(id='handle', type='segment', a=[.01, .006, 0], b=[.09*scale, .006, 0], radius=.008, grip='pinch')
    prop.zone(id='bowl', type='working_point', center=[-.052*scale, .004, 0])
    prop.grasp = [.06*scale, .006, 0]
    return prop


def wooden_spoon(p, home):
    prop = Prop('wooden_spoon', 'Beech wooden spoon', .04, home, 'lift_small', 'drawer', container='island_drawer_0_1')
    handle = cylinder(prop, 'wooden_spoon_handle', (.055, 0, .007), .0065, .21, p['beech'], axis='X', vertices=20,
                      bevel=.003)
    handle.scale = (.85, 1.1, 1)
    bowl = ellipsoid(prop, 'wooden_spoon_bowl', (-.085, 0, .009), (.04, .028, .009), p['beech'], 24, 12)
    ellipsoid(prop, 'wooden_spoon_hollow', (-.087, 0, .0145), (.032, .021, .0035), p['walnut'], 20, 10)
    prop.box_collider((-.025, 0, .009), (.30, .056, .018))
    prop.zone(id='handle', type='segment', a=[.0, .008, 0], b=[.15, .008, 0], radius=.009, grip='power',
              palm=[0, -1, 0])
    prop.grasp = [.08, .008, 0]
    return prop


def spatula(p, home):
    prop = Prop('spatula', 'Slotted nylon spatula', .06, home, 'lift_small', 'drawer', container='island_drawer_0_1')
    handle = cylinder(prop, 'spatula_handle', (.06, 0, .008), .0085, .19, p['nylon'], axis='X', vertices=20,
                      bevel=.003)
    handle.scale = (.8, 1.3, 1)
    torus(prop, 'spatula_hang_ring', (.159, 0, .008), .008, .0022, p['steel'], segments=16)
    outline_plate(prop, 'spatula_head', [(-.04, -.012), (-.12, -.038), (-.125, -.036), (-.125, .036),
                                         (-.12, .038), (-.04, .012)], .0025, p['nylon'], z=.0008)
    for y in (-.018, -.006, .006, .018):
        block(prop, f'spatula_slot_{y:+.3f}', (-.09, y, .0034), (.05, .004, .0004), p['ink'], .0001)
    prop.box_collider((-.015, 0, .008), (.33, .076, .016))
    prop.zone(id='handle', type='segment', a=[.0, .008, 0], b=[.14, .008, 0], radius=.011, grip='power',
              palm=[0, -1, 0])
    prop.zone(id='blade', type='working_point', center=[-.125, .002, 0])
    prop.grasp = [.08, .008, 0]
    return prop


def ladle(p, home):
    prop = Prop('ladle', 'Steel ladle', .12, home, 'lift_small', 'drawer', container='island_drawer_0_1')
    lathe(prop, 'ladle_bowl', [(0, 0), (.025, .002), (.038, .012), (.042, .028), (.041, .030),
                               (.039, .027), (.035, .013), (.023, .0045), (0, .0025)], p['steel'], 40,
          location=(-.11, 0, 0))
    # Lying in a drawer a ladle rests on its bowl and the end of its handle, which slopes down to
    # the floor before the hanging hook; the colliders follow that two-point rest.
    tube(prop, 'ladle_handle', [(-.07, 0, .028), (-.04, 0, .030), (.04, 0, .024), (.12, 0, .011),
                                (.165, 0, .0048), (.185, 0, .008), (.192, 0, .015)], .0045, p['steel'],
         flatten=.6)
    prop.cylinder_collider(.015, .042, .03, x=-.11)
    prop.box_collider((.015, 0, .024), (.17, .012, .014))
    prop.box_collider((.15, 0, .0075), (.08, .012, .015))
    prop.zone(id='handle', type='segment', a=[.0, .027, 0], b=[.13, .012, 0], radius=.01, grip='power',
              palm=[0, -1, 0])
    prop.zone(id='bowl', type='working_point', center=[-.11, .015, 0])
    prop.grasp = [.08, .019, 0]
    return prop


# ---------------------------------------------------------------- cabinets

def plate(p, pid, label_text, home, radius, rim, container, mass):
    k = radius / .135
    prop = Prop(pid, label_text, mass, home, 'lift_flat', 'cabinet', container=container)
    profile = [(0, .003), (.072*k, .003), (.074*k, 0), (.078*k, 0), (.08*k, .004), (.10*k, .008*k),
               (.125*k, .017*k), (.135*k, .022*k), (.134*k, .0245*k), (.128*k, .0235*k), (.112*k, .014*k),
               (.085*k, .009), (0, .009)]
    lathe(prop, pid+'_body', profile, p['glaze_white'], 72, split=[(7, p[rim]), (9, p['glaze_white'])])
    pitch = round(.015 * max(k, .87), 4)
    prop.cylinder_collider(pitch/2, radius, pitch)
    prop.zone(id='rim', type='point', center=[radius-.006, .02*k, 0], radius=.02, grip='pinch')
    prop.zone(id='surface', type='support', center=[0, pitch, 0], half_extents=[radius*.65, .03, radius*.65])
    prop.grasp = [radius-.006, .02*k, 0]
    prop.stack_pitch = pitch
    return prop


def bowl(p, pid, home, container):
    prop = Prop(pid, 'Cereal bowl', .3, home, 'lift_vase', 'cabinet', container=container)
    profile = [(0, .003), (.035, .003), (.037, 0), (.042, 0), (.045, .004), (.06, .015), (.072, .035),
               (.076, .052), (.0755, .055), (.072, .054), (.069, .036), (.057, .016), (.04, .009), (0, .009)]
    lathe(prop, pid+'_body', profile, p['glaze_sage'], 64, split=[(8, p['glaze_cream'])])
    prop.cylinder_collider(.01, .076, .02)
    prop.zone(id='rim', type='point', center=[.074, .05, 0], radius=.02, grip='pinch')
    prop.zone(id='basin', type='support', center=[0, .02, 0], half_extents=[.04, .04, .04])
    prop.grasp = [.074, .05, 0]
    prop.stack_pitch = .02
    return prop


def tumbler(p, pid, home, container):
    prop = Prop(pid, 'Drinking glass', .22, home, 'lift_bottle', 'cabinet', container=container)
    lathe(prop, pid+'_glass', [(0, 0), (.030, 0), (.032, .003), (.036, .100), (.0345, .1005), (.0335, .099),
                               (.0298, .013), (.026, .011), (0, .011)], p['glass'], 48)
    prop.cylinder_collider(.05, .036, .1)
    upright_body(prop, .035, .1)
    prop.zone(id='rim', type='working_point', center=[-.036, .1, 0])
    return prop


def cereal(p, home):
    prop = Prop('cereal_box', 'Box of oat flakes', .5, home, 'lift_bottle', 'cabinet', container='upper_cabinets')
    sx, sy, h = .065, .19, .28
    block(prop, 'cereal_box_body', (0, 0, h/2), (sx, sy, h), p['cereal_yellow'], .0015)
    block(prop, 'cereal_panel', (sx/2+.0002, 0, .17), (.0004, sy-.02, .09), p['cereal_red'], .0001)
    lathe_bowl = lathe(prop, 'cereal_printed_bowl', [(0, 0), (.035, 0), (.045, .025), (0, .025)],
                       p['glaze_white'], 24)
    lathe_bowl.scale = (.02, 1, 1)
    lathe_bowl.location = (sx/2+.0004, 0, .06)
    label(prop, 'cereal_title', 'OAT FLAKES', .018, (sx/2+.0006, 0, .17), (math.pi/2, 0, math.pi/2), p['carton_white'])
    for y in (-sy/4, sy/4):
        block(prop, f'cereal_flap_seam_{y:+.3f}', (0, y, h+.0002), (sx-.004, .0015, .0004), p['ink'], .0001)
    prop.box_collider((0, 0, h/2), (sx, sy, h))
    prop.zone(id='body', type='box', center=[0, h*.55, 0], half_extents=[sx/2, h*.3, sy/2], grip='power')
    prop.grasp = [0, h*.55, 0]
    return prop


def coffee_tin(p, home):
    prop = Prop('coffee_canister', 'Coffee canister', .4, home, 'lift_bottle', 'cabinet', container='upper_cabinets')
    lathe(prop, 'coffee_tin_body', [(0, 0), (.053, 0), (.055, .003), (.055, .12), (0, .12)], p['tin_black'], 48)
    lathe(prop, 'coffee_tin_lid', [(0, .118), (.0565, .118), (.0565, .140), (.054, .143), (0, .143)],
          p['copper'], 48)
    label(prop, 'coffee_tin_text', 'COFFEE', .016, (.0555, 0, .065), (math.pi/2, 0, math.pi/2), p['copper'])
    prop.cylinder_collider(.0715, .0565, .143)
    upright_body(prop, .056, .143, upright=False)
    prop.zone(id='lid', type='point', center=[0, .14, 0], radius=.03, grip='palm_top')
    return prop


# ---------------------------------------------------------------- layout

FLAVOURS = [('strawberry', 'STRAWBERRY'), ('blueberry', 'BLUEBERRY'), ('peach', 'PEACH'), ('vanilla', 'VANILLA')]


def author(p):
    """Every prop at its home (runtime world x, nominal support y, z). household_scene.py
    recomputes the resting height from the target package's own colliders."""
    props, stacks = [], []
    add = props.append
    # Desk: replaces the baked notebook and pen at their footprint; mug on a coaster beside the keyboard.
    add(notebook(p, (1.43, .787, -2.43)))
    add(pen(p, (1.425, .805, -2.435), 27.))
    add(coaster(p, (1.40, .787, -3.66)))
    add(mug(p, 'desk_mug', 'Coffee mug', (1.40, .792, -3.66), -120., 'desk', 'glaze_cream', 'glaze_cream'))
    # Island top (room side).
    add(cutting_board(p, (-3.32, .975, -0.50)))
    add(chef_knife(p, (-3.30, 1.0, -0.50), 90.))
    add(fruit_bowl(p, (-3.32, .975, 0.45)))
    for n, (a, kind, skin) in enumerate([(0, 'apple', 'apple_red'), (TAU/3, 'apple', 'apple_green'),
                                         (2*TAU/3, 'orange', None)]):
        x, z = -3.32 + .05*math.cos(a), .45 + .05*math.sin(a)
        add(apple(p, f'apple_{n+1}', (x, .987, z), skin, container='fruit_bowl') if kind == 'apple'
            else orange(p, 'orange_1', (x, .987, z), container='fruit_bowl'))
    add(orange(p, 'orange_2', (-3.32, 1.06, .45), container='fruit_bowl'))
    add(apple(p, 'apple_3', (-3.24, .975, .70), 'apple_blush'))
    # Induction hob: saucepan on the back-left ring, frying pan on the front-right ring.
    add(saucepan(p, (-5.68, .976, .91), 90.))
    add(saucepan_lid(p, (-5.68, 1.077, .91), 90.))
    add(frying_pan(p, (-5.38, .976, 1.21), -20.))
    # Refrigerator (main compartment shelves 1.107, 1.457, 1.807, 2.127; crisper 0.76; freezer 0.347).
    add(lettuce(p, (-5.62, .76, -1.58)))
    add(pepper(p, 'bell_pepper_red', (-5.40, .76, -1.30), 'pepper_red'))
    add(pepper(p, 'bell_pepper_yellow', (-5.55, .76, -1.25), 'pepper_yellow'))
    # Food items stand well apart (at least ~7 cm between neighbours): H3 merges items that touch
    # into one (two yogurt cups 5 mm apart became one tub in a vid2char grab take).
    add(milk(p, (-5.72, 1.107, -1.64)))
    add(juice(p, (-5.60, 1.107, -1.44)))
    add(eggs(p, (-5.47, 1.107, -1.26)))
    for n, (flavour, text) in enumerate(FLAVOURS):  # one row along the shelf front, 14 cm apart
        add(yogurt(p, f'yogurt_{flavour}', (-5.40, 1.457, -1.66 + .14*n), flavour, text))
    add(butter(p, (-5.68, 1.457, -1.30)))
    add(cheese(p, (-5.75, 1.457, -1.64)))
    add(leftovers(p, (-5.60, 1.807, -1.58)))
    add(jam(p, (-5.45, 1.807, -1.28)))
    add(soda(p, 'soda_can_1', (-5.55, 2.127, -1.64), 'can_red', 'FIZZ'))
    add(soda(p, 'soda_can_2', (-5.55, 2.127, -1.44), 'can_teal', 'FIZZ'))
    add(ice_cream(p, (-5.62, .347, -1.60)))
    add(peas(p, (-5.52, .347, -1.28)))
    # Cutlery in the top drawer beside the hob (kitchen_drawer_0_2).
    tray_home = (-5.525, .7985, .487)
    tray, slots = cutlery_tray(p, tray_home)
    add(tray)
    for n in range(3):
        add(table_knife(p, f'table_knife_{n+1}', (tray_home[0]+.005, .80, tray_home[2]+slots['knife_slot']-.022+n*.022)))
        add(fork(p, f'fork_{n+1}', (tray_home[0], .80, tray_home[2]+slots['fork_slot']-.027+n*.027)))
    for n in range(3):
        add(spoon(p, f'spoon_{n+1}', (tray_home[0]+.01, .80+.008*n, tray_home[2]+slots['spoon_slot'])))
    # Cooking utensils in the deep island drawer (island_drawer_0_1).
    add(wooden_spoon(p, (-3.60, .521, .59)))
    add(spatula(p, (-3.60, .521, .71)))
    add(ladle(p, (-3.60, .521, .84)))
    # Upper cabinets (bottom shelves 1.78, middle 2.13).
    stacks.append(('dinner_plate', 4, (-5.71, 1.78, .25),
                   lambda n, home: plate(p, f'dinner_plate_{n}', 'Dinner plate', home, .135, 'glaze_navy',
                                         'upper_cabinets', .55)))
    stacks.append(('cereal_bowl', 3, (-5.71, 1.78, .48), lambda n, home: bowl(p, f'cereal_bowl_{n}', home,
                                                                                 'upper_cabinets')))
    stacks.append(('side_plate', 4, (-5.70, 1.78, -.30),
                   lambda n, home: plate(p, f'side_plate_{n}', 'Side plate', home, .10, 'glaze_ochre',
                                         'upper_cabinets', .3)))
    for kind, count, home, build in stacks:
        y = home[1]
        for n in range(1, count+1):
            item = build(n, (home[0], y, home[2]))
            item.stacked_on = None if n == 1 else f'{kind}_{n-1}'
            y += item.stack_pitch
            add(item)
    for n, z in enumerate((.16, .26, .36)):
        add(tumbler(p, f'glass_{n+1}', (-5.74, 2.13, z), 'upper_cabinets'))
    add(mug(p, 'cabinet_mug_1', 'Stoneware mug', (-5.78, 1.78, -.06), 180., 'cabinet', 'glaze_teal',
            'glaze_cream', coffee=False, container='upper_cabinets'))
    add(mug(p, 'cabinet_mug_2', 'Stoneware mug', (-5.64, 1.78, -.06), 180., 'cabinet', 'glaze_ochre',
            'glaze_cream', coffee=False, container='upper_cabinets'))
    add(cereal(p, (-5.75, 1.78, -.88)))
    add(coffee_tin(p, (-5.70, 1.78, -.62)))
    return props


def envelope(colliders):
    lo = [min(c['position'][k]-c['half_extents'][k] for c in colliders) for k in range(3)]
    hi = [max(c['position'][k]+c['half_extents'][k] for c in colliders) for k in range(3)]
    return [round(max(abs(a), abs(b)), 5) for a, b in zip(lo, hi)], round(lo[1], 5)


def export(props):
    rows = []
    for prop in props:
        bpy.context.view_layer.update()
        path = OUT / (prop.id + '.glb')
        export_selection(path, [prop.collection])
        half, base = envelope(prop.colliders)
        assert abs(base) < 1e-4, (prop.id, 'colliders must rest on the origin plane', base)
        assert len(prop.colliders) <= 64 and len(prop.zones) <= 32, prop.id
        rows.append({'id': prop.id, 'label': prop.label, 'area': prop.area, 'family': prop.family,
                     'container': prop.container, 'stacked_on': getattr(prop, 'stacked_on', None),
                     'geometry': str(path.relative_to(SCENE)).replace('\\', '/'),
                     'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                     'mass_kg': prop.mass, 'home': [round(v, 4) for v in prop.home], 'yaw_deg': prop.yaw,
                     'half_extents': half, 'colliders': prop.colliders, 'zones': prop.zones,
                     'grasp': prop.grasp, 'affords': prop.affords})
        # Lay out the editable .blend at the home pose for review.
        prop.pivot.location = world_blender(prop.home)
        prop.pivot.rotation_euler = (0, 0, math.radians(prop.yaw))
    return rows


def contact_sheet(props, output):
    """Every prop side by side on a neutral studio floor (authoring check, not runtime)."""
    from bedside_mechanism import inspection_studio
    columns, step = 10, .5
    for n, prop in enumerate(props):
        prop.pivot.location = ((n % columns) * step, -(n // columns) * step, 0)
        prop.pivot.rotation_euler = (0, 0, 0)
    bpy.context.view_layer.update()
    span_x, span_y = (columns-1) * step, (len(props)//columns) * step
    scene = inspection_studio((span_x/2 + 1.6, -span_y/2 - 2.4, 2.2), (span_x/2, -span_y/2, .02),
                              5.6, ((span_x/2, -span_y/2, 3.), 900, 6.))
    scene.render.resolution_x, scene.render.resolution_y = 2400, 1500
    scene.cycles.samples = 48
    scene.world.color = (.35, .35, .36)
    bpy.ops.mesh.primitive_plane_add(size=30, location=(span_x/2, -span_y/2, -.0005))
    bpy.context.object.data.materials.append(surface('Studio floor', (.5, .5, .5), .8))
    scene.render.filepath = str(output / 'household-props-sheet.png')
    bpy.ops.render.render(write_still=True)
    for close, ids in (('desk', ('desk_notebook', 'desk_pen', 'desk_mug', 'desk_coaster')),
                       ('cookware', ('saucepan', 'saucepan_lid', 'frying_pan', 'chef_knife')),
                       ('fridge', ('milk_carton', 'orange_juice', 'egg_carton', 'yogurt_strawberry', 'jam_jar')),
                       ('cutlery', ('fork_1', 'spoon_1', 'table_knife_1', 'cutlery_tray', 'ladle'))):
        chosen = [prop for prop in props if prop.id in ids]
        for prop in props:
            for obj in prop.collection.objects:
                obj.hide_render = prop not in chosen
        x = 0.
        for prop in chosen:
            half = envelope(prop.colliders)[0]
            prop.pivot.location = (x + half[0], 20., 0)
            x += 2*half[0] + .06
        centre = Vector((x/2, 20., .03))
        for light in (o for o in bpy.data.objects if o.type == 'LIGHT'):
            light.location = centre + Vector((.4, -.6, 2.4))
        scene.camera.location = centre + Vector((.35, -.9, .55))
        scene.camera.rotation_euler = (centre - scene.camera.location).to_track_quat('-Z', 'Y').to_euler()
        scene.camera.data.ortho_scale = x + .1
        scene.render.resolution_x, scene.render.resolution_y = 1600, 900
        scene.render.filepath = str(output / f'household-{close}.png')
        bpy.ops.render.render(write_still=True)


def build(output):
    output.mkdir(parents=True, exist_ok=False)
    OUT.mkdir(parents=True, exist_ok=True)
    bpy.ops.wm.read_factory_settings(use_empty=True)
    props = author(palette())
    rows = export(props)
    ids = [r['id'] for r in rows]
    assert len(ids) == len(set(ids)), 'duplicate household prop ids'
    manifest = {'schema_version': 1, 'coordinates': 'runtime X east Y up Z south; metres; prop origin at '
                'the centre of its resting base', 'source': SOURCE, 'props': rows,
                'limits': ['Masses are estimates for household items, not measurements.',
                           'Colliders are boxes and Y-axis cylinders; vessels use a floor and four walls.',
                           'Liquids, food contents and lids that are part of a prop are visual only.',
                           'Homes are authored; household_scene.py rests each prop on its package colliders.']}
    (OUT / 'props.json').write_text(json.dumps(manifest, indent=1) + '\n', newline='\n')
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(OUT / 'household-props.blend'))
    contact_sheet(props, output)
    (output / 'capture.json').write_text(json.dumps({'scope': __doc__, 'count': len(rows), 'ids': ids}, indent=1))
    print('HOUSEHOLD_PROPS_EXPORTED', len(rows), flush=True)


if __name__ == '__main__':
    build(Path(sys.argv[sys.argv.index('--')+1]).resolve())
    os._exit(0)
