"""Place the authored household props (household_props.py) into condo scene packages.

    python scripts/condo/household_scene.py

Writes scene-household.json: the fully articulated condo (scene-entry-door.json, all twelve
mechanisms) with every household prop, including fridge food, drawer cutlery and cabinet
dishware. desk_call.py calls `add_open_surface_props` for the props on open surfaces (desk,
island, hob), because the desk-call package keeps the fridge, drawers and cabinets as baked
solid blocks.

Each prop rests on the colliders of the package it is placed in (shelf, drawer bin, worktop,
another prop), with a 0.5 mm clearance. Interactions are declared outcomes only: reach, attach,
release. Nothing here authors a body pose, a path or object motion.
"""
import json
import math
from pathlib import Path

SCENE = Path(__file__).resolve().parents[2] / 'scenes/toronto_condo'
MANIFEST = SCENE / 'interaction-authoring/household/props.json'
OPEN_AREAS = ('desk', 'island', 'hob')
CLEARANCE_M = .0005
# Baked environment meshes the detailed desk props stand in for (same footprint).
REPLACES_NODES = {'desk_notebook': ['Workspace detail notebook cover', 'Workspace detail notebook pages'],
                  'desk_pen': ['Workspace detail pen']}
# Where a person stands for each area (world x, z); y is the floor. None: use the prop's own z.
STANDS = {'desk': (.95, None), 'island': (-2.62, None), 'hob': (-4.72, None),
          'fridge': (-4.62, -1.50), 'freezer': (-4.62, -1.50), 'cabinet': (-4.85, None)}
CONTAINER_STANDS = {'kitchen_drawer_0_2': (-4.45, .487), 'island_drawer_0_1': (-4.85, .71)}
WHERE = {'desk': 'on the desk', 'island': 'on the kitchen island', 'hob': 'on the stove',
         'fridge': 'in the open refrigerator', 'freezer': 'in the open freezer drawer',
         'drawer': 'in the open kitchen drawer', 'cabinet': 'in the open wall cabinet'}
# Cross-object placements: (prop, interaction id, target object, target support zone, prompt verb).
PLACE_ON = [('desk_pen', 'put_on_notebook', 'desk_notebook', 'cover', 'lays the pen on the closed notebook'),
            ('desk_mug', 'put_on_coaster', 'desk_coaster', 'top', 'sets the mug down on the cork coaster'),
            ('saucepan_lid', 'cover_pot', 'saucepan', 'rim', 'puts the glass lid on the saucepan'),
            ('chef_knife', 'put_on_board', 'cutting_board', 'surface', 'lays the knife on the cutting board'),
            ('apple_3', 'put_in_bowl', 'fruit_bowl', 'basin', 'puts the apple in the fruit bowl')]
TWO_HANDED = {'cutting_board', 'cutlery_tray', 'fruit_bowl', 'leftovers_container'}


def r(values, digits=5):
    return [round(float(v), digits) for v in values]


def turn(v, yaw_deg):
    """Rotate a runtime vector about +Y by yaw (Bevy Quat::from_rotation_y)."""
    a = math.radians(yaw_deg)
    x, y, z = v
    return [x*math.cos(a) + z*math.sin(a), y, -x*math.sin(a) + z*math.cos(a)]


def world_boxes(row, position):
    """Axis-aligned world boxes of a prop's colliders at `position` (yaw applied to corners)."""
    boxes = []
    for part in row['colliders']:
        c, h = part['position'], part['half_extents']
        corners = [turn([c[0]+sx*h[0], c[1]+sy*h[1], c[2]+sz*h[2]], row['yaw_deg'])
                   for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        lo = [position[k] + min(p[k] for p in corners) for k in range(3)]
        hi = [position[k] + max(p[k] for p in corners) for k in range(3)]
        boxes.append((lo, hi))
    return boxes


def scene_boxes(scene):
    """Static solid and closed-mechanism collider boxes of a package, before props."""
    replaced = {m['replaces_solid'] for m in scene.get('mechanisms', [])}
    replaced |= {p['replaces_solid'] for p in scene.get('props', []) if p.get('replaces_solid')}
    boxes = []
    for s in scene['solids']:
        if s['id'] not in replaced:
            boxes.append(([a-b for a, b in zip(s['position'], s['half_extents'])],
                          [a+b for a, b in zip(s['position'], s['half_extents'])], s['id']))
    for m in scene.get('mechanisms', []):
        for part in m['parts']:
            for c in part['colliders']:
                centre = [a+b+d for a, b, d in zip(m['placement'], part['position'], c['position'])]
                boxes.append(([a-h for a, h in zip(centre, c['half_extents'])],
                              [a+h for a, h in zip(centre, c['half_extents'])], part['id']))
    return boxes


def overlap(a, b, margin=.002):
    return all(a[0][k] < b[1][k] - margin and b[0][k] < a[1][k] - margin for k in (0, 2))


def rest(row, supports):
    """Resting height of a prop on the highest support under its base below its nominal home."""
    home = row['home']
    base = [b for b in world_boxes(row, [home[0], 0., home[2]])
            if b[0][1] < 1e-4]                       # parts that touch the prop's own base plane
    best, owner = None, None
    for lo, hi, ident in supports:
        if hi[1] <= home[1] + .03 and any(overlap((lo, hi), b) for b in base):
            if best is None or hi[1] > best:
                best, owner = hi[1], ident
    if best is None:
        raise SystemExit(f'no support under {row["id"]} at {home}')
    return best + CLEARANCE_M, owner


def stand_point(row):
    area = row['area']
    if row['container'] in CONTAINER_STANDS:
        return CONTAINER_STANDS[row['container']]
    x, z = STANDS[area]
    return x, row['home'][2] if z is None else z


def local(row, position, world):
    return r(turn([w - p for w, p in zip(world, position)], -row['yaw_deg']), 4)


def grasp_zones(row):
    return [z for z in row['zones'] if z.get('grip')]


def side_zones(row, position):
    """(right hand zone, left hand zone) for a two-handed lift, seen from the stand point."""
    sx, sz = stand_point(row)
    facing = [position[0] - sx, position[2] - sz]
    norm = math.hypot(*facing)
    right = turn([-facing[1]/norm, 0, facing[0]/norm], -row['yaw_deg'])
    sides = [z for z in grasp_zones(row) if z['type'] in ('segment', 'point')
             and (z['id'].startswith('edge_') or z['id'].startswith('rim_'))]

    def centre(z):
        return z['center'] if 'center' in z else [(a+b)/2 for a, b in zip(z['a'], z['b'])]
    score = lambda z: centre(z)[0]*right[0] + centre(z)[2]*right[2]
    return max(sides, key=score)['id'], min(sides, key=score)['id']


def touch(joint, zone, timeout=9):
    return {'kind': 'touch', 'joints': [joint], 'zone': zone, 'window_s': [0, timeout],
            'min_frames': 3, 'tolerance_m': .08}


def interactions(row, position, seated):
    label = row['label'].lower()
    where = WHERE[row['area']]
    approach = {} if seated else {'stand_at': {'zone': 'approach'}}
    if row['id'] in TWO_HANDED:
        right, left = side_zones(row, position)
        pick = {'id': 'reach', 'prompt': f'A person reaches forward with both hands, grips the {label} '
                f'{where} by its sides and lifts it in front of their body.', **approach,
                'relations': [touch('RightHand', right), touch('LeftHand', left)],
                'transition': {'kind': 'attach', 'anchors': [{'joint': 'RightHand', 'zone': right},
                                                              {'joint': 'LeftHand', 'zone': left}]},
                'timeout_s': 10}
        put = {'id': 'return', 'prompt': f'A person holding a {label} in both hands lowers it {where} '
               'and lets go with both hands.', **approach,
               'relations': [touch('RightHand', '@home/'+right), touch('LeftHand', '@home/'+left)],
               'transition': {'kind': 'release'}, 'timeout_s': 10}
    else:
        zone = grasp_zones(row)[0]['id']
        pick = {'id': 'reach', 'prompt': f'A person reaches out with one hand and picks up the {label} '
                f'{where}, lifting it close to their body.', 'hands': 'either', **approach,
                'relations': [touch('RightHand', zone)],
                'transition': {'kind': 'attach', 'anchors': [{'joint': 'RightHand', 'zone': zone}]},
                'timeout_s': 10}
        put = {'id': 'return', 'prompt': f'A person holding a {label} in one hand puts it back {where} '
               'and lowers their empty hand.', 'hands': 'either', **approach,
               'relations': [touch('RightHand', '@home/'+zone)],
               'transition': {'kind': 'release'}, 'timeout_s': 10}
    result = [{'id': 'pick_up', 'phases': [pick]}, {'id': 'set_down', 'phases': [put]}]
    for prop, ident, target, support, verb in PLACE_ON:
        if prop == row['id']:
            result.append({'id': ident, 'phases': [{
                'id': 'place', 'prompt': f'A person holding a {label} in one hand {verb} in front of them, '
                'then lowers their empty hand.', 'hands': 'either', **approach,
                'relations': [touch('RightHand', f'{target}/{support}')],
                'transition': {'kind': 'release', 'onto': f'{target}/{support}'}, 'timeout_s': 10}]})
    return result


def covering_parts(scene, row, position):
    """The door or drawer parts that must be open to reach a prop: its drawer, or each door of
    its cabinet whose closed panel covers the prop (panel span against the prop's world box)."""
    container = row['container']
    if container is None:
        return []
    for m in scene.get('mechanisms', []):
        jointed = [p for p in m['parts'] if p.get('joint')]
        if any(p['id'] == container for p in jointed):
            return [container]
        if m['id'] != container:
            continue
        boxes = world_boxes(row, position)
        lo = [min(b[0][k] for b in boxes) for k in range(3)]
        hi = [max(b[1][k] for b in boxes) for k in range(3)]
        covering = []
        for part in jointed:
            centres = [[a+b+c for a, b, c in zip(m['placement'], part['position'], col['position'])]
                       for col in part['colliders']]
            plo = [min(c[k] - col['half_extents'][k] for c, col in zip(centres, part['colliders'])) for k in range(3)]
            phi = [max(c[k] + col['half_extents'][k] for c, col in zip(centres, part['colliders'])) for k in range(3)]
            # The panel's two long axes; its thickness axis faces the room.
            span = sorted(range(3), key=lambda k: phi[k] - plo[k])[1:]
            if all(lo[k] < phi[k] and plo[k] < hi[k] for k in span):
                covering.append(part['id'])
        if not covering:
            raise SystemExit(f'no door of {container} covers {row["id"]}')
        return covering
    return []                      # a loose container (the fruit bowl) has nothing to open


def smart_primitive(row, support_owner, opens):
    """Object-state contract for the planner (MINI-SIMS-PLAN gate G1, item 4)."""
    home = {'on': support_owner}
    if row['container'] is not None:
        home['inside'] = row['container']
    return {'family': row['family'], 'area': row['area'], 'home': home,
            'hands': 'both' if row['id'] in TWO_HANDED else 'either',
            # Every listed part must be open first (a door, or the drawer the prop lies in).
            'requires_open': opens,
            'actions': {'pick_up': {'pre': {'at': 'home', 'hand': 'free', 'open': opens},
                                    'effect': {'in_hand': True}},
                        'set_down': {'pre': {'in_hand': True, 'open': opens}, 'effect': {'at': 'home'}}},
            'affords': row['affords']}


def scene_prop(row, position, scene_owner, seated):
    stand_x, stand_z = stand_point(row)
    approach = local(row, position, [stand_x, 0., stand_z])
    zones = [{'id': 'approach', 'type': 'point', 'center': approach, 'radius': .25}] + row['zones']
    obj = {'id': row['id'], 'label': row['label'], 'position': r(position, 5),
           'half_extents': row['half_extents'], 'color': [.6, .6, .6], 'yaw_deg': row['yaw_deg'],
           'dynamic': True,
           'parts': [{'position': c['position'], 'half_extents': c['half_extents'], 'cylinder': c['cylinder']}
                     for c in row['colliders']],
           'approach': approach, 'grasp': row['grasp'], 'seat': None, 'surface': None,
           'zones': zones, 'interactions': interactions(row, position, seated)}
    prop = {'object': obj, 'geometry': row['geometry'], 'sha256': row['sha256'], 'mass_kg': row['mass_kg']}
    if row['id'] in REPLACES_NODES:
        prop['replaces_nodes'] = REPLACES_NODES[row['id']]
    return prop


def trim_desk_accessories(scene):
    """The baked keyboard, mouse, mat, notebook and pen share one static box. The notebook and pen
    become loose props, so the box keeps only the keyboard, mouse and mat footprint (the mouse
    ends at z = -2.832); otherwise the loose props would start inside a fixed collider."""
    solid = next(s for s in scene['solids'] if s['id'] == 'workspace_accessories')
    lo = [a-b for a, b in zip(solid['position'], solid['half_extents'])]
    hi = [a+b for a, b in zip(solid['position'], solid['half_extents'])]
    assert hi[2] > -2.30, 'desk accessories already trimmed'
    hi[2] = -2.82
    solid['position'] = r([(a+b)/2 for a, b in zip(lo, hi)], 4)
    solid['half_extents'] = r([(b-a)/2 for a, b in zip(lo, hi)], 4)


def penetration(a, b):
    return min(min(a[1][k], b[1][k]) - max(a[0][k], b[0][k]) for k in range(3))


def place(scene, rows):
    """Rest each row on the package's colliders, in manifest order (supports before stacks)."""
    if any(row['id'] in REPLACES_NODES for row in rows):
        trim_desk_accessories(scene)
    supports = scene_boxes(scene)
    placed, report = [], {}
    for row in rows:
        y, owner = rest(row, supports)
        position = [row['home'][0], y, row['home'][2]]
        for lo, hi in world_boxes(row, position):
            for other in supports:
                depth = penetration((lo, hi), other)
                if depth > .001:
                    raise SystemExit(f'{row["id"]} starts {depth*1000:.1f} mm inside {other[2]}')
        placed.append(scene_prop(row, position, owner, seated=row['area'] == 'desk'))
        supports += [(lo, hi, row['id']) for lo, hi in world_boxes(row, position)]
        report[row['id']] = {'rests_on': owner, 'y': round(y, 4),
                             'smart_primitive': smart_primitive(row, owner, covering_parts(scene, row, position))}
    return placed, report


def manifest():
    return json.loads(MANIFEST.read_text())


def add_open_surface_props(scene):
    """Desk, island and hob props for a package whose kitchen storage is baked shut."""
    rows = [row for row in manifest()['props'] if row['area'] in OPEN_AREAS]
    placed, report = place(scene, rows)
    scene.setdefault('props', []).extend(placed)
    return report


def main():
    scene = json.loads((SCENE / 'scene-entry-door.json').read_text())
    scene['id'] = scene['id'].replace('-entry-door', '') + '-household'
    placed, report = place(scene, manifest()['props'])
    scene.setdefault('props', []).extend(placed)
    scene['cameras'] += [
        {'id': 'household-kitchen', 'position': [-2.75, 1.85, -2.35], 'look_at': [-5.0, 1.05, -0.2], 'fov_deg': 62},
        {'id': 'household-desk', 'position': [.70, 1.45, -2.55], 'look_at': [1.45, .80, -3.0], 'fov_deg': 55}]
    (SCENE / 'scene-household.json').write_text(json.dumps(scene, indent=2) + '\n', newline='\n')
    affordances = {'schema_version': 1, 'scene': 'scene-household.json', 'props': report}
    (MANIFEST.parent / 'smart-primitives.json').write_text(json.dumps(affordances, indent=1) + '\n',
                                                         newline='\n')
    print('wrote scene-household.json with', len(placed), 'household props')


if __name__ == '__main__':
    main()
