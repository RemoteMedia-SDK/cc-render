"""Stage the condo for an interruptible home routine and a seated video call.

    python scripts/condo/desk_call.py
"""
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).parent))
from household_scene import add_open_surface_props

SCENE = Path(__file__).resolve().parents[2] / 'scenes/toronto_condo'
NODE = 'Workspace detail curved upholstered desk chair'
# The approach comes from the open end of the desk, so the chair can stay tucked in.
PULL_BACK_M = 0.18
SEAT_TOP_M = 0.4875         # seat box centre 0.445 + half height 0.0425
SEAT_FRONT_M = 0.255        # seat front edge, object-local +z from the chair origin
PELVIS_ABOVE_SEAT_M = 0.14  # as in the starter chair (pelvis 0.60, seat top 0.46)


def r(values):
    return [round(float(v), 4) for v in values]


def chair_prop(solid):
    cx, cy, cz = solid['position']
    hx, hy, hz = solid['half_extents']          # world: x = depth (faces +x), z = width
    position = [cx - PULL_BACK_M, cy, cz]
    rel = lambda x, y, z: r((x, y - cy, z))      # object-local, origin at the bounding-box centre
    keypoint = lambda role, p: {'role': role, 'position': p, 'rotation_xyzw': [0, 0, 0, 1]}
    approach = rel(0, 0, SEAT_FRONT_M + 0.30)
    pelvis = rel(0, SEAT_TOP_M + PELVIS_ABOVE_SEAT_M, 0.015)
    return {
        'object': {
            'id': 'workspace_chair', 'label': 'Desk chair',
            'position': r(position), 'half_extents': r((hz, hy, hx)), 'yaw_deg': 90.0,
            'color': [0.55, 0.5, 0.45],
            'parts': [
                {'position': rel(0, 0.445, 0.015), 'half_extents': [0.24, 0.0425, 0.24]},  # seat
                {'position': rel(0, 0.635, -0.21), 'half_extents': [0.22, 0.185, 0.03]},   # back
                *[{'position': rel(x, 0.2075, z), 'half_extents': [0.02, 0.2075, 0.02]}
                  for x in (-0.21, 0.21) for z in (-0.21, 0.21)],                           # legs
            ],
            'seat_surface_part': 0,
            'seat': pelvis,
            'approach': approach,
            'keypoints': {
                'approach': keypoint('approach', approach),
                'seat_pelvis': keypoint('seat_pelvis', pelvis),
                'seat_left_foot': keypoint('left_foot', rel(0.12, 0.08, SEAT_FRONT_M + 0.15)),
                'seat_right_foot': keypoint('right_foot', rel(-0.12, 0.08, SEAT_FRONT_M + 0.15)),
            },
        },
        'mass_kg': None,
        'replaces_solid': 'workspace_chair',
        'moves_node': NODE,
    }


def sofa_prop(solid):
    # World-aligned slabs measured on the baked "Living sofa 0" mesh. The cushion
    # slopes slightly, with its front seating surface at 0.60 m above the floor.
    cx, cy, cz = solid['position']
    def slab(y, z, half):
        return {'position': r((0, y - cy, z - cz)), 'half_extents': half}
    return {
        'object': {
            'id': solid['id'], 'label': 'Living room sofa', 'position': r((cx, cy, cz)),
            'half_extents': r(solid['half_extents']), 'color': [0.70, 0.65, 0.54],
            'parts': [slab(0.51, 2.31, [1.34, 0.09, 0.31]),
                      slab(0.75, 2.86, [1.43, 0.36, 0.13])],
            'approach': r((0, -cy, -1.12)), 'seat_surface_part': 0,
        },
        'mass_kg': None, 'replaces_solid': solid['id'], 'moves_node': 'Living sofa 0',
    }


def main():
    scene = json.loads((SCENE / 'scene-lightmap.json').read_text())
    scene['id'] += '-desk-call'
    solids = {s['id']: s for s in scene['solids']}
    chair = chair_prop(solids['workspace_chair'])
    scene.setdefault('props', []).extend([chair, sofa_prop(solids['living_sofa'])])
    # Loose, graspable desk set (notebook, pen, mug, coaster), island prep and hob cookware
    # (household_props.py). Fridge, drawer and cabinet contents need the articulated
    # package: see scene-household.json.
    add_open_surface_props(scene)
    # Approach the monitor from the aisle, already facing into the workstation.
    # Keeping this distinct from the chair's forward edge avoids walking into
    # the narrow slot and turning through 180 degrees in front of the seat.
    desk = solids['workspace_desk']
    desk['approach'] = r((chair['object']['position'][0] + 0.40 - desk['position'][0],
                         -desk['position'][1], 0.64))
    island = solids['island_cabinet']
    island['approach'] = r((island['half_extents'][0] + 0.50, -island['position'][1], 0))
    # The office follow camera keeps this high diagonal offset throughout the room.
    room = next(c for c in scene['cameras'] if c['id'] == 'workspace')
    room.update(position=[-1.65, 2.79, 1.65], look_at=[0, 1.05, 0], fov_deg=65)
    # Lens just in front of the display, near seated eye level. Aim below the
    # eyes to give the caller a head-and-shoulders frame with a little headroom.
    scene['cameras'].append({'id': 'webcam', 'position': [1.53, 1.26, -3.15],
                             'look_at': [chair['object']['position'][0] + 0.10, 1.11, -3.20],
                             'fov_deg': 32.0})
    # Call lighting. The desk lamp (240 lm, behind the monitor) leaves a seated face dark at the
    # clear-weather exposure. A soft cool glow from the screen, as during a video call, plus a
    # soft warm-neutral key above and beside the webcam (a ring light or window bounce).
    scene['point_lights'] += [
        {'id': 'call_monitor_glow', 'position': [1.48, 1.12, -3.15], 'color_srgb': [0.86, 0.91, 1.0],
         'lumens': 260.0, 'range_m': 1.8, 'radius_m': 0.25, 'shadows': False, 'diffuser': None},
        {'id': 'call_key_light', 'position': [1.2, 1.7, -2.6], 'color_srgb': [1.0, 0.94, 0.86],
         'lumens': 900.0, 'range_m': 3.2, 'radius_m': 0.35, 'shadows': False, 'diffuser': None},
    ]
    # The caller's webcam on the desk monitor. The room GLB's "Workspace detail monitor screen"
    # is a 4 mm slab centred at (1.674, 1.20, -3.15) whose front face (x = 1.672, 0.692 x 0.390 m)
    # faces the chair; its UVs are a cube unwrap, so the picture is a quad 1.5 mm in front of it,
    # leaving a thin black edge. About the luminance of an office monitor.
    scene['video_screens'] = [
        {'id': 'workspace_monitor', 'center': [1.6705, 1.2, -3.15], 'normal': [-1.0, 0.0, 0.0],
         'size_m': [0.68, 0.38], 'luminance_nits': 200.0},
    ]
    out = SCENE / 'scene-desk-call.json'
    out.write_text(json.dumps(scene, indent=2) + '\n')
    print('wrote', out)


if __name__ == '__main__':
    main()
