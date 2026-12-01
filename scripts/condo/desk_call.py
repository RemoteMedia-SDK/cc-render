"""Desk video-call staging package: scene-lightmap.json plus a seatable desk chair and a webcam view.

The baked workspace chair (workspace_furniture.chair(): origin at runtime x 0.58, front facing +x
toward the desk and monitor) leaves ~0.34 m to the desk edge (x 1.17), too little to stand in front
of the seat. The chair becomes a fixed seat prop that moves the same baked node 0.33 m back from
the desk (SceneProp.moves_node), so no mesh or texture is duplicated. Seat keypoints follow the
starter office chair (src/cc_render/office/starter.json): object-local front is +z, yaw 90 turns
it to +x. Chair dimensions follow dining_furniture.dining_chair().

    python scripts/condo/desk_call.py
"""
import json
from pathlib import Path

SCENE = Path(__file__).resolve().parents[2] / 'scenes/toronto_condo'
NODE = 'Workspace detail curved upholstered desk chair'
# Chair origin 0.58 -> 0.03; ~0.89 m between seat front and desk edge. At 0.33 m (~0.67 m) the
# approach point sat in a slot 0.29 m from the seat and 0.38 m from the desk; the planned walk in
# came within 0.22 m of furniture and the body model raised her left arm into it (motion journal).
PULL_BACK_M = 0.55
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


def main():
    scene = json.loads((SCENE / 'scene-lightmap.json').read_text())
    scene['id'] += '-desk-call'
    solids = {s['id']: s for s in scene['solids']}
    scene.setdefault('props', []).append(chair_prop(solids['workspace_chair']))
    # West face of the desk, in the free space in front of the chair.
    desk = solids['workspace_desk']
    desk['approach'] = [-0.62, -desk['position'][1], 0.0]
    # Laptop-style webcam on top of the monitor (housing top y 1.415, screen face x ~1.55),
    # aimed at a seated head over the re-placed chair.
    scene['cameras'].append({'id': 'webcam', 'position': [1.53, 1.42, -3.15],
                             'look_at': [0.12, 1.12, -3.19], 'fov_deg': 40.0})
    # Call lighting. The desk lamp (240 lm, behind the monitor) leaves a seated face dark at the
    # clear-weather exposure. A soft cool glow from the screen, as during a video call, plus a
    # soft warm-neutral key above and beside the webcam (a ring light or window bounce).
    scene['point_lights'] += [
        {'id': 'call_monitor_glow', 'position': [1.48, 1.12, -3.15], 'color_srgb': [0.86, 0.91, 1.0],
         'lumens': 260.0, 'range_m': 1.8, 'radius_m': 0.25, 'shadows': False, 'diffuser': None},
        {'id': 'call_key_light', 'position': [1.2, 1.7, -2.6], 'color_srgb': [1.0, 0.94, 0.86],
         'lumens': 900.0, 'range_m': 3.2, 'radius_m': 0.35, 'shadows': False, 'diffuser': None},
    ]
    out = SCENE / 'scene-desk-call.json'
    out.write_text(json.dumps(scene, indent=2) + '\n')
    print('wrote', out)


if __name__ == '__main__':
    main()
