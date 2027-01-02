#!/usr/bin/env python3
"""Replan every recorded PyBullet cycle of the 2F-140 without and with the gentle carry.

Prints the largest lean of the hand between lift and support, the carry time, and the tilt the part
really had at the end of that carry in the recorded round. Run from the workspace root:
carry_tilt.py box cube offset arch. The camera receipt has no such
traces."""
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from robot_lab_adapter.legged_training import _package_map
from robot_lab_mujoco.arm_pick_place import (ArmScene, ArmSpec, Box, CompoundPayload, MeshObstacle, PlanningError,
                                             from_box_frame, plan_pick_place, synchronised)
from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
from robot_lab_utils.installed_assets import installed_profiles
from robot_lab_utils.sdf_world import extract_dynamic_bodies, extract_static_shapes, uri_resolver
from robot_lab_utils.urdf_articulation import grip_aperture_samples

MAPS = dict(box='wide', cube='lab', offset='offset', arch='compound_arch')
ROUND = Path(__file__).parent.parent / 'r57-pybullet-torsion-2026-12-31' / 'results'
GENTLE = dict(carry_ramp_s=.5, carry_max_tilt_deg=5.)


def payload(world, compound):
    body = extract_dynamic_bodies(world, resolve_mesh=uri_resolver())[0]
    if not compound:
        return Box(body['name'], body['position'], body['orientation'], body['shape']['size'])
    parts = []
    for shape in body['shapes']:
        name = shape.get('collision_name', body['name'])
        if shape['type'] == 'mesh':
            parts.append(MeshObstacle.from_sdf(name, shape))
            continue
        size = list(shape['size'])
        if shape['type'] == 'cylinder':
            size = [2 * size[0], 2 * size[0], size[1]]
        parts.append(Box(name, shape['position'], shape['orientation'], size, shape['type']))
    post = [p.name for p in parts].index('pinch_post')
    item = CompoundPayload(body['name'], body['position'], body['orientation'], (), 'compound', parts=tuple(parts),
                           grasp_index=post)
    item.size = [item.half_extent(a) + item.half_extent(-a) for a in np.eye(3)]
    return item


def lean(scene, route):
    values = []
    for a, b in zip(route, route[1:]):
        for share in np.linspace(0., 1., 41):
            scene.set_joints({n: a[n] + (b[n] - a[n]) * share for n in a})
            values.append(math.degrees(math.acos(min(1., -scene.tcp()[1][2, 2]))))
    return max(values)


def main(cases):
    profile = installed_profiles('robots')['asset_robotiq140_fer']
    urdf = Path(profile['xacro']).read_text()
    mjcf = _build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='r')
    print('case  cycle  round   hand lean old -> new      carry old -> new      part tilt in the round')
    for case in cases:
        name = 'arm_pick_place_' + MAPS[case]
        world = 'src/robot_lab_maps/maps/%s/worlds/%s.world' % (name, name)
        item = payload(world, case in ('arch', 'offset'))
        static, _ = extract_static_shapes(world, lambda u, b: '', exclude_dynamic=True)
        tables = [Box(s['model'], s['position'], s['orientation'], s['size']) for s in static if s['type'] == 'box']
        cycles = json.loads((ROUND / (case + '.json')).read_text())['cycles']
        found = []
        for extra in ({}, GENTLE):
            plain = {k: v for k, v in profile['pick_place'].items() if k not in GENTLE}
            spec = ArmSpec.from_config(dict(plain, **extra))
            spec.aperture = grip_aperture_samples(profile['articulation'], spec.finger_joints[0])
            home = {n: profile['articulation']['home'][n] for n in spec.arm_joints}
            scene, current, rows = ArmScene(mjcf, spec, tables, item, held={}), home, []
            for cycle in cycles:
                first = cycle['result']['trace'][0]['object']
                support = scene.obstacles[cycle['support']]
                try:
                    plan = plan_pick_place(scene, current, item.at_pose(first[:3], first[3:]), support, seeds=[home],
                                           place_xy=from_box_frame(support, cycle.get('place_offset', [0, 0])),
                                           turn=cycle.get('place_turn', 0.))
                except PlanningError as error:
                    rows.append(None)
                    print('%s %d: %s' % (case, len(rows), str(error)[:150]))
                    scene.detach()
                    continue
                stages = {s['stage']: s['waypoints'] for s in plan['stages']}
                carry = stages['over_support']
                seconds = len(synchronised(carry, stages['lift'][-1], .3, .1, ramp=spec.carry_ramp_s)) / 10
                rows.append((lean(scene, stages['lift'][-1:] + carry), seconds))
                current = plan['stages'][-1]['waypoints'][-1]
                scene.detach()
            found.append(rows)
        for number, (cycle, old, new) in enumerate(zip(cycles, *found), 1):
            held = [s['object'] for s in cycle['result']['trace'] if s['stage'] == 'over_support']
            end = Rotation.from_quat([*held[-1][4:], held[-1][3]]).as_matrix()[2, 2] if held else 1.
            if old and new:
                print('%-7s %2d   %s   %5.1f -> %4.1f deg   %5.1f -> %5.1f s   %5.1f deg' % (
                    case, number, 'pass' if cycle['passed'] else 'FAIL', old[0], new[0], old[1], new[1],
                    math.degrees(math.acos(min(1., end)))), flush=True)


if __name__ == '__main__':
    main(sys.argv[1:] or list(MAPS))
