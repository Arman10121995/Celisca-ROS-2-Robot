#!/usr/bin/env python3
"""Probe where the X500's landing gear stands in every installed world (V5).

For each sim_maps profile the registry offers to aerial robots, the X500 spawn is resolved as the launch resolves
it: ``flight_spawn`` x/y/z when present, otherwise the map spawn's x/y at
z = 0.  The selected world's static collision scene (the one the takeoff
check uses) is ray-cast vertically under the centre and the four feet.

A world fails when geometry sits inside the takeoff check's unswept support
band above the feet (the small_warehouse fault of 2026-11-28), when a foot
has nothing beneath it, or when every foot hangs more than the band above
its support.  Static geometry only: it does not replace a flight.

usage: probe_flight_spawns.py --output report.json [map ...]
"""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

from robot_lab_utils.aerial_planning import StaticScene
from robot_lab_utils.aerial_takeoff import spawn_support

# base_link is aligned 0.24 m above the spawn and the feet sit 0.227 m below
# it (aerial_takeoff.SUPPORT_BAND_M note), so the feet start 13 mm up.
FEET_ABOVE_SPAWN_M = .013


def x500_site(profile):
    flight = profile.get('flight_spawn') or {}
    spawn = profile.get('spawn') or {}
    x = float(flight.get('x', spawn.get('x', 0.)))
    y = float(flight.get('y', spawn.get('y', 0.)))
    z = float(flight['z']) if flight else 0.
    return x, y, z, bool(flight)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('maps', nargs='*')
    options = parser.parse_args()
    profiles = yaml.safe_load((Path(get_package_share_directory('robot_lab_bringup'))
                               / 'config' / 'sim_maps.yaml').read_text())['maps']
    names = options.maps or sorted(profiles)
    registry = yaml.safe_load((Path(get_package_share_directory('robot_lab_registry'))
                               / 'config' / 'environments.yaml').read_text())
    aerial = {entry['id'] for entry in registry if 'aerial' in (entry.get('supported_robot_classes') or [])}
    rows = {}
    for name in names:
        profile = profiles[name]
        gazebo = profile.get('gazebo') or {}
        x, y, z, flight = x500_site(profile)
        row = dict(spawn=[x, y, z], flight_spawn=flight)
        try:
            world = Path(get_package_share_directory(gazebo.get('world_package', 'robot_lab_maps'))) / gazebo['world_path']
            scene = StaticScene(world)
            flight_spawn = profile.get('flight_spawn') or {}
            if flight_spawn.get('pad_width') is not None:
                # px4_sitl_runtime.prepare_world adds this box to the world it
                # launches; the installed world file does not contain it.
                top, width, base = (float(flight_spawn[k]) for k in ('z', 'pad_width', 'pad_base_z'))
                scene.shapes.append(dict(type='box', model='robot_lab_takeoff_pad', rotation=np.eye(3),
                                         position=np.array([x, y, (base+top)/2]), size=[width, width, top-base]))
                row['takeoff_pad'] = dict(top_m=top, base_m=base, width_m=width)
            result = spawn_support(scene, x, y, z+FEET_ABOVE_SPAWN_M)
            bad = result['embedded'] or result['unsupported'] or result['floating']
            # Worlds the registry does not offer to aerial robots are recorded, not judged.
            row.update(result, aerial=name in aerial,
                       verdict=('fail' if bad else 'pass') if name in aerial else 'not_aerial')
        except Exception as exc:  # an unreadable scene is reported, never passed
            row.update(verdict='error', error='%s: %s' % (type(exc).__name__, exc))
        rows[name] = row
        print('%-28s %-5s %s' % (name, row['verdict'], row.get('error') or 'gap %s m%s' % (
            row['max_gap_m'], ', embedded' if row['embedded'] else '')), flush=True)
    summary = {verdict: sorted(n for n, r in rows.items() if r['verdict'] == verdict)
               for verdict in ('pass', 'fail', 'error', 'not_aerial')}
    options.output.write_text(json.dumps(dict(
        schema='robot_lab.flight_spawn_probe.v1', feet_above_spawn_m=FEET_ABOVE_SPAWN_M,
        scope='Static selected-world collision geometry under the X500 feet; flights qualify takeoff',
        summary=summary, maps=rows), indent=1))
    return 1 if summary['fail'] or summary['error'] else 0


if __name__ == '__main__':
    raise SystemExit(main())
