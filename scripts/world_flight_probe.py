#!/usr/bin/env python3
"""Fly a PX4 drone once through each installed world and land on its floor (V5).

Two steps, so that no goal is chosen after seeing a flight:

- ``--choose goals.json`` picks a goal per world from the static collision
  scene alone. Candidates lie 6, 4.5, 3 or 2 m from the spawn in eight
  directions, 1.5 m above the floor. A goal needs a level floor under the
  landing gear at the height of the spawn's floor, ``CLEAR_M`` of free space,
  and a route from above the spawn that the lab's planner finds. At the
  longest distance that has one, a goal without a straight free line to it is
  preferred.
- ``--goals goals.json --output DIR`` flies them with the flight sequence of
  ``terrain_flight_probe.py``: takeoff check, takeoff, planned route, landing
  under the goal.

A flight passes when the landing is confirmed within ``LANDED_M`` of the goal,
the vehicle stands on its gear (height within ``STAND_M`` and tilt under
``LEVEL_DEG``) and its centre never came closer to the static geometry than
``HULL_M`` between the end of the takeoff and the start of the landing. Poses
come from the simulator (``/px4/odometry_truth``).

One simulation at a time; source the workspace first.
"""
import argparse
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from probe_flight_spawns import FEET_ABOVE_SPAWN_M, x500_site  # noqa: E402
from terrain_flight_probe import fly  # noqa: E402

ALTITUDE_M = 1.5
DISTANCES_M = (6., 4.5, 3., 2.)
PLANNER_RADIUS_M = .7      # px4_planning's vehicle radius
CLEAR_M = .9
REST_HEIGHT_M = .24        # base_link above the floor the gear stands on
# From the centre to the outermost rotor tip of the Iris: |(0.1515, 0.245)| + 0.12 m.
HULL_M = .41
LANDED_M, STAND_M, LEVEL_DEG = .5, .05, 5.


def load_scene(profile):
    from ament_index_python.packages import get_package_share_directory
    from robot_lab_utils.aerial_planning import StaticScene
    gazebo = profile['gazebo']
    return StaticScene(Path(get_package_share_directory(gazebo.get('world_package', 'robot_lab_maps')))
                       / gazebo['world_path'])


def floor_height(scene, x, y, z):
    """Height of the floor under feet at (x, y, z), or None where they would not stand level and free."""
    from robot_lab_utils.aerial_takeoff import spawn_support
    support = spawn_support(scene, x, y, z)
    heights = [row['support_m'] for row in support['points']]
    if support['embedded'] or support['unsupported'] or max(heights) - min(heights) > .005:
        return None
    return max(heights)


def choose(scene, x, y, z):
    """Goal of this world: dict(x, y, floor, distance, heading, direct), or the reason for none."""
    from robot_lab_utils.aerial_planning import plan
    feet = z + FEET_ABOVE_SPAWN_M
    ground = floor_height(scene, x, y, feet)
    if ground is None:
        return dict(error='the spawn is not on a level floor')
    start = (x, y, ground + ALTITUDE_M)
    if scene.clearance(start) <= PLANNER_RADIUS_M:
        return dict(floor=ground, error='no room %.1f m above the spawn' % ALTITUDE_M)
    for distance in DISTANCES_M:
        direct = None
        for heading in range(0, 360, 45):
            gx, gy = (v + distance * f(math.radians(heading)) for v, f in ((x, math.cos), (y, math.sin)))
            goal = (gx, gy, ground + ALTITUDE_M)
            if scene.clearance(goal) <= CLEAR_M:
                continue
            under = floor_height(scene, gx, gy, feet)
            if under is None or abs(under - ground) > .02:
                continue
            try:
                _, details = plan(scene, start, goal, radius=PLANNER_RADIUS_M, timeout=10.)
            except (TimeoutError, ValueError):
                continue
            row = dict(x=round(gx, 3), y=round(gy, 3), floor=round(ground, 4), distance=distance, heading=heading,
                       direct=details['method'] == 'direct checked segment')
            if not row['direct']:
                return row
            direct = direct or row
        if direct:
            return direct
    return dict(floor=ground, error='no goal with a level floor, free space and a route')


def judge(result, truth, scene, goal):
    """Add the world-flight verdict to a flight's result."""
    marks = result.get('marks_s', {})
    rows = np.array(truth) if truth else np.empty((0, 7))
    if 'airborne' in marks and 'land' in marks:
        air = rows[(rows[:, 0] >= marks['airborne']) & (rows[:, 0] <= marks['land'])]
        gaps = [scene.clearance(row[1:4]) for row in air[::4]]      # five samples per second
        result['min_scene_clearance_m'] = round(float(min(gaps)), 3)
        result['min_scene_clearance_at'] = [round(float(v), 2) for v in air[::4][int(np.argmin(gaps)), 1:4]]
    if 'landed' in marks:
        x, y, z, roll, pitch = rows[-1, 1:6]
        result['landed_error_m'] = round(math.dist((x, y), (goal['x'], goal['y'])), 3)
        result['landed_height_error_m'] = round(z - goal['floor'] - REST_HEIGHT_M, 4)
        result['landed_tilt_deg'] = round(math.degrees(math.hypot(roll, pitch)), 2)
    result['passed'] = bool(
        not result.get('error') and 'landed' in marks and result.get('min_scene_clearance_m', -1.) >= HULL_M
        and result['landed_error_m'] <= LANDED_M and abs(result['landed_height_error_m']) <= STAND_M
        and result['landed_tilt_deg'] <= LEVEL_DEG)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('maps', nargs='*', help='map ids (default: every world of goals.json)')
    parser.add_argument('--choose', type=Path, help='write the goals of the named maps to this file and exit')
    parser.add_argument('--goals', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--robot', default='px4_iris')
    parser.add_argument('--simulator', default='mujoco')
    parser.add_argument('--timeout', type=float, default=300.)
    args = parser.parse_args()
    if not args.choose and not (args.goals and args.output):
        parser.error('give --choose FILE, or --goals FILE and --output DIR')
    from ament_index_python.packages import get_package_share_directory
    profiles = yaml.safe_load((Path(get_package_share_directory('robot_lab_bringup'))
                               / 'config' / 'sim_maps.yaml').read_text())['maps']
    if args.choose:
        goals = {}
        for name in args.maps:
            x, y, z, _ = x500_site(profiles[name])
            goals[name] = dict(spawn=[x, y, z], **choose(load_scene(profiles[name]), x, y, z))
            print(name, goals[name], flush=True)
            args.choose.write_text(json.dumps(goals, indent=1) + '\n')
        return 0
    goals = json.loads(args.goals.read_text())
    names = args.maps or [name for name, goal in goals.items() if 'error' not in goal]
    args.output.mkdir(parents=True, exist_ok=True)
    import rclpy
    rclpy.init()
    passed = 0
    try:
        for name in names:
            goal = goals[name]
            x, y, z = goal['spawn']
            flight = SimpleNamespace(
                terrain=name, robot=args.robot, simulator=args.simulator, x=x, y=y, via=0., distance=goal['distance'],
                altitude=ALTITUDE_M, timeout=args.timeout,
                launch_arguments=['spawn_x:=%g' % x, 'spawn_y:=%g' % y, 'spawn_z:=%g' % z])
            truth = []
            result = fly(flight, goal['heading'], lambda *_, floor=goal['floor']: floor, args.output / (name + '.log'),
                         truth)
            result = judge(result, truth, load_scene(profiles[name]), goal)
            (args.output / (name + '.json')).write_text(json.dumps(
                dict(map=name, robot=args.robot, simulator=args.simulator, chosen=goal, **result), indent=1) + '\n')
            passed += result['passed']
            print(name, {k: v for k, v in result.items() if k not in ('trace', 'phases', 'command', 'routes')},
                  flush=True)
    finally:
        rclpy.shutdown()
    print('%d of %d flights passed' % (passed, len(names)))
    return 0 if passed == len(names) else 1


if __name__ == '__main__':
    raise SystemExit(main())
