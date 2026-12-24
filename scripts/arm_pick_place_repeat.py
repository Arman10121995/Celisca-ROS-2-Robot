#!/usr/bin/env python3
"""Move one object back and forth between two supports, to a new random target each time.

Every cycle starts from wherever the previous one left the object, so the
grasp sees a new position and heading each time. The targets come from a
seed: an offset from the support's centre and a turn of the held object.
Fixed-base arms only. Prints one JSON report; the exit code is 0 when every
cycle passed.

A cycle passes when the pick-place node's own checks pass and the object
rests within ``--max-error`` of the requested point and ``--max-heading``
of the requested heading (``--round`` skips the heading). A refused plan
counts as a failed cycle, and the next target is tried. A task that fails
after the arm has moved ends the run.
"""
import argparse
import json
import math
import random
import sys
import time

import rclpy
from std_msgs.msg import Empty, String

from arm_pick_place_check import move_home


def targets(seed, cycles, spread, turn, supports):
    """(support, [dx, dy] m, turn rad) for each cycle; the same seed gives the same list."""
    source = random.Random(seed)
    return [(supports[index % len(supports)],
             [round(source.uniform(-spread, spread), 4) for _ in range(2)],
             round(source.uniform(-turn, turn), 4)) for index in range(cycles)]


def yaw_of(quaternion):
    w, x, y, z = quaternion
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def placement(result):
    """(distance m, heading error rad) between the planned and the final pose, by simulator truth."""
    plan = result.get('plan') or {}
    release = next((s for s in reversed(result.get('stages') or []) if s.get('stage') == 'retreat'), {})
    if 'final_pose' not in release or 'place_centre' not in plan:
        return None, None
    error = math.dist(release['final_pose'][:2], plan['place_centre'][:2])
    heading = yaw_of(release['final_orientation']) - yaw_of(plan['place_orientation'])
    return error, abs(math.atan2(math.sin(heading), math.cos(heading)))


def judge(result, max_error, max_heading, ignore_heading=False):
    error, heading = placement(result)
    return bool(result.get('passed') is True and error is not None and error <= max_error
                and (ignore_heading or heading <= max_heading))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--robot', default='asset_franka_panda_panda', help='profile whose articulation Home is used')
    ap.add_argument('--object', default='pickup_cube')
    ap.add_argument('--supports', nargs=2, default=['place_table', 'pickup_table'], help='first target, then the other')
    ap.add_argument('--cycles', type=int, default=10)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--spread', type=float, default=0.08, help='largest offset from the support centre per axis, m')
    ap.add_argument('--turn', type=float, default=45., help='largest turn of the held object, degrees')
    ap.add_argument('--max-error', type=float, default=0.01, help='m')
    ap.add_argument('--max-heading', type=float, default=5., help='degrees')
    ap.add_argument('--round', action='store_true', help='the object has no heading to judge')
    ap.add_argument('--ready-timeout', type=float, default=180.0)
    ap.add_argument('--task-timeout', type=float, default=300.0)
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node('arm_pick_place_repeat')
    state = {}
    node.create_subscription(String, '/pick_place/state', lambda m: state.update(json.loads(m.data)), 10)
    request = node.create_publisher(String, '/pick_place/request', 1)
    heartbeat = node.create_publisher(Empty, '/molar/articulation/heartbeat', 1)
    report = dict(object=args.object, seed=args.seed, spread_m=args.spread, turn_deg=args.turn,
                  max_error_m=args.max_error, max_heading_deg=None if args.round else args.max_heading, cycles=[])
    end = time.monotonic() + args.ready_timeout
    while time.monotonic() < end and args.object not in state.get('objects', []):
        rclpy.spin_once(node, timeout_sec=0.2)
    if args.object not in state.get('objects', []):
        report.update(passed=False, error='object never seen', state=state)
        print(json.dumps(report, indent=1))
        return 1
    report['home_reached'] = move_home(node, args.robot, heartbeat)
    time.sleep(1.0)
    for support, offset, turn in targets(args.seed, args.cycles, args.spread, math.radians(args.turn), args.supports):
        previous = state.get('last_result')
        request.publish(String(data=json.dumps(dict(object=args.object, support=support, place_offset=offset,
                                                    place_turn=turn))))
        end = time.monotonic() + args.task_timeout
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if state.get('last_result') != previous and state.get('phase') == 'idle':
                break
        result = state.get('last_result') or {}
        fresh = state.get('phase') == 'idle' and result != previous
        error, heading = placement(result) if fresh else (None, None)
        cycle = dict(support=support, place_offset=offset, place_turn=turn,
                     passed=fresh and judge(result, args.max_error, math.radians(args.max_heading), args.round),
                     error_m=None if error is None else round(error, 4),
                     heading_error_deg=None if heading is None else round(math.degrees(heading), 2),
                     message=state.get('message'), result=result if fresh else None)
        report['cycles'].append(cycle)
        print('%d/%d %s %s' % (len(report['cycles']), args.cycles, 'pass' if cycle['passed'] else 'FAIL',
                               cycle['message']), file=sys.stderr, flush=True)
        if not fresh or (not result.get('passed') and result.get('stages')):
            break
        time.sleep(1.0)
    report['completed'] = sum(c['passed'] for c in report['cycles'])
    report['passed'] = report['completed'] == args.cycles
    print(json.dumps(report, indent=1))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
