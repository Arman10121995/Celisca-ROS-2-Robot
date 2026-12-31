#!/usr/bin/env python3
"""Repeat camera-guided grasps on a fixed-base arm, each from a new object pose.

On most maps the workcell camera looks at the pickup table only. So the moves
come in pairs:

- away: the grasp is planned from the camera's estimate
  (``"pose_source": "rgbd"``) with the arm at Home, out of the camera's view;
- back: the object returns to a new random pose on the pickup table, planned
  from simulator truth.

Every move ends at Home, planned around the object just placed: a plain joint
target to Home swept the Panda's finger through the cube.

``--camera-both-ways`` plans the way back from the camera too. It needs a map
whose camera sees both tables, such as arm_pick_place_two_view.

Prints one JSON report. The exit code is 0 when every move passed. A move
passes under the rules of arm_pick_place_repeat.py; the heading is compared
modulo ``--symmetry`` equal turns, because the camera cannot tell the sides of a
cube apart. A move the pick-place node fails or refuses ends the run.
"""
import argparse
import json
import math
import sys
import time

import rclpy
from std_msgs.msg import Empty, String

from arm_pick_place_check import move_home
from arm_pick_place_repeat import placement, targets
from pick_place_receipt import matches_request


def judge(result, obj, support, source, max_error, max_heading, symmetry=1):
    """(passed, distance m, heading error rad) of one move, by simulator truth."""
    error, heading = placement(result)
    if error is None:
        return False, None, None
    step = 2 * math.pi / symmetry
    heading = abs(math.remainder(heading, step))
    return (matches_request(result, obj, support, source) and error <= max_error and heading <= max_heading,
            error, heading)


def pose_source(index, both_ways=False):
    """What move *index* is planned from: every other move goes back to the camera's support."""
    return 'rgbd' if both_ways or index % 2 == 0 else 'truth'


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--robot', required=True, help='profile whose articulation Home is used')
    ap.add_argument('--object', default='pickup_cube')
    ap.add_argument('--camera-support', default='pickup_table', help='the support the camera sees')
    ap.add_argument('--other-support', default='place_table')
    ap.add_argument('--pairs', type=int, default=10, help='camera-guided moves; each is followed by one back')
    ap.add_argument('--camera-both-ways', action='store_true', help='plan the moves back from the camera as well')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--spread', type=float, default=0.08, help='largest offset from the support centre per axis, m')
    ap.add_argument('--turn', type=float, default=45., help='largest turn of the held object, degrees')
    ap.add_argument('--symmetry', type=int, default=4, help='equal turns that leave the object looking the same')
    ap.add_argument('--max-error', type=float, default=0.01, help='m')
    ap.add_argument('--max-heading', type=float, default=5., help='degrees')
    ap.add_argument('--ready-timeout', type=float, default=180.0)
    ap.add_argument('--task-timeout', type=float, default=300.0)
    args = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node('arm_camera_pick_place_repeat')
    state, arm = {}, {}
    node.create_subscription(String, '/pick_place/state', lambda m: state.update(json.loads(m.data)), 10)
    node.create_subscription(String, '/molar/articulation/state', lambda m: arm.update(json.loads(m.data)), 10)
    request = node.create_publisher(String, '/pick_place/request', 1)
    command = node.create_publisher(String, '/molar/articulation/command', 1)
    heartbeat = node.create_publisher(Empty, '/molar/articulation/heartbeat', 1)
    report = dict(robot=args.robot, object=args.object, seed=args.seed, spread_m=args.spread, turn_deg=args.turn,
                  symmetry=args.symmetry, max_error_m=args.max_error, max_heading_deg=args.max_heading, moves=[])

    def ready():
        return args.object in state.get('objects', []) and args.object in state.get('rgbd_objects', []) \
            and 'rgbd' in state.get('pose_sources', [])

    end = time.monotonic() + args.ready_timeout
    while time.monotonic() < end and not ready():
        rclpy.spin_once(node, timeout_sec=0.2)
    if not ready():
        report.update(passed=False, error='object or camera never ready', state=state)
        print(json.dumps(report, indent=1))
        return 1
    moves = targets(args.seed, 2 * args.pairs, args.spread, math.radians(args.turn),
                    [args.other_support, args.camera_support])
    for index, (support, offset, turn) in enumerate(moves):
        source = pose_source(index, args.camera_both_ways)
        move = dict(pose_source=source, support=support, place_offset=offset, place_turn=turn)
        report['moves'].append(move)
        if source == 'rgbd':
            move['home_reached'] = move_home(node, args.robot, heartbeat, arm, command)
            time.sleep(1.0)
        previous = state.get('last_result')
        request.publish(String(data=json.dumps(dict(object=args.object, support=support, place_offset=offset,
                                                    place_turn=turn, pose_source=source,
                                                    return_home=True))))
        end = time.monotonic() + args.task_timeout
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if state.get('last_result') != previous and state.get('phase') == 'idle':
                break
        result = state.get('last_result') or {}
        fresh = state.get('phase') == 'idle' and result != previous
        passed, error, heading = judge(result, args.object, support, source, args.max_error,
                                       math.radians(args.max_heading), args.symmetry) if fresh else (False, None, None)
        seen = (result.get('perceived') or {}) if fresh and source == 'rgbd' else {}
        move.update(passed=passed, error_m=None if error is None else round(error, 4),
                    heading_error_deg=None if heading is None else round(math.degrees(heading), 2),
                    camera_error_m=seen.get('error_m'), camera_frames=seen.get('frames_used'),
                    message=state.get('message'), result=result if fresh else None)
        print('%d/%d %s %s %s' % (index + 1, len(moves), source, 'pass' if passed else 'FAIL', move['message']),
              file=sys.stderr, flush=True)
        # A failed move can leave the object on the wrong support, out of the camera's view.
        if not (fresh and result.get('passed')):
            break
        time.sleep(1.0)
    for source in ('rgbd', 'truth'):
        report['completed_' + source] = sum(m.get('passed', False) for m in report['moves'] if m['pose_source'] == source)
    wanted = [pose_source(index, args.camera_both_ways) for index in range(2 * args.pairs)]
    report['passed'] = all(report['completed_' + source] == wanted.count(source) for source in ('rgbd', 'truth'))
    print(json.dumps(report, indent=1))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
