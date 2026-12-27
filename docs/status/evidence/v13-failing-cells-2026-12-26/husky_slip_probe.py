#!/usr/bin/env python3
"""Turn Husky on the spot and drive it straight; print where it really turned. Run as sim_drive_check.sh's CHECKER."""
import argparse, json, math, sys
from pathlib import Path

import rclpy

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'scripts'))
from sim_drive_check import DriveCheck  # noqa: E402

# name, forward speed (m/s), turn rate (rad/s), sim seconds
PHASES = [('turn_left_0.15', 0., .15, 16.), ('turn_right_0.15', 0., -.15, 16.),
          ('turn_left_0.5', 0., .5, 8.), ('turn_right_0.5', 0., -.5, 8.),
          ('turn_left_1.0', 0., 1., 6.), ('turn_right_1.0', 0., -1., 6.),
          ('straight', .4, 0., 5.), ('left_arc', .25, .15, 6.),
          ('reverse', -.3, 0., 5.), ('stop', 0., 0., 3.)]


def body_motion(samples):
    """Forward and leftward travel in the robot's own frame, and the turn, over the samples."""
    forward = left = turn = 0.
    for (_, _, x0, y0, a0), (_, _, x1, y1, a1) in zip(samples, samples[1:]):
        step = math.remainder(a1 - a0, 2 * math.pi)
        heading, dx, dy = a0 + step / 2, x1 - x0, y1 - y0
        forward += dx * math.cos(heading) + dy * math.sin(heading)
        left += dy * math.cos(heading) - dx * math.sin(heading)
        turn += step
    return forward, left, turn


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--odom', default='/odom/ground_truth')
    parser.add_argument('--timeout', type=float, default=300.)
    parser.add_argument('--warmup', type=float, default=3.)
    args = parser.parse_args()
    rclpy.init()
    node = DriveCheck(args.odom)
    result = dict(odom=args.odom, phases=[])
    if not node.wait_for_odom(args.timeout):
        result['error'] = 'no odometry on ' + args.odom
    else:
        node.run_phase(0., 0., args.warmup)
        for name, vx, wz, seconds in PHASES:
            start = node.samples[-1][1]
            measured = node.run_phase(vx, wz, seconds, settle=2.)
            if measured is None:
                result['error'] = name + ' did not finish'
                break
            window = [s for s in node.samples if start + 2. <= s[1] <= start + seconds]
            forward, left, turn = body_motion(window)
            phase = dict(phase=name, command=[vx, wz], measured=measured)
            if not vx and wz:
                phase['forward_m_per_rad'] = round(forward / turn, 4) if abs(turn) > .05 else None
                phase['left_m_per_rad'] = round(left / turn, 4) if abs(turn) > .05 else None
            result['phases'].append(phase)
            node.run_phase(0., 0., 2.)
    print(json.dumps(result, indent=1))
    node.destroy_node()
    rclpy.shutdown()
    return 1 if result.get('error') else 0


if __name__ == '__main__':
    raise SystemExit(main())
