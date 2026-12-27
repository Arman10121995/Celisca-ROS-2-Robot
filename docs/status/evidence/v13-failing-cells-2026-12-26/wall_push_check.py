#!/usr/bin/env python3
"""Drive Oomwoo against the CELISCA wall it slipped into; print how near its centre came. Run as sim_drive_check.sh's CHECKER."""
import argparse, json, math, sys
from pathlib import Path

import rclpy

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'scripts'))
from sim_drive_check import DriveCheck  # noqa: E402

WALL = (-6.67, 5.98), (-5.85, 5.75)   # the face all three runs of the last round failed at
LIMIT = .15                           # m from the wall to the centre; the body's radius is 0.165 m


def offset(x, y):
    """Distance to the wall, negative once the centre is behind it."""
    (ax, ay), (bx, by) = WALL
    dx, dy = bx - ax, by - ay
    along = min(1., max(0., ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy)))
    away = math.hypot(x - ax - along * dx, y - ay - along * dy)
    return away if dx * (y - ay) - dy * (x - ax) < 0. else -away


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--odom', default='/odom/ground_truth')
    parser.add_argument('--timeout', type=float, default=300.)
    parser.add_argument('--warmup', type=float, default=3.)
    args = parser.parse_args()
    rclpy.init()
    node = DriveCheck(args.odom)
    result = dict(odom=args.odom, wall=WALL, limit_m=LIMIT, passed=False)
    if not node.wait_for_odom(args.timeout):
        result['error'] = 'no odometry on ' + args.odom
    else:
        node.run_phase(0., 0., args.warmup)
        first = node.samples[-1]
        if node.run_phase(.15, 0., 15.) is None:
            result['error'] = 'the push did not finish'
        node.run_phase(0., 0., 2.)
        trail = [s for s in node.samples if s[1] >= first[1]]
        last = trail[-1]
        nearest = min(offset(x, y) for _, _, x, y, _ in trail)
        result.update(start=first[2:], end=last[2:], nearest_m=round(nearest, 4),
                      start_m=round(offset(*first[2:4]), 4), end_m=round(offset(*last[2:4]), 4),
                      real_time_factor=round((last[1] - first[1]) / (last[0] - first[0]), 3),
                      trail=[[round(v, 3) for v in s[1:]] for s in trail[::10]])
        # It must also have reached the wall, or the check says nothing.
        result['reached'] = nearest < .25
        result['passed'] = 'error' not in result and result['reached'] and nearest >= LIMIT
    print(json.dumps(result, indent=1))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
