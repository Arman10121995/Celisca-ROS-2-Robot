#!/usr/bin/env python3
"""Measure unloaded F100 travel through the keyboard mux in Harmonic Display.

Run with scripts/run_with_launch.py and the mobile_fetch_lab_f100 workcell.
The motion schedule uses simulation time from independent chassis odometry.
"""
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String


def summarize(trace):
    """Samples are elapsed seconds, chassis XYZ and block XYZ."""
    if not trace or trace[0][0] != 0. or trace[-1][0] < 13.:
        raise ValueError('Incomplete 13 s drive trace')
    if any(not 0 < b[0] - a[0] <= .15 for a, b in zip(trace, trace[1:])):
        raise ValueError('Missing or out-of-order chassis feedback')
    if not all(len(p) == 3 and all(map(math.isfinite, p)) for _, *poses in trace for p in poses):
        raise ValueError('Invalid odometry')

    def at(t):
        return min(trace, key=lambda row: abs(t - row[0]))[1]

    before, forward, stop, final = map(at, (2., 7., 12., 13.))
    travel = forward[0] - before[0]
    lateral = stop[1] - forward[1]
    drift = math.dist(stop[:2], final[:2])
    block_motion = max(math.dist(trace[0][2], row[2]) for row in trace)
    return dict(forward_x_m=travel, lateral_y_m=lateral, strafe_x_drift_m=stop[0]-forward[0],
                halt_drift_m=drift, max_block_displacement_m=block_motion,
                passed=travel > .20 and lateral > .15 and drift < .04 and block_motion < .008)


def measure(node):
    chassis, block, arm, trace = {}, {}, {}, []
    pub = node.create_publisher(Twist, '/key_vel', 1)

    def odom(msg):
        stamp = msg.header.stamp
        p = msg.pose.pose.position
        chassis.update(t=stamp.sec + stamp.nanosec * 1e-9, xyz=[p.x, p.y, p.z], at=time.monotonic())

    def bodies(msg):
        pose = json.loads(msg.data).get('fetch_block')
        if pose:
            block.update(xyz=pose[:3], at=time.monotonic())

    def articulation(msg):
        state = json.loads(msg.data)
        arm.update(initialized=state.get('initialized'), fault=state.get('fault'), at=time.monotonic())

    node.create_subscription(Odometry, '/odom/ground_truth', odom, 10)
    node.create_subscription(String, '/simulation/free_bodies', bodies, 10)
    node.create_subscription(String, '/molar/articulation/state', articulation, 10)
    deadline = time.monotonic() + 210.
    start = None
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            if start is None:
                if not (chassis and block and arm.get('initialized') and pub.get_subscription_count()
                        and 'harmonic_f100_control' in node.get_node_names()):
                    continue
                start = chassis['t']
            if (not arm.get('initialized') or arm.get('fault') or
                    time.monotonic() - min(v['at'] for v in (chassis, block, arm)) > 1.):
                raise ValueError('Missing or faulted simulator feedback')
            elapsed = chassis['t'] - start
            if trace and elapsed < trace[-1][0]:
                raise ValueError('Simulation clock reset')
            if not trace or elapsed > trace[-1][0]:
                trace.append([elapsed, chassis['xyz'], block['xyz']])
            if elapsed >= 13.:
                return dict(trace=trace, **summarize(trace))
            msg = Twist()
            if 2. <= elapsed < 6.:
                msg.linear.x = .1
            if 7. <= elapsed < 11.:
                msg.linear.y = .1
            pub.publish(msg)
        raise ValueError('Timed out waiting for the F100 workcell or drive feedback')
    except ValueError as exc:
        return dict(passed=False, error=str(exc), trace=trace)
    finally:
        if start is not None and rclpy.ok():
            pub.publish(Twist())


def main():
    rclpy.init()
    node = rclpy.create_node('f100_display_drive_probe')
    try:
        result = measure(node)
        print(json.dumps(result, allow_nan=False))
        return 0 if result['passed'] else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
