#!/usr/bin/env python3
"""Parked TIAGo base drift on a simulator: /odom/ground_truth for a fixed time, no commands.

Prints one JSON line: the start and end base pose, the drift and its rate, the pose every 10 s, and
the wheel joint angles (/joint_states) at the start and end: turning wheels mean the drive does not
hold; still wheels under a moving base mean the base slides.
Usage: parked_base_probe.py <seconds>
"""
import json
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 120.
    rclpy.init()
    node = rclpy.create_node('parked_base_probe')
    samples = []
    node.create_subscription(Odometry, '/odom/ground_truth',
                             lambda m: samples.append((time.monotonic(), m.pose.pose.position.x,
                                                       m.pose.pose.position.y)), 10)
    wheels = {}

    def joints(message):
        for name, position in zip(message.name, message.position):
            if 'wheel' in name:
                wheels[name] = float(position)
    node.create_subscription(JointState, '/joint_states', joints, 10)
    deadline = time.monotonic() + 120.
    while not samples and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.2)
    if not samples:
        print(json.dumps(dict(error='no /odom/ground_truth')))
        return 1
    start = time.monotonic()
    rclpy.spin_once(node, timeout_sec=.5)
    wheels_start = dict(wheels)
    while time.monotonic() - start < seconds:
        rclpy.spin_once(node, timeout_sec=.2)
    first = next(s for s in samples if s[0] >= start)
    last = samples[-1]
    drift = math.hypot(last[1] - first[1], last[2] - first[2])
    marks = [[round(s[0] - start, 1), round(s[1], 5), round(s[2], 5)]
             for s in samples if s[0] >= start][::max(1, len(samples) // 12)]
    print(json.dumps(dict(seconds=seconds, start=[round(first[1], 5), round(first[2], 5)],
                          end=[round(last[1], 5), round(last[2], 5)], drift_m=round(drift, 5),
                          drift_mm_per_s=round(1000 * drift / max(1e-6, last[0] - first[0]), 3), marks=marks,
                          wheels_start=wheels_start, wheels_end=dict(wheels),
                          wheel_turn_rad={k: round(wheels[k] - v, 5) for k, v in wheels_start.items() if k in wheels})))
    return 0


if __name__ == '__main__':
    sys.exit(main())
