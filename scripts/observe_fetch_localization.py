#!/usr/bin/env python3
"""Passively compare AMCL and ground truth through a GUI fetch on one ROS domain.

Start before Launch. Stops after the first executing -> idle transition or
the wall timeout. Raw rows stay on disk for replay. No motion or service calls.
"""
import argparse
from bisect import bisect_left
from collections import defaultdict
import hashlib
import json
import math
from pathlib import Path
import statistics
import time


def compare(rows):
    """Match by ROS stamp, even if an estimate arrived before its odometry."""
    truth, stamps, estimates = [], [], []
    live = {}
    scans = defaultdict(list)
    for row in rows:
        kind, stamp, *values = row
        if kind == 'truth':
            if stamps and stamp < stamps[-1]:
                raise ValueError('Ground-truth clock reset. Use one simulation per file.')
            stamps.append(stamp)
            truth.append(values[:3])
        elif kind == 'amcl':
            estimates.append((stamp, *values))
        elif kind == 'scan':
            total, hits, phase = values
            scans[phase].append((total, hits))
        elif kind == 'nav2_scan':
            # Keep only the first panel update for each laser timestamp.
            live.setdefault(round(stamp * 1e9), values)

    matched = []
    errors = defaultdict(list)
    for stamp, x, y, yaw, phase in estimates:
        i = bisect_left(stamps, stamp)
        if stamp <= 0 or i == len(stamps):
            continue
        if stamps[i] == stamp:
            tx, ty, heading = truth[i]
        elif i and stamps[i] - stamps[i-1] <= .15:
            a, b = truth[i-1], truth[i]
            w = (stamp - stamps[i-1]) / (stamps[i] - stamps[i-1])
            tx, ty = [a[j] + w * (b[j] - a[j]) for j in (0, 1)]
            heading = a[2] + w * math.remainder(b[2] - a[2], math.tau)
        else:
            continue
        error = math.hypot(tx - x, ty - y)
        errors[phase].append(error)
        matched.append(dict(stamp_s=stamp, phase=phase, estimated_xy_yaw=[x, y, yaw],
                            truth_xy_yaw=[tx, ty, heading], error_m=error,
                            yaw_error_rad=math.remainder(yaw - heading, math.tau)))

    phases = {}
    for phase in sorted(scans.keys() | errors.keys()):
        readings, offsets = scans[phase], errors[phase]
        result = dict(scans=len(readings), amcl_samples=len(offsets))
        if readings:
            result.update(median_returns=statistics.median(hits for _, hits in readings),
                          median_beams=statistics.median(total for total, _ in readings))
        if offsets:
            result.update(median_error_m=statistics.median(offsets), max_error_m=max(offsets))
        phases[phase] = result
    report = dict(observations=dict(truth=len(truth), amcl=len(estimates), matched=len(matched)),
                  phases=phases, matched=matched)
    if live:
        aligned = {round(row['stamp_s'] * 1e9): row for row in matched}
        differences = []
        for key, (error, age) in live.items():
            row = aligned.get(key)
            if row is not None:
                row.update(panel_error_m=error, panel_age_s=age)
                differences.append(abs(error - row['error_m']))
        report['panel'] = dict(readings=len(live), matched=len(differences))
        if differences:
            report['panel']['max_difference_m'] = max(differences)
    return report


def observe(stream, seconds):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String

    phase, started, done = 'startup', False, False
    last_scan = None

    def write(*row):
        print(json.dumps(row, allow_nan=False), file=stream, flush=True)

    def stamp(message):
        return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def pose(kind, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        if all(map(math.isfinite, (p.x, p.y, yaw))):
            write(kind, stamp(message), p.x, p.y, yaw, phase)

    def scan(message):
        hits = sum(message.range_min <= v < message.range_max and math.isfinite(v)
                   for v in message.ranges)
        write('scan', stamp(message), len(message.ranges), hits, phase)

    def state(message):
        nonlocal phase, started, done, last_scan
        status = json.loads(message.data)
        reading = status.get('nav2_scan')
        if isinstance(reading, dict):
            stamp, error, age = (reading.get(k) for k in ('stamp_s', 'error_m', 'age_s'))
            if (all(type(v) in (float, int) and math.isfinite(v) and v >= 0. for v in (stamp, error, age))
                    and stamp > 0. and stamp != last_scan):
                last_scan = stamp
                write('nav2_scan', stamp, error, age)
        started |= status.get('phase') == 'executing'
        done = started and status.get('phase') == 'idle'
        current = status.get('stage') or status.get('phase') or 'unknown'
        if current != phase:
            phase = current
            write('status', phase, status.get('message'))

    rclpy.init(args=[])
    node = rclpy.create_node('observe_fetch_localization')
    try:
        node.create_subscription(String, '/pick_place/state', state, 1)
        node.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data)
        node.create_subscription(Odometry, '/odom/ground_truth',
                                 lambda m: pose('truth', m), qos_profile_sensor_data)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                 lambda m: pose('amcl', m), qos_profile_sensor_data)
        deadline = time.monotonic() + seconds
        while rclpy.ok() and not done and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.4)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--record', type=Path, help='new JSONL file on the SSD')
    source.add_argument('--replay', type=Path, help='existing JSONL file, no ROS required')
    parser.add_argument('--seconds', type=int, default=960, help='maximum live recording time')
    args = parser.parse_args()
    path = args.record or args.replay
    if args.record:
        if args.seconds <= 0:
            parser.error('--seconds must be positive')
        with path.open('x') as stream:
            observe(stream, args.seconds)
    raw = path.read_bytes()
    report = compare(json.loads(line) for line in raw.splitlines())
    report.update(raw_path=str(path.resolve()), raw_sha256=hashlib.sha256(raw).hexdigest())
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report['matched'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
