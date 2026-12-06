#!/usr/bin/env python3
"""Does a scripted actor push a parked robot? (V9 actor contact)

The robot is spawned on an actor's path and left idle. This records
simulator truth (/odom/ground_truth) until --sim-seconds of simulation time
and reports, by truth: the closest robot-to-actor centre distance, the
robot's largest displacement and heading change from its first pose, and
when the actor first came within --contact-m. With actor_collisions:=true
the actor should shove the robot; without it, pass through.

Run it as sim_nav_mission.sh's checker (CHECKER=...); the mission script's
--timeout and --trace-out arguments are accepted. Prints one JSON report.

    check_actor_contact.py --world <world.sdf> [--sim-seconds 70] [--contact-m 0.368]
"""
import argparse
import json
import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from robot_lab_utils.actor_motion import actor_tracks


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder(Node):
    def __init__(self):
        super().__init__('actor_contact_probe')
        self.samples = []
        self.create_subscription(Odometry, '/odom/ground_truth', self.on_truth, 50)

    def on_truth(self, msg):
        p = msg.pose.pose.position
        self.samples.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                             p.x, p.y, p.z, yaw_of(msg.pose.pose.orientation)))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--world', required=True)
    parser.add_argument('--sim-seconds', type=float, default=70.)
    parser.add_argument('--contact-m', type=float, default=.368,
                        help='centre distance at which the robot and actor stand-ins touch')
    parser.add_argument('--timeout', type=float, default=900., help='wall-clock limit')
    parser.add_argument('--trace-out', help='save the truth samples')
    args, _ = parser.parse_known_args()
    tracks = actor_tracks(args.world)
    if not tracks:
        sys.exit('no waypoint actors in ' + args.world)
    rclpy.init()
    node = Recorder()
    end = time.monotonic() + args.timeout
    while time.monotonic() < end and (not node.samples or node.samples[-1][0] < args.sim_seconds):
        rclpy.spin_once(node, timeout_sec=.2)
    samples = node.samples
    report = dict(sim_seconds=args.sim_seconds, contact_m=args.contact_m, samples=len(samples))
    if not samples:
        report['error'] = 'no truth'
        print(json.dumps(report))
        return 1
    # The first settled pose: skip the spawn drop (0.5 s).
    start = next((s for s in samples if s[0] >= samples[0][0] + .5), samples[0])
    report.update(start=[round(v, 3) for v in start[1:3]], first_truth_s=round(samples[0][0], 2),
                  last_truth_s=round(samples[-1][0], 2))
    actors = {}
    for track in tracks:
        closest, first_contact = math.inf, None
        for t, x, y, *_ in samples:
            pose = track.pose(t)
            if pose is None:
                continue
            d = math.hypot(pose[0] - x, pose[1] - y)
            closest = min(closest, d)
            if d < args.contact_m and first_contact is None:
                first_contact = round(t, 2)
        actors[track.actor['name']] = dict(closest_centre_m=round(closest, 3), first_contact_s=first_contact)
    report['actors'] = actors
    after = [s for s in samples if s[0] >= start[0]]
    shift = max(math.hypot(x - start[1], y - start[2]) for _, x, y, *_ in after)
    turn = max(abs(math.atan2(math.sin(a - start[4]), math.cos(a - start[4]))) for *_, a in after)
    report.update(max_displacement_m=round(shift, 3), max_heading_change_deg=round(math.degrees(turn), 1),
                  final_displacement_m=round(math.hypot(after[-1][1] - start[1], after[-1][2] - start[2]), 3),
                  max_height_m=round(max(s[3] for s in after), 3), min_height_m=round(min(s[3] for s in after), 3))
    if args.trace_out:
        with open(args.trace_out, 'w') as handle:
            json.dump([[round(v, 4) for v in s] for s in samples], handle)
    print(json.dumps(report))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
