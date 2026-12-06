#!/usr/bin/env python3
"""Does the robot's lidar see a world's scripted actors where they should be?

Runs beside a navigation mission. For every /scan it predicts each actor's
stand-in centre from robot_lab_utils.actor_motion at the scan's stamp, and
the lidar origin from simulator truth (/odom/ground_truth) and the TF mount.
An actor in range with no static wall in between (the saved map's occupied
cells along the ray) should return beams at its near surface: the scan is
"seen" when the shortest beam within the actor's angular width lies within
0.35 m of the predicted surface distance.

Also reports the closest approach between the robot centre and each actor
centre, by truth. Writes JSON on SIGINT/SIGTERM or after --duration.

    check_actor_visibility.py <world.sdf> <map.yaml> <out.json> [--duration S]
"""
import argparse
import json
import math
import os
import signal
import sys

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from PIL import Image
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from robot_lab_utils.actor_motion import actor_tracks

SEEN_TOLERANCE_M = .35


def load_map(path):
    meta = yaml.safe_load(open(path))
    image = np.array(Image.open(os.path.join(os.path.dirname(path), meta['image'])).convert('L'))
    occupied = (255 - image) / 255. > meta.get('occupied_thresh', .65)
    if meta.get('negate'):
        occupied = image / 255. > meta.get('occupied_thresh', .65)
    return occupied[::-1], float(meta['resolution']), meta['origin'][:2]


def blocked(grid, a, b, stop_short):
    """True when an occupied map cell lies on the segment a -> b, short of b by stop_short."""
    occupied, resolution, (ox, oy) = grid
    length = math.dist(a, b) - stop_short
    for s in np.arange(0., max(length, 0.), resolution / 2.):
        x = a[0] + (b[0] - a[0]) * s / math.dist(a, b)
        y = a[1] + (b[1] - a[1]) * s / math.dist(a, b)
        i, j = int((y - oy) / resolution), int((x - ox) / resolution)
        if 0 <= i < occupied.shape[0] and 0 <= j < occupied.shape[1] and occupied[i, j]:
            return True
    return False


class Probe(Node):
    def __init__(self, tracks, grid):
        super().__init__('actor_visibility_probe')
        self.tracks, self.grid = tracks, grid
        self.truth = None
        self.mount = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.stats = {t.actor['name']: dict(eligible=0, seen=0, errors=[], closest_m=math.inf, closest_t=None)
                      for t in tracks}
        self.scans = 0
        self.create_subscription(Odometry, '/odom/ground_truth', self.on_truth, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_truth(self, msg):
        self.truth = msg
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        for track in self.tracks:
            pose = track.pose(t)
            if pose is None:
                continue
            d = math.hypot(pose[0] - p.x, pose[1] - p.y)
            stat = self.stats[track.actor['name']]
            if d < stat['closest_m']:
                stat['closest_m'], stat['closest_t'] = d, round(t, 2)

    def on_scan(self, msg):
        if self.truth is None:
            return
        if self.mount is None:
            try:
                tf = self.buffer.lookup_transform('base_footprint', msg.header.frame_id, rclpy.time.Time())
            except Exception:
                return
            r = tf.transform.rotation
            self.mount = (tf.transform.translation.x, tf.transform.translation.y,
                          math.atan2(2 * (r.w * r.z + r.x * r.y), 1 - 2 * (r.y * r.y + r.z * r.z)))
        self.scans += 1
        p, q = self.truth.pose.pose.position, self.truth.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        mx, my, myaw = self.mount
        origin = (p.x + math.cos(yaw) * mx - math.sin(yaw) * my, p.y + math.sin(yaw) * mx + math.cos(yaw) * my)
        heading = yaw + myaw
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
        for track in self.tracks:
            pose = track.pose(t)
            if pose is None:
                continue
            radius = track.actor['size'][0] if track.actor['shape'] == 'cylinder' else min(track.actor['size'][:2]) / 2
            d = math.hypot(pose[0] - origin[0], pose[1] - origin[1])
            if d - radius < max(msg.range_min, .3) or d + radius > min(msg.range_max, 8.):
                continue
            if blocked(self.grid, origin, pose[:2], radius + .15):
                continue
            bearing = math.atan2(pose[1] - origin[1], pose[0] - origin[0]) - heading
            width = math.asin(min(1., radius / d)) * .8
            offset = np.abs(np.arctan2(np.sin(angles - bearing), np.cos(angles - bearing)))
            beams = ranges[(offset <= width) & np.isfinite(ranges)]
            stat = self.stats[track.actor['name']]
            stat['eligible'] += 1
            if not len(beams):
                continue
            error = float(beams.min() - (d - radius))
            stat['errors'].append(error)
            if abs(error) <= SEEN_TOLERANCE_M:
                stat['seen'] += 1

    def report(self):
        actors = {}
        for name, stat in self.stats.items():
            errors = np.asarray(stat['errors'])
            actors[name] = dict(
                eligible_scans=stat['eligible'], seen_scans=stat['seen'],
                seen_fraction=round(stat['seen'] / stat['eligible'], 3) if stat['eligible'] else None,
                median_error_m=round(float(np.median(errors)), 3) if len(errors) else None,
                closest_centre_distance_m=round(stat['closest_m'], 3) if math.isfinite(stat['closest_m']) else None,
                closest_at_s=stat['closest_t'])
        return dict(scans=self.scans, seen_tolerance_m=SEEN_TOLERANCE_M, mount=self.mount, actors=actors)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('world')
    parser.add_argument('map')
    parser.add_argument('out')
    parser.add_argument('--duration', type=float, default=1800.)
    args = parser.parse_args()
    tracks = actor_tracks(args.world)
    if not tracks:
        sys.exit('no waypoint actors in ' + args.world)
    rclpy.init()
    probe = Probe(tracks, load_map(args.map))
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    import time
    end = time.monotonic() + args.duration
    while not stop and time.monotonic() < end:
        rclpy.spin_once(probe, timeout_sec=.2)
    with open(args.out, 'w') as handle:
        json.dump(probe.report(), handle, indent=1)
    probe.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
