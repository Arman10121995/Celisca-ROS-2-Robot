"""Measure the TIAGo two-room edge estimator on a finalized ROS 2 SQLite bag."""
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import sys
from types import SimpleNamespace
import xml.etree.ElementTree as ET

from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from robot_lab_utils import table_docking
from robot_lab_utils.sim_frames import yaw_of


WORLD = Path('src/robot_lab_maps/maps/mobile_fetch_lab_rooms/worlds/mobile_fetch_lab_rooms.world')


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stream(db, topic, kind):
    query = ('SELECT data FROM messages WHERE topic_id = '
             '(SELECT id FROM topics WHERE name = ?) ORDER BY timestamp')
    for (raw,) in db.execute(query, (topic,)):
        yield deserialize_message(raw, kind)


def read_bag(path):
    db = sqlite3.connect(path.as_uri() + '?mode=ro&immutable=1', uri=True)
    try:
        states = {}
        for msg in stream(db, '/odom/ground_truth', Odometry):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            vel = msg.twist.twist
            if msg.child_frame_id != 'base_footprint' or stamp(msg) in states:
                raise ValueError('Need unique ground truth timestamps for base_footprint')
            states[stamp(msg)] = (p.x, p.y, p.z, yaw_of([q.w, q.x, q.y, q.z]),
                                  math.hypot(vel.linear.x, vel.linear.y), abs(vel.angular.z))
        scans = list(stream(db, '/scan', LaserScan))
        transforms = {t.child_frame_id: t for msg in stream(db, '/tf_static', TFMessage)
                      for t in msg.transforms}
    finally:
        db.close()
    if not scans or any(scan.header.frame_id != 'base_laser_link' for scan in scans):
        raise ValueError('Expected TIAGo base laser scans')
    chain = ['base_laser_link']
    mount = np.zeros(3)
    while chain[-1] != 'base_footprint':
        t = transforms[chain[-1]]
        p, q = t.transform.translation, t.transform.rotation
        if abs(q.w) < .9999999 or t.header.frame_id in chain:
            raise ValueError('Expected a translation-only TIAGo laser mount')
        mount += [p.x, p.y, p.z]
        chain.append(t.header.frame_id)
    return states, scans, mount, chain


def analyze(scans, states, mount, table, goal, stopped):
    errors, rejected = [], Counter()
    for scan in scans:
        v = states.get(stamp(scan))
        if v is None:
            continue
        # Ground truth selects the observation window and scores the
        # result. Neither odometry nor ground truth enters the fit.
        distance = math.hypot(v[0] - goal['x'], v[1] - goal['y'])
        if stopped:
            if distance > .04 or abs(v[3] - goal['yaw']) > .05 or max(v[4:]) >= .01:
                continue
        elif distance > .12 or max(v[4:]) < .01:
            continue
        try:
            fit = table_docking.table_pose(scan, (mount, (1., 0., 0., 0.)), table, goal,
                                           require_frontal=stopped)
        except ValueError as exc:
            rejected[str(exc)] += 1
            continue
        x, y, yaw = fit['pose']
        errors.append((math.hypot(x - v[0], y - v[1]), abs(math.remainder(yaw - v[3], 2*math.pi)),
                       abs(v[2]), fit['beams']))
    result = dict(scans=len(errors) + sum(rejected.values()), fits=len(errors), rejections=dict(rejected))
    if errors:
        xy, yaw, height, beams = zip(*errors)
        result.update(worst_xy_error_m=max(xy), worst_yaw_error_rad=max(yaw),
                      max_base_z_abs_m=max(height), minimum_beams=min(beams))
    return result


def main(bag):
    states, scans, mount, chain = read_bag(bag)
    results = dict(bag=str(bag), bag_sha256=sha(bag), scan_count=len(scans), truth_count=len(states),
                   matched_stamps=sum(stamp(s) in states for s in scans), mount_m=list(mount),
                   frames=chain, world_sha256=sha(WORLD), estimator_sha256=sha(table_docking.__file__))
    world = ET.parse(WORLD)
    # Authored approach poses, with the exact edge normals in the SDF.
    for name, x, y, theta in [('pickup_table', .83, 0., 0.), ('drop_table', .45, 3.83, math.pi/2)]:
        model = world.find('.//model[@name="' + name + '"]')
        size = list(map(float, model.findtext('link/collision/geometry/box/size').split()))
        pose = list(map(float, model.findtext('pose').split()))
        if any(pose[3:]):
            raise ValueError('Expected axis-aligned tables')
        table = SimpleNamespace(name=name, position=pose[:3], size=size, shape='box',
                                quaternion=[1., 0., 0., 0.])
        goal = dict(x=x, y=y, yaw=theta)
        results[name] = dict(goal=goal, stopped=analyze(scans, states, mount, table, goal, True),
                             moving=analyze(scans, states, mount, table, goal, False))
    print(json.dumps(results, indent=2, allow_nan=False))


if __name__ == '__main__':
    main(Path(sys.argv[1]).resolve())
