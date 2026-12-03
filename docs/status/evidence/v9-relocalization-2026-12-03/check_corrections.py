#!/usr/bin/env python3
"""Judge every step of AMCL's map->odom correction against truth (V9 relocalization).

An accepted relocalization re-initialises AMCL, so its map->odom transform
steps; ordinary motion does not move it. For each step of more than 0.2 m or
5 deg between consecutive map->odom messages in a run's TF bag, the
estimate's error (map->odom composed with the nearest odom->base) against
the truth trace is printed just before and just after the step. Steps
include AMCL's own corrections; the health node's accepted count in the
mission report says how many were relocalizations.

  python3 check_corrections.py <run dir> > corrections.json
"""
import glob
import json
import math
import os
import sys

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from tf2_msgs.msg import TFMessage

JUMP_M, JUMP_RAD = .2, math.radians(5.)


def planar(stamp, transform):
    p, q = transform.translation, transform.rotation
    return (stamp.sec + stamp.nanosec * 1e-9, p.x, p.y,
            math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def transforms(bag):
    """(map->odom, odom->base) planar transforms, each in stamp order."""
    reader = SequentialReader()
    reader.open(StorageOptions(uri=bag, storage_id='sqlite3'), ConverterOptions('cdr', 'cdr'))
    map_odom, odom_base = [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic != '/tf':
            continue
        for t in deserialize_message(data, TFMessage).transforms:
            pair = (t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/'))
            if pair == ('map', 'odom'):
                map_odom.append(planar(t.header.stamp, t.transform))
            elif pair[0] == 'odom' and pair[1] in ('base_footprint', 'base_link'):
                odom_base.append(planar(t.header.stamp, t.transform))
    return sorted(map_odom), sorted(odom_base)


def estimate(correction, odom_base):
    """map->base at the correction's stamp (the nearest odom->base)."""
    o = min(odom_base, key=lambda p: abs(p[0] - correction[0]))
    c, s = math.cos(correction[3]), math.sin(correction[3])
    return (correction[0], correction[1] + c * o[1] - s * o[2], correction[2] + s * o[1] + c * o[2],
            correction[3] + o[3])


def error(pose, samples):
    truth = min(samples, key=lambda s: abs(s['stamp_s'] - pose[0]))
    return (round(math.hypot(pose[1] - truth['x'], pose[2] - truth['y']), 3),
            round(math.degrees(math.remainder(pose[3] - truth['yaw'], 2 * math.pi)), 1))


def main():
    rows = {}
    for report in sorted(glob.glob(os.path.join(sys.argv[1], '*_seed[0-9].json'))):
        bag, trace = report + '.tf.bag', report + '.trace.json'
        if not (os.path.isdir(bag) and os.path.isfile(trace)):
            continue
        samples = json.load(open(trace))['samples']
        map_odom, odom_base = transforms(bag)
        jumps = []
        for before, after in zip(map_odom, map_odom[1:]):
            shift = math.hypot(after[1] - before[1], after[2] - before[2])
            turn = abs(math.remainder(after[3] - before[3], 2 * math.pi))
            if shift > JUMP_M or turn > JUMP_RAD:
                # Both estimates at the later stamp: the same odometry under the old and the new correction.
                old = estimate((after[0],) + tuple(before[1:]), odom_base)
                jumps.append(dict(stamp_s=round(after[0], 2), shift_m=round(shift, 3), turn_deg=round(math.degrees(turn), 1),
                                  error_before_m_deg=error(old, samples),
                                  error_after_m_deg=error(estimate(after, odom_base), samples)))
        rows[os.path.basename(report)] = jumps
    json.dump(dict(scope='Steps of map->odom (> 0.2 m or 5 deg) judged by the truth trace', runs=rows), sys.stdout, indent=1)


if __name__ == '__main__':
    main()
