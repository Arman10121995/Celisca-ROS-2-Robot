"""The terrain_localization model at the true planar pose, against truth (which component misfits).

usage: node_replica.py BAG MANIFEST URDF BASE LASER_X LASER_Y LASER_Z [LEVEL=1]
Per scan: base height from the feet (IMU tilt, identity IMU mounting), its error against truth z, the tilt error
against truth roll/pitch, and match_score at the true x, y, yaw.
"""
import bisect
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, LaserScan

from robot_lab_algorithms.leg_odometry import LegKinematics, quaternion_matrix
from robot_lab_algorithms.terrain_localization import (Scanner, TerrainHeight, base_height, match_score,
                                                       rotation_z, tilt_matrix, yaw_of)

bag, manifest, urdf, base = sys.argv[1:5]
laser = np.array([float(v) for v in sys.argv[5:8]])
level = (sys.argv[8] if len(sys.argv) > 8 else '1') == '1'
height = TerrainHeight.from_manifest(manifest)
kin = LegKinematics(open(urdf).read(), base_link=base)
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
st = lambda h: h.stamp.sec + h.stamp.nanosec * 1e-9  # noqa: E731
truth, imu, joints, scans = [], [], [], []
while reader.has_next():
    topic, data, _ = reader.read_next()
    if topic == '/odom/ground_truth':
        m = deserialize_message(data, Odometry); p, q = m.pose.pose.position, m.pose.pose.orientation
        truth.append((st(m.header), np.array([p.x, p.y, p.z]), quaternion_matrix(q.x, q.y, q.z, q.w)))
    elif topic == '/imu/out':
        m = deserialize_message(data, Imu); q = m.orientation
        imu.append((st(m.header), quaternion_matrix(q.x, q.y, q.z, q.w), m.header.frame_id))
    elif topic == '/joint_states':
        m = deserialize_message(data, JointState); joints.append((st(m.header), dict(zip(m.name, m.position))))
    elif topic == '/scan_raw':
        scans.append(deserialize_message(data, LaserScan))
pick = lambda a, s: a[min(bisect.bisect_left([x[0] for x in a], s), len(a) - 1)]  # noqa: E731
print('imu frame', imu[0][2] if imu else None, 'feet', kin.foot_links)
dz, dtilt, scores, valid = [], [], [], []
for m in scans[::5]:
    s = st(m.header)
    _, position, rotation = pick(truth, s)
    tilt = tilt_matrix(pick(imu, s)[1])
    true_tilt = tilt_matrix(rotation)
    feet = np.array([kin.foot(f, pick(joints, s)[1], {})[0] for f in kin.foot_links])
    yaw = yaw_of(rotation)
    z = base_height(height, position[:2], rotation_z(yaw) @ tilt, feet, 0.02)
    dz.append(z - position[2])
    dtilt.append(math.degrees(math.acos(max(-1, min(1, (np.trace(tilt.T @ true_tilt) - 1) / 2)))))
    r = np.asarray(m.ranges, dtype=float); a = m.angle_min + m.angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r < m.range_max) & (r >= m.range_min)
    valid.append(ok.mean())
    if ok.sum() >= 30:
        scanner = Scanner(laser, None, feet, 0.02, level)
        scores.append(float(match_score(height, scanner, tilt, position[0], position[1], yaw, r[ok], a[ok])[0]))
print('scans', len(dz), 'valid fraction mean %.2f' % np.mean(valid))
print('base height error (estimate - truth): median %.3f, p10 %.3f, p90 %.3f m' % tuple(np.percentile(dz, [50, 10, 90])))
print('tilt error IMU vs truth: median %.2f, p90 %.2f deg' % tuple(np.percentile(dtilt, [50, 90])))
if scores:
    print('match score at the true pose: median %.3f, p90 %.3f (gate 0.05), %d scans' %
          (np.median(scores), np.percentile(scores, 90), len(scores)))
