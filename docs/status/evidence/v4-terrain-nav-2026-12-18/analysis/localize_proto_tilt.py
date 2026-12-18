"""Offline prototype: correct drifting odometry by matching scan ground hits to the terrain surface.

usage: localize_proto.py BAG MANIFEST URDF
Odometry: the bag's odom->base TF (leg odometry + EKF). Each scan: predict the pose from the last corrected
pose and the odometry increment, then grid-search (dx, dy, dyaw) for the pose whose level-beam hit points lie
closest to the surface (trimmed mean |dz|). Reports the odometry-only and corrected errors against truth.
"""
import bisect
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, JointState, LaserScan
from tf2_msgs.msg import TFMessage

from robot_lab_algorithms.leg_odometry import LegKinematics, quaternion_matrix
from robot_lab_algorithms.terrain_localization import TerrainHeight, rotation_z, tilt_matrix

bag, manifest, urdf = sys.argv[1:4]
height = TerrainHeight.from_manifest(manifest)
kin = LegKinematics(open(urdf).read(), base_link='base')
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
truth, odom, imu, joints, scans = [], [], [], [], []
st = lambda h: h.stamp.sec + h.stamp.nanosec*1e-9  # noqa: E731
while reader.has_next():
    topic, data, _ = reader.read_next()
    if topic == '/odom/ground_truth':
        m = deserialize_message(data, Odometry); p = m.pose.pose.position; q = m.pose.pose.orientation
        truth.append((st(m.header), p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))))
    elif topic == '/tf':
        for t in deserialize_message(data, TFMessage).transforms:
            if t.header.frame_id == 'odom' and t.child_frame_id == 'base':
                q = t.transform.rotation
                odom.append((st(t.header), t.transform.translation.x, t.transform.translation.y,
                             math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))))
    elif topic == '/imu/out':
        m = deserialize_message(data, Imu); q = m.orientation
        imu.append((st(m.header), quaternion_matrix(q.x, q.y, q.z, q.w)))
    elif topic == '/joint_states':
        m = deserialize_message(data, JointState); joints.append((st(m.header), dict(zip(m.name, m.position))))
    elif topic == '/scan_raw':
        scans.append(deserialize_message(data, LaserScan))


def nearest(series, s):
    i = bisect.bisect_left([x[0] for x in series], s) if not hasattr(series, 'keys') else 0
    return series[min(i, len(series)-1)]


ts = lambda a: [x[0] for x in a]  # noqa: E731
T_t, O_t, I_t, J_t = ts(truth), ts(odom), ts(imu), ts(joints)
pick = lambda a, at, s: a[min(bisect.bisect_left(at, s), len(a)-1)]  # noqa: E731
laser = np.array([0.2, 0.0, 0.12])
x0, y0, yaw0 = truth[0][1], truth[0][2], truth[0][3]
offset = None            # map <- odom, as (x, y, yaw)
grid = np.arange(-0.3, 0.301, 0.05)
yaws = np.radians(np.arange(-3, 3.01, 1.0))
errors_odom, errors_fix = [], []
for m in scans[::2]:
    s = st(m.header)
    o = pick(odom, O_t, s); tr = pick(truth, T_t, s)
    if offset is None:
        offset = (tr[1]-(math.cos(tr[3]-o[3])*o[1]-math.sin(tr[3]-o[3])*o[2]), 0, 0)
        offset = (x0, y0, yaw0)   # initial pose known (map spawn), odom starts at 0
    ox, oy, oyaw = offset
    px = ox + math.cos(oyaw)*o[1] - math.sin(oyaw)*o[2]; py = oy + math.sin(oyaw)*o[1] + math.cos(oyaw)*o[2]
    pyaw = oyaw + o[3]
    tilt = tilt_matrix(pick(imu, I_t, s)[1] @ np.eye(3))
    feet = np.array([kin.foot(f, pick(joints, J_t, s)[1], {})[0] for f in kin.foot_links])
    r = np.asarray(m.ranges, dtype=float); a = m.angle_min + m.angle_increment*np.arange(len(r))
    ok = np.isfinite(r) & (r < m.range_max) & (r >= m.range_min)
    if ok.sum() < 30:
        errors_odom.append(math.hypot(px-tr[1], py-tr[2])); errors_fix.append(errors_odom[-1]); continue
    best = None
    for dyaw in yaws:
        yaw = pyaw + dyaw
        R = rotation_z(yaw) @ tilt
        fw = feet @ R.T; lw = R @ laser
        import os
        bias = math.radians(float(os.environ.get('PITCH_BIAS_DEG', '0')))
        local = np.column_stack([np.cos(a[ok]), np.sin(a[ok]), np.full(ok.sum(), -math.sin(bias))])*r[ok, None]
        world = local @ R.T if os.environ.get('TILT') else local @ rotation_z(yaw).T
        dx_b, dy_b, dz_b = world[:, 0], world[:, 1], world[:, 2]
        X, Y = np.meshgrid(grid, grid)
        cx, cy = px + X.ravel(), py + Y.ravel()                     # candidates
        ground = height(cx[:, None]+fw[None, :, 0], cy[:, None]+fw[None, :, 1]) + 0.022 - fw[None, :, 2]
        z = np.nanmax(ground, axis=1)                               # base height per candidate
        hz = height(cx[:, None]+lw[0]+dx_b[None], cy[:, None]+lw[1]+dy_b[None])
        res = np.abs((z+lw[2])[:, None] + dz_b[None] - hz)
        res = np.sort(np.where(np.isfinite(res), res, 9.), axis=1)[:, :int(0.8*res.shape[1])]
        score = res.mean(axis=1)
        k = int(np.argmin(score))
        if best is None or score[k] < best[0]:
            best = (score[k], cx[k], cy[k], yaw)
    _, bx, by, byaw = best
    # Blend toward the match (a simple complementary correction), then re-anchor map <- odom.
    w = 0.5
    fx, fy, fyaw = px + w*(bx-px), py + w*(by-py), pyaw + w*(byaw-pyaw)
    oyaw = fyaw - o[3]
    ox = fx - (math.cos(oyaw)*o[1] - math.sin(oyaw)*o[2]); oy = fy - (math.sin(oyaw)*o[1] + math.cos(oyaw)*o[2])
    offset = (ox, oy, oyaw)
    raw = (x0 + math.cos(yaw0)*o[1] - math.sin(yaw0)*o[2], y0 + math.sin(yaw0)*o[1] + math.cos(yaw0)*o[2])
    errors_odom.append(math.hypot(raw[0]-tr[1], raw[1]-tr[2])); errors_fix.append(math.hypot(fx-tr[1], fy-tr[2]))
e0, e1 = np.array(errors_odom), np.array(errors_fix)
print('scans', len(e0))
print('odometry only: final %.3f max %.3f' % (e0[-1], e0.max()))
print('terrain match: final %.3f max %.3f mean %.3f' % (e1[-1], e1.max(), e1.mean()))
