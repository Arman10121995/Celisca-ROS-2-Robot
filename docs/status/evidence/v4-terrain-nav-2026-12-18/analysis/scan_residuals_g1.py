"""Height of raw scan hits above the generated surface, from the true pose (Go2 laser at trunk +0.2, 0, 0.12).

usage: scan_residuals.py BAG MANIFEST
"""
import bisect
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

from robot_lab_algorithms.leg_odometry import quaternion_matrix
from robot_lab_algorithms.terrain_localization import TerrainHeight

bag, manifest = sys.argv[1:3]
height = TerrainHeight.from_manifest(manifest)
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
truth, scans = [], []
while reader.has_next():
    topic, data, _ = reader.read_next()
    if topic == '/odom/ground_truth':
        m = deserialize_message(data, Odometry)
        p, q = m.pose.pose.position, m.pose.pose.orientation
        truth.append((m.header.stamp.sec + m.header.stamp.nanosec*1e-9, np.array([p.x, p.y, p.z]),
                      quaternion_matrix(q.x, q.y, q.z, q.w)))
    elif topic == '/scan_raw':
        scans.append(deserialize_message(data, LaserScan))
stamps = [t[0] for t in truth]
laser = np.array([0.0, 0.0, 0.12])  # G1 fallback: 0.12 m above the pelvis, world-vertical
residual, rng, filtered_kept = [], [], []
for m in scans:
    s = m.header.stamp.sec + m.header.stamp.nanosec*1e-9
    i = bisect.bisect_left(stamps, s)
    if i >= len(truth) or abs(stamps[i]-s) > 0.03:
        continue
    _, position, rotation = truth[i]
    r = np.asarray(m.ranges, dtype=float)
    a = m.angle_min + m.angle_increment*np.arange(len(r))
    ok = np.isfinite(r) & (r < m.range_max) & (r >= m.range_min)
    d = np.column_stack([np.cos(a), np.sin(a), np.zeros_like(a)])[ok]*r[ok, None]
    origin = position + laser
    import os, math
    beams = rotation if os.environ.get('TILT') else np.array([[math.cos(math.atan2(rotation[1,0],rotation[0,0])),-math.sin(math.atan2(rotation[1,0],rotation[0,0])),0],[math.sin(math.atan2(rotation[1,0],rotation[0,0])),math.cos(math.atan2(rotation[1,0],rotation[0,0])),0],[0,0,1]])
    hits = origin + d @ beams.T
    residual.append(hits[:, 2] - height(hits[:, 0], hits[:, 1]))
    rng.append(r[ok])
res, rng = np.concatenate(residual), np.concatenate(rng)
print('scans with truth', len(residual), 'returns', len(res))
print('residual percentiles (m) 1/10/50/90/99:', np.nanpercentile(res, [1, 10, 50, 90, 99]).round(3))
for lo, hi in ((0, 3), (3, 6), (6, 9), (9, 12)):
    sel = (rng >= lo) & (rng < hi)
    if sel.any():
        print('  range %d-%d m: n %d, median %.3f, p90 %.3f, beyond 0.25 m %.2f'
              % (lo, hi, sel.sum(), np.nanmedian(res[sel]), np.nanpercentile(res[sel], 90),
                 np.mean(res[sel] > 0.25)))
# Beam elevation bias: least-squares slope of the residual against range (residual ~ r tan(delta)).
k = float(np.nansum(res*rng)/np.nansum(rng*rng))
print('fitted elevation bias: %.3f deg (beams below horizontal), residual after removing it: p50 %.3f p90 %.3f'
      % (math.degrees(math.atan(k)), np.nanpercentile(np.abs(res-k*rng), 50), np.nanpercentile(np.abs(res-k*rng), 90)))
