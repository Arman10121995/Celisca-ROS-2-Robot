"""Scan statistics from a mission bag: finite-return fraction and range distribution per scan."""
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

bag = sys.argv[1]
reader = rosbag2_py.SequentialReader()
reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
fractions, near = [], []
while reader.has_next():
    topic, data, _ = reader.read_next()
    if topic != '/scan':
        continue
    msg = deserialize_message(data, LaserScan)
    r = np.array(msg.ranges)
    ok = np.isfinite(r) & (r < msg.range_max) & (r > msg.range_min)
    fractions.append(ok.mean())
    near.append((ok & (r < 3.0)).mean())
f = np.array(fractions); n = np.array(near)
print('scans', len(f))
print('finite fraction: mean %.2f, p10 %.2f, p90 %.2f' % (f.mean(), np.percentile(f, 10), np.percentile(f, 90)))
print('returns under 3 m: mean %.2f, max %.2f' % (n.mean(), n.max()))
