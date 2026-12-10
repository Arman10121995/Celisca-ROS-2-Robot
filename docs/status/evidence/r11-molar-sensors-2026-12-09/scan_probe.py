#!/usr/bin/env python3
"""R11: MOLAR's front and reverse scans for N seconds: frame, angles, sample count, and returns nearer than 0.4 m
per beam (candidates for the robot's own body). Prints one JSON object."""
import json, math, sys, time
import rclpy
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
duration = float(sys.argv[1]) if len(sys.argv) > 1 else 20.
rclpy.init(); node = rclpy.create_node('molar_scan_probe')
data = {}
def observe(topic):
    def cb(m):
        d = data.setdefault(topic, dict(messages=0, frame=m.header.frame_id, angle_min=m.angle_min, angle_max=m.angle_max,
                                        samples=len(m.ranges), near={}, min_range=math.inf))
        d['messages'] += 1
        for i, r in enumerate(m.ranges):
            if math.isfinite(r) and m.range_min <= r <= m.range_max:
                d['min_range'] = min(d['min_range'], r)
                if r < .4:
                    a = round(math.degrees(m.angle_min + i * m.angle_increment))
                    d['near'][a] = min(d['near'].get(a, 9.), round(r, 3))
    return cb
for t in ('/scan', '/scan_rear'):
    node.create_subscription(LaserScan, t, observe(t), qos_profile_sensor_data)
end = time.monotonic() + duration
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=.1)
for d in data.values():
    d['near_beams'] = len(d['near']); d['min_range'] = None if d['min_range'] == math.inf else round(d['min_range'], 3)
print(json.dumps(data, indent=1))
