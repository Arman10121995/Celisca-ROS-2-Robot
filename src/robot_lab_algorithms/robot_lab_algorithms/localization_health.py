"""Localization health from scan-to-map agreement (V9).

Nav2 reports a goal reached against the localization estimate. Under sensor
faults that estimate drifted while the stack still reported success: 7.05 m
off on MuJoCo, and 0.84 m and 89 degrees off on PyBullet (2026-12-01). The
check here needs no truth: at the estimated pose, the scan's endpoints
should lie on the map's occupied cells. The score is the fraction of valid
beams whose endpoint is within ``tolerance`` of an occupied cell, averaged
over a short window. A low score says the estimate and the scan disagree.
It cannot tell which one is wrong (a faulted scan also scores low), so it
reports, it does not correct.
"""
from collections import deque
import math

import numpy as np

from robot_lab_algorithms.scan_matching import scan_points

DEFAULT_TOLERANCE_M = .15
DEFAULT_WINDOW_S = 2.
# Calibrated on the six R7.3 Gazebo and MuJoCo nav_maze bags (V9,
# 2026-12-01; docs/status/evidence/v9-localization-health-2026-12-01): per
# scan, 0.6 flagged no truth-pose scan, 5 % at 0.2 m off, 87 % at 0.5 m and
# 90 % at 20 degrees off.
DEFAULT_THRESHOLD = .6
MIN_BEAMS = 20


def match_fraction(occupancy, pose, points, tolerance=DEFAULT_TOLERANCE_M):
    """Fraction of robot-frame scan points within ``tolerance`` of an occupied cell at ``pose``."""
    if len(points) < MIN_BEAMS:
        return None
    c, s = math.cos(pose[2]), math.sin(pose[2])
    world = points @ np.array([[c, s], [-s, c]]) + np.asarray(pose[:2], dtype=float)
    distance = occupancy.distance_at(world)
    return float(np.mean(np.isfinite(distance) & (distance <= tolerance)))


def scan_fraction(occupancy, pose, scan, sensor_offset=(0., 0., 0.), tolerance=DEFAULT_TOLERANCE_M):
    points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                         scan.range_max, step=1, sensor_offset=sensor_offset)
    return match_fraction(occupancy, pose, points, tolerance)


class LocalizationHealth:
    """Windowed scan-to-map agreement with a healthy/degraded verdict."""

    def __init__(self, threshold=DEFAULT_THRESHOLD, window_s=DEFAULT_WINDOW_S):
        if not 0 < threshold < 1 or not window_s > 0:
            raise ValueError('Health threshold must lie in (0, 1) and the window be positive')
        self.threshold, self.window_s = threshold, window_s
        self.samples = deque()

    def add(self, t, fraction):
        if fraction is None:
            return
        self.samples.append((t, fraction))
        while self.samples and t - self.samples[0][0] > self.window_s:
            self.samples.popleft()

    def state(self):
        if not self.samples:
            return dict(score=None, healthy=None, samples=0)
        score = float(np.mean([f for _, f in self.samples]))
        return dict(score=round(score, 4), healthy=score >= self.threshold, samples=len(self.samples),
                    threshold=self.threshold, window_s=self.window_s)


def main(args=None):
    import json

    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformListener

    from robot_lab_algorithms.scan_matching import OccupancyMap

    def planar(transform):
        q, p = transform.rotation, transform.translation
        return np.array([p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))])

    class LocalizationHealthNode(Node):
        """Publishes /localization/health (JSON) from the scan at the map-frame estimate."""

        def __init__(self):
            super().__init__('localization_health')
            self.declare_parameter('global_frame', 'map')
            self.declare_parameter('base_frame', 'base_footprint')
            self.declare_parameter('threshold', DEFAULT_THRESHOLD)
            self.declare_parameter('window_s', DEFAULT_WINDOW_S)
            self.declare_parameter('tolerance_m', DEFAULT_TOLERANCE_M)
            self.declare_parameter('rate_hz', 5.)
            g = lambda name: self.get_parameter(name).value  # noqa: E731
            self.global_frame, self.base_frame = g('global_frame'), g('base_frame')
            self.tolerance, self.period = float(g('tolerance_m')), 1. / float(g('rate_hz'))
            self.health = LocalizationHealth(float(g('threshold')), float(g('window_s')))
            self.occupancy, self.last, self.offsets = None, -math.inf, {}
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.pub = self.create_publisher(String, '/localization/health', 10)

        def on_map(self, msg):
            self.occupancy = OccupancyMap.from_msg(msg)

        def on_scan(self, msg):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if self.occupancy is None or t - self.last < self.period:
                return
            from rclpy.time import Time
            try:
                stamp = Time.from_msg(msg.header.stamp)
                base = planar(self.buffer.lookup_transform(self.global_frame, self.base_frame, stamp).transform)
                if msg.header.frame_id not in self.offsets:
                    self.offsets[msg.header.frame_id] = planar(self.buffer.lookup_transform(
                        self.base_frame, msg.header.frame_id, Time()).transform)
            except Exception:
                return          # no estimate at this scan time: nothing to judge
            self.last = t
            self.health.add(t, scan_fraction(self.occupancy, base, msg, self.offsets[msg.header.frame_id],
                                             self.tolerance))
            state = dict(self.health.state(), stamp=t, pose=[round(float(v), 4) for v in base],
                         scope='Scan-to-map agreement at the estimate; a faulted scan also scores low')
            self.pub.publish(String(data=json.dumps(state)))

    rclpy.init(args=args)
    node = LocalizationHealthNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
