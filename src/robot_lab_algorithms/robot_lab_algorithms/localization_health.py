"""Localization health from scan-to-map agreement (V9).

Nav2 reports a goal reached against the localization estimate. Under sensor
faults that estimate drifted while the stack still reported success: 7.05 m
off on MuJoCo, and 0.84 m and 89 degrees off on PyBullet (2026-12-01). The
check here needs no truth: at the estimated pose, the scan's endpoints
should lie on the map's occupied cells. The score is the fraction of valid
beams whose endpoint is within ``tolerance`` of an occupied cell, averaged
over a short window. A low score says the estimate and the scan disagree.
It cannot tell which one is wrong (a faulted scan also scores low), so by
default it reports and does not correct. With ``relocalize`` on, a score
below ``relocalize_below`` for ``relocalize_after_s`` starts a scan-to-map search around the
estimate (``relocalize``), and a clearly better pose goes to AMCL as
``/initialpose``.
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
PENDING_SCANS = 30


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


# Relocalization (opt-in): a wide correlative search around the estimate,
# accepted only when the scan fits the found pose well and clearly better
# than the estimate, so a symmetric map does not move a good estimate.
RELOCALIZE_RADIUS_M = 1.
# The search starts when the windowed score has been below this for
# relocalize_after_s. At the 0.6 verdict threshold a 0.1 rad/s gyro bias had
# turned the estimate 12-15 deg before a correction, and goals landed up to
# 16 deg off (2026-12-03). The accept rules below, not the trigger, protect
# a good estimate.
RELOCALIZE_BELOW = .8
RELOCALIZE_ACCEPT = .8
RELOCALIZE_GAIN = .25
# A drifting estimate moves away from truth as the robot travels; a faulted
# scan makes the score collapse at once. A correction may shift the estimate
# at most this much plus this share of the distance travelled since the score
# was last at or above relocalize_below: ranges read 0.6 m short (PyBullet phantom-near, 2026-12-03)
# fitted a pose 0.73 m from a good estimate after ~0.3 m of travel.
RELOCALIZE_SHIFT_M = .3
RELOCALIZE_SHIFT_PER_M = .3


def relocalize(occupancy, pose, points, radius=RELOCALIZE_RADIUS_M, accept=RELOCALIZE_ACCEPT,
               gain=RELOCALIZE_GAIN, tolerance=DEFAULT_TOLERANCE_M, max_shift=None):
    """Search ``radius`` and every heading around ``pose`` for the scan's best fit.

    Returns (pose or None, report). The pose is None unless its match fraction
    reaches ``accept``, beats the estimate's by ``gain`` and, when given, moves
    the estimate no more than ``max_shift``.
    """
    from robot_lab_algorithms.scan_matching import CorrelativeMatcher
    current = match_fraction(occupancy, pose, points, tolerance)
    if current is None:
        return None, dict(current=None, reason='too few beams')
    matcher = CorrelativeMatcher(occupancy)
    sub = points[::max(1, len(points) // 90)]
    found = matcher._search(sub, np.asarray(pose, dtype=float), radius, .1, math.pi, math.radians(5.))
    found = matcher.match(points, found)
    fraction = match_fraction(occupancy, found, points, tolerance)
    report = dict(current=round(current, 4), found=round(fraction, 4),
                  pose=[round(float(v), 4) for v in found],
                  shift_m=round(float(np.hypot(*(found[:2] - pose[:2]))), 4),
                  turn_rad=round(float(math.remainder(found[2] - pose[2], 2 * math.pi)), 4))
    if fraction < accept or fraction < current + gain:
        report['reason'] = 'no pose fits clearly better'
        return None, report
    if max_shift is not None and report['shift_m'] > max_shift:
        report.update(reason='shift beyond what the travel since the last healthy score explains',
                      max_shift_m=round(float(max_shift), 4))
        return None, report
    return found, report


# A correction fits the scan's time, but AMCL applies it at its next update,
# and when it cannot look odometry up at the message's stamp it applies the
# pose without the motion since then. During a recovery spin (PyBullet
# small_house, 2026-12-06), 29 deg of turning between the scan and AMCL's
# update made a good -11.5 deg correction a 43 deg error. A correction is
# carried along odometry to its newest transform and stamped there, and none
# is tried while the robot turns faster than this.
RELOCALIZE_MAX_TURN_RATE = .4
TURN_RATE_WINDOW_S = .25


def relative(a, b):
    """The planar motion from pose ``a`` to pose ``b``, in ``a``'s frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, math.remainder(b[2] - a[2], 2 * math.pi)])


def carry_forward(found, odom_then, odom_now):
    """The map pose ``found`` at the scan, moved by the odometry since then."""
    d = relative(odom_then, odom_now)
    c, s = math.cos(found[2]), math.sin(found[2])
    return np.array([found[0] + c * d[0] - s * d[1], found[1] + s * d[0] + c * d[1],
                     math.remainder(found[2] + d[2], 2 * math.pi)])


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
    from geometry_msgs.msg import PoseWithCovarianceStamped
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
            self.declare_parameter('odom_frame', 'odom')
            self.declare_parameter('threshold', DEFAULT_THRESHOLD)
            self.declare_parameter('window_s', DEFAULT_WINDOW_S)
            self.declare_parameter('tolerance_m', DEFAULT_TOLERANCE_M)
            self.declare_parameter('rate_hz', 5.)
            self.declare_parameter('relocalize', False)
            # A 0.1 rad/s gyro bias turns the estimate ~6 deg/s: with 2 s and 5 s,
            # 16 deg built up between corrections (PyBullet, 2026-12-03).
            self.declare_parameter('relocalize_below', RELOCALIZE_BELOW)
            self.declare_parameter('relocalize_after_s', 1.)
            self.declare_parameter('relocalize_period_s', 2.)
            self.declare_parameter('relocalize_max_turn_rate', RELOCALIZE_MAX_TURN_RATE)
            g = lambda name: self.get_parameter(name).value  # noqa: E731
            self.global_frame, self.base_frame = g('global_frame'), g('base_frame')
            self.odom_frame, self.max_turn_rate = g('odom_frame'), float(g('relocalize_max_turn_rate'))
            self.tolerance, self.period = float(g('tolerance_m')), 1. / float(g('rate_hz'))
            self.health = LocalizationHealth(float(g('threshold')), float(g('window_s')))
            self.relocalize, self.relocalize_below = bool(g('relocalize')), float(g('relocalize_below'))
            self.relocalize_after, self.relocalize_period = float(g('relocalize_after_s')), float(g('relocalize_period_s'))
            self.degraded_since, self.last_attempt, self.attempts, self.accepted = None, -math.inf, 0, 0
            self.last_report, self.corrections = None, []
            # Estimate travel since the last healthy score (the shift gate).
            self.previous_base, self.travelled = None, 0.
            self.occupancy, self.last, self.offsets = None, -math.inf, {}
            self.skipped, self.pending = {}, deque(maxlen=PENDING_SCANS)
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
            self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
            self.pub = self.create_publisher(String, '/localization/health', 10)
            self.initial_pose = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        def on_map(self, msg):
            self.occupancy = OccupancyMap.from_msg(msg)

        def on_scan(self, msg):
            # The estimate at a scan's time can arrive after the scan: on Isaac under
            # the gyro fault, odom -> base trailed every scan by 33-50 ms and no scan
            # was judged (2026-12-03). Keep the last scans and judge the newest one
            # whose estimate is already known.
            self.pending.append(msg)
            from rclpy.time import Time
            for scan in reversed(self.pending):
                t = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
                if t - self.last < self.period:
                    return
                if self.occupancy is None:
                    self.skip('no map', t)
                    return
                if self.buffer.can_transform(self.global_frame, self.base_frame, Time.from_msg(scan.header.stamp)):
                    break
            else:
                # Usually the newest scan waits one callback for its estimate; say so
                # only when none of the kept scans has one.
                if len(self.pending) == self.pending.maxlen:
                    self.skip('no estimate at any of the last %d scans' % len(self.pending), t)
                return
            msg = scan
            self.pending.clear()
            try:
                base = planar(self.buffer.lookup_transform(self.global_frame, self.base_frame,
                                                           Time.from_msg(msg.header.stamp)).transform)
                if msg.header.frame_id not in self.offsets:
                    self.offsets[msg.header.frame_id] = planar(self.buffer.lookup_transform(
                        self.base_frame, msg.header.frame_id, Time()).transform)
            except Exception as exc:
                self.skip('%s: %s' % (type(exc).__name__, exc), t)
                return          # no estimate at this scan time: nothing to judge
            self.last = t
            offset = self.offsets[msg.header.frame_id]
            self.health.add(t, scan_fraction(self.occupancy, base, msg, offset, self.tolerance))
            state = self.health.state()
            low = state['score'] is not None and state['score'] < self.relocalize_below
            if not low:
                self.travelled = 0.
            elif self.previous_base is not None:
                self.travelled += float(np.hypot(*(base[:2] - self.previous_base[:2])))
            self.previous_base = base
            if low:
                self.degraded_since = t if self.degraded_since is None else self.degraded_since
            else:
                self.degraded_since = None
            if (self.relocalize and self.degraded_since is not None and t - self.degraded_since >= self.relocalize_after
                    and t - self.last_attempt >= self.relocalize_period):
                self.try_relocalize(msg, base, offset, t)
            state = dict(state, stamp=t, pose=[round(float(v), 4) for v in base],
                         scope='Scan-to-map agreement at the estimate; a faulted scan also scores low')
            if self.relocalize:
                state.update(relocalization=dict(attempts=self.attempts, accepted=self.accepted,
                                                 last=self.last_report, corrections=self.corrections))
            self.pub.publish(String(data=json.dumps(state)))

        def skip(self, reason, t):
            """Count scans that could not be judged; say why at most every 10 s."""
            key = reason.split(':')[0]
            self.skipped[key] = self.skipped.get(key, 0) + 1
            self.get_logger().warn('Scans not judged %s; last at %.2f s: %s' % (self.skipped, t, reason[:200]),
                                   throttle_duration_sec=10.)

        def odometry(self, stamp):
            transform = self.buffer.lookup_transform(self.odom_frame, self.base_frame, stamp)
            return planar(transform.transform), transform.header.stamp

        def try_relocalize(self, msg, base, offset, t):
            from rclpy.duration import Duration
            from rclpy.time import Time
            scan_time = Time.from_msg(msg.header.stamp)
            try:
                odom_then, _ = self.odometry(scan_time)
                odom_now, now_stamp = self.odometry(Time())
            except Exception as exc:
                self.last_report = dict(stamp=t, accepted=False, reason='no odometry: %s' % str(exc)[:120])
                return
            try:
                earlier, _ = self.odometry(scan_time - Duration(seconds=TURN_RATE_WINDOW_S))
                rate = abs(math.remainder(odom_then[2] - earlier[2], 2 * math.pi)) / TURN_RATE_WINDOW_S
            except Exception:
                rate = 0.       # too early in the buffer to tell
            if rate > self.max_turn_rate:
                # Not an attempt: the next judged scan tries again.
                self.last_report = dict(stamp=t, accepted=False, reason='turning %.2f rad/s' % rate)
                return
            self.last_attempt, self.attempts = t, self.attempts + 1
            points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
                                 step=1, sensor_offset=offset)
            found, report = relocalize(self.occupancy, base, points, tolerance=self.tolerance,
                                       max_shift=RELOCALIZE_SHIFT_M + RELOCALIZE_SHIFT_PER_M * self.travelled)
            report['travelled_m'] = round(self.travelled, 3)
            self.last_report = dict(report, stamp=t, accepted=found is not None)
            if found is None:
                return
            self.accepted += 1
            self.corrections = (self.corrections + [dict(stamp=round(t, 3), shift_m=report['shift_m'],
                                                         turn_rad=report['turn_rad'])])[-20:]
            found = carry_forward(found, odom_then, odom_now)
            pose = PoseWithCovarianceStamped()
            pose.header.frame_id, pose.header.stamp = self.global_frame, now_stamp
            pose.pose.pose.position.x, pose.pose.pose.position.y = float(found[0]), float(found[1])
            pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(found[2] / 2), math.cos(found[2] / 2)
            pose.pose.covariance[0] = pose.pose.covariance[7] = .05 ** 2
            pose.pose.covariance[35] = math.radians(3.) ** 2
            self.initial_pose.publish(pose)
            # The estimate is replaced: judge the new one from fresh scans.
            self.health.samples.clear()
            self.degraded_since = None
            self.get_logger().warn('Relocalized %.2f m, %.1f deg: match %.2f -> %.2f' % (
                report['shift_m'], math.degrees(report['turn_rad']), report['current'], report['found']))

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
