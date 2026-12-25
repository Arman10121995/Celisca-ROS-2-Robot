"""Localization and scan filtering for a planar scanner on known terrain (V4 terrain navigation, 2026-12-18).

A 2D lidar on a robot walking over hills hits the ground: in front when the
grade rises, behind when it falls.  On ``generated_hills`` (no walls) every
return of a Go2 on Isaac was ground.  Nav2 marked those returns as obstacles,
and AMCL matched them against an occupancy map that holds only the slopes
too steep to cross, so it drifted: 1.9 m truth error at a goal that AMCL put
0.25 m away (2026-12-18).

The terrain's elevation is known (the robot navigates on its generated map),
and those same ground returns locate the robot on it.  Given the true pose,
the raw hits of an 8 m Isaac line lay within 3 mm of the generated surface.
This node therefore

1. **localizes** (``localize``): each scan, it predicts the pose from the
   last estimate and the odometry increment, then searches a small window of
   (x, y, yaw) for the pose whose hit points lie closest to the surface
   (trimmed mean height error), blends toward it and publishes ``map ->
   odom``.  With too few returns, or no clear minimum, the odometry carries
   the estimate.  AMCL keeps running without broadcasting its transform.
2. **filters**: it republishes the scan with the ground returns (hits less
   than ``ground_clearance`` above the surface, or under it) set to ``inf``,
   so the costmaps see only objects that stand clear of the ground.  Without
   ``localize`` it filters at the ``map -> base`` pose that AMCL publishes.

A hit point needs the scanner's full pose in the map frame:

- x, y and yaw: the estimate (``map -> base``, planar);
- roll and pitch: the IMU orientation, gravity-referenced.  They tilt the
  scanner's position, and its beams too unless ``level_scan`` is set: the
  MuJoCo, PyBullet and Isaac bridges cast level rays from the sensor's
  position, while Gazebo's GPU lidar tilts with the body, like a real one.
  Gazebo's beams also point 0.40 deg below the scan plane (``beam_pitch_deg``;
  fitted from a ground-truth line: hits rose 7 mm per metre of range, and 4 mm
  median remained after the fit);
- height: the base rests on its lowest contact.  For each contact (feet, or
  the base itself for a wheeled footprint) the base height that puts it on
  the surface is ``h(contact) + radius - dz``, where ``dz`` is the contact's
  height relative to the base after tilting; the largest is the supporting
  one (a swing foot gives a lower value).

The feet measure the terrain too (2026-12-25).  With four on the ground, their
heights relative to each other, from the leg joints and the IMU, are the
surface's heights at four points around the robot.  At the true pose they agree
with the surface to 1-2 cm, and they need no scanner returns, so between
matches a Kalman filter on (x, y, yaw) corrects the odometry with them
(``TerrainLocalizer.update_feet``).  A humanoid has two feet, but the corners
of its flat soles, where the description gives them as collision spheres
(Unitree G1), are eight contacts; its head-height scanner gets no ground
returns, so they are its only correction.

Nav2 keeps planning on the static slope map: steep hillsides are lethal
there whatever the scan sees.  Limitations: the elevation is the generated
(quantised) surface, not a mapped one; on flat or uniformly sloped ground
the match has no minimum along the level direction and the odometry carries
the estimate; objects lower than the clearance are dropped with the ground.
"""
from __future__ import annotations

import json
import math
from collections import deque
from pathlib import Path

import numpy as np


class TerrainHeight:
    """Bilinear height of a generated terrain's quantised raster, in its map frame.

    The layout follows ``robot_lab_utils.heightfield``: elevation is the
    raster value over the raster's own maximum times the elevation range,
    row 0 is maximum +y, samples are cell-centred over ``size`` metres
    centred on the origin.  Outside the sampled area the height is NaN.
    """

    def __init__(self, heights, size_m):
        self.heights = np.asarray(heights, dtype=float)
        rows, columns = self.heights.shape
        if rows < 2 or columns < 2:
            raise ValueError('terrain raster needs at least 2x2 samples')
        self.size = float(size_m)
        self.cell = (self.size / columns, self.size / rows)

    @classmethod
    def from_manifest(cls, path):
        """A generated terrain (``robot_lab.terrain.v1`` manifest) -> its surface."""
        from PIL import Image
        path = Path(path)
        manifest = json.loads(path.read_text())
        if manifest.get('schema') != 'robot_lab.terrain.v1':
            raise ValueError('%s is not a robot_lab.terrain.v1 manifest' % path)
        with Image.open(path.parent / 'worlds' / ('%s.png' % manifest['id'])) as image:
            raster = np.asarray(image.convert('L'), dtype=float)   # as robot_lab_utils.heightfield
        peak = float(raster.max())
        if peak <= 0.0:
            raise ValueError('terrain raster has no positive elevation')
        heights = raster / peak * float(manifest['elevation']['max_m'])
        return cls(heights, manifest['inputs']['size_m'])

    def __call__(self, x, y):
        x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
        rows, columns = self.heights.shape
        column = (x + self.size / 2.0) / self.cell[0] - 0.5
        row = (self.size / 2.0 - y) / self.cell[1] - 0.5
        inside = (column >= 0) & (column <= columns - 1) & (row >= 0) & (row <= rows - 1)
        c0 = np.clip(np.floor(np.nan_to_num(column)), 0, columns - 2).astype(int)
        r0 = np.clip(np.floor(np.nan_to_num(row)), 0, rows - 2).astype(int)
        fc, fr = column - c0, row - r0
        h = self.heights
        value = ((1 - fr) * ((1 - fc) * h[r0, c0] + fc * h[r0, c0 + 1])
                 + fr * ((1 - fc) * h[r0 + 1, c0] + fc * h[r0 + 1, c0 + 1]))
        return np.where(inside, value, np.nan)


def rotation_z(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def tilt_matrix(orientation):
    """Roll/pitch part of a world <- body rotation (its yaw removed)."""
    yaw = math.atan2(orientation[1, 0], orientation[0, 0])
    return rotation_z(-yaw) @ orientation


def yaw_of(rotation):
    return math.atan2(rotation[1, 0], rotation[0, 0])


def base_height(height, base_xy, rotation, contacts, radius=0.0):
    """Base height that rests the lowest contact on the surface, or None if no contact is on it.

    ``rotation``: world <- base; ``contacts``: (N, 3) contact points in the
    base frame; ``radius``: contact sphere radius (feet), 0 for a footprint.
    """
    contacts = np.atleast_2d(np.asarray(contacts, dtype=float))
    world = contacts @ np.asarray(rotation).T
    ground = height(base_xy[0] + world[:, 0], base_xy[1] + world[:, 1])
    candidates = ground + radius - world[:, 2]
    candidates = candidates[np.isfinite(candidates)]
    return float(candidates.max()) if len(candidates) else None


def beam_directions(angles, pitch=0.0):
    """Unit beam directions in the scanner frame; ``pitch`` (rad) tips every beam below the scan plane."""
    angles = np.asarray(angles, dtype=float)
    return np.column_stack([math.cos(pitch) * np.cos(angles), math.cos(pitch) * np.sin(angles),
                            np.full(len(angles), -math.sin(pitch))])


def ground_returns(ranges, angle_min, angle_increment, origin, rotation, height, clearance,
                   range_min=0.0, range_max=math.inf, pitch=0.0):
    """Boolean mask of the returns that hit the ground.

    ``origin``: scanner position in the map frame; ``rotation``: map <- scanner
    (beam directions).  A return is ground when its hit point is less than
    ``clearance`` above the surface (or under it).  Invalid returns and hits
    off the raster are kept.
    """
    ranges = np.asarray(ranges, dtype=float)
    angles = angle_min + angle_increment * np.arange(len(ranges))
    valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges < range_max)
    directions = beam_directions(angles, pitch)
    points = np.asarray(origin, dtype=float) + (directions * np.where(valid, ranges, 0.0)[:, None]) \
        @ np.asarray(rotation).T
    surface = height(points[:, 0], points[:, 1])
    with np.errstate(invalid='ignore'):
        return valid & np.isfinite(surface) & (points[:, 2] - surface < clearance)


class Scanner:
    """The scanner and contacts in the base frame, and how its beams are cast."""

    def __init__(self, laser, laser_rotation=None, contacts=((0.0, 0.0, 0.0),), radius=0.0, level=False,
                 pitch=0.0):
        self.laser = np.asarray(laser, dtype=float)
        self.laser_rotation = np.eye(3) if laser_rotation is None else np.asarray(laser_rotation, dtype=float)
        self.contacts = np.atleast_2d(np.asarray(contacts, dtype=float))
        self.radius = float(radius)
        self.level = bool(level)
        self.pitch = float(pitch)      # beams below the scan plane (rad): Gazebo's GPU lidar, 0.40 deg

    def beams(self, rotation):
        """map <- scanner beam rotation for a base rotation (map <- base)."""
        full = rotation @ self.laser_rotation
        return rotation_z(yaw_of(full)) if self.level else full


def match_score(height, scanner, tilt, x, y, yaw, ranges, angles, trim=0.8):
    """Trimmed mean height of the scan's hit points above the surface, for base poses (x, y) at one yaw.

    ``x``, ``y``: arrays of candidate base positions; returns one score per
    candidate (NaN when the base is off the surface).
    """
    x, y = np.atleast_1d(np.asarray(x, dtype=float)), np.atleast_1d(np.asarray(y, dtype=float))
    rotation = rotation_z(yaw) @ tilt
    feet = scanner.contacts @ rotation.T
    ground = height(x[:, None] + feet[None, :, 0], y[:, None] + feet[None, :, 1]) + scanner.radius - feet[None, :, 2]
    with np.errstate(invalid='ignore'):
        z = np.nanmax(np.where(np.isfinite(ground), ground, -np.inf), axis=1)
    laser = rotation @ scanner.laser
    directions = beam_directions(angles, scanner.pitch) @ scanner.beams(rotation).T
    hits = directions * np.asarray(ranges, dtype=float)[:, None]
    surface = height(x[:, None] + laser[0] + hits[None, :, 0], y[:, None] + laser[1] + hits[None, :, 1])
    error = np.abs(z[:, None] + laser[2] + hits[None, :, 2] - surface)
    error = np.sort(np.where(np.isfinite(error), error, np.inf), axis=1)
    keep = max(1, int(trim * error.shape[1]))
    score = error[:, :keep].mean(axis=1)
    return np.where(np.isfinite(z) & np.isfinite(score), score, np.nan)


def match_pose(height, scanner, tilt, predicted, ranges, angles, window=0.3, step=0.05,
               yaw_window=math.radians(3.0), yaw_step=math.radians(1.0), trim=0.8):
    """Best (x, y, yaw) near ``predicted`` for one scan -> (pose, best score, score at the prediction)."""
    offsets = np.arange(-window, window + 1e-9, step)
    gx, gy = np.meshgrid(offsets, offsets)
    x, y = predicted[0] + gx.ravel(), predicted[1] + gy.ravel()
    at_prediction = float(match_score(height, scanner, tilt, predicted[0], predicted[1], predicted[2],
                                      ranges, angles, trim)[0])
    best = (math.inf, predicted)
    for dyaw in np.arange(-yaw_window, yaw_window + 1e-9, yaw_step):
        yaw = predicted[2] + dyaw
        scores = match_score(height, scanner, tilt, x, y, yaw, ranges, angles, trim)
        if np.all(np.isnan(scores)):
            continue
        k = int(np.nanargmin(scores))
        if scores[k] < best[0]:
            best = (float(scores[k]), (float(x[k]), float(y[k]), float(yaw)))
    return best[1], best[0], at_prediction


def standing(contacts, tilt, flatness=0.04):
    """Whether four or more contacts lie within ``flatness`` (m) of one plane: no foot is swinging."""
    feet = np.atleast_2d(np.asarray(contacts, dtype=float)) @ np.asarray(tilt).T
    if len(feet) < 4 or not np.isfinite(feet).all():
        return False                       # three or fewer always share a plane
    a = np.column_stack([feet[:, :2], np.ones(len(feet))])
    return bool(np.ptp(feet[:, 2] - a @ np.linalg.lstsq(a, feet[:, 2], rcond=None)[0]) < flatness)


def compose(a, b):
    """Planar pose composition a * b, poses (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


class TerrainLocalizer:
    """map <- odom from odometry and terrain matches (no ROS)."""

    def __init__(self, height, initial, blend=0.5, min_returns=30, min_gain=0.002, max_score=0.05,
                 foot_sigma=0.04, drift=0.3, yaw_drift=0.02, foot_step=0.05, foot_gate=3.0,
                 flatness=0.04, **search):
        self.height = height
        self.map_odom = None
        self.initial = tuple(initial)
        self.blend, self.min_returns, self.min_gain, self.max_score = blend, min_returns, min_gain, max_score
        self.search = search
        self.matched = self.skipped = 0
        # Foot heights: their noise (m), and the odometry's drift in m and rad per sqrt(m) walked.
        self.foot_sigma, self.foot_step, self.foot_gate = foot_sigma, foot_step, foot_gate
        self.flatness = flatness
        self.drift = np.array([drift, drift, yaw_drift]) * math.sqrt(0.05)
        self.covariance = np.diag([0.03, 0.03, 0.01]) ** 2
        self.last_odom = None
        self.walked = 0.0
        self.foot_updates = 0

    def reset(self, map_base, odom_base):
        self.map_odom = compose(map_base, inverse(odom_base))

    def relocate(self, map_base, odom_base):
        """An operator's pose: forget the drift so far."""
        self.reset(map_base, odom_base)
        self.covariance = np.diag([0.1, 0.1, 0.05]) ** 2
        self.last_odom = tuple(odom_base)

    def propagate(self, odom_base):
        """Grow the covariance by the motion since the last call; returns the predicted pose."""
        pose = self.predict(odom_base)
        if self.last_odom is not None:
            step = compose(inverse(self.last_odom), odom_base)
            distance = math.hypot(step[0], step[1])
            heading = pose[2] - step[2]
            c, s = math.cos(heading), math.sin(heading)
            motion = np.eye(3)
            motion[0, 2], motion[1, 2] = -s * step[0] - c * step[1], c * step[0] - s * step[1]
            self.covariance = motion @ self.covariance @ motion.T + np.diag(self.drift ** 2 * distance)
            self.walked += distance
        self.last_odom = tuple(odom_base)
        return pose

    def update_feet(self, odom_base, contacts, tilt):
        """The contacts' heights relative to their mean against the surface's; returns the map <- base estimate."""
        pose = self.propagate(odom_base)
        if self.walked < self.foot_step or not standing(contacts, tilt, self.flatness):
            return pose
        self.walked = 0.0
        feet = np.asarray(contacts, dtype=float) @ np.asarray(tilt).T

        def heights(x, y, yaw):
            p = feet @ rotation_z(yaw).T
            z = self.height(x + p[:, 0], y + p[:, 1])
            return z - z.mean()

        state = np.array(pose)
        slope = np.column_stack([(heights(*(state + d)) - heights(*(state - d))) / (2.0 * d.sum())
                                 for d in np.diag([0.1, 0.1, 0.02])])
        error = feet[:, 2] - feet[:, 2].mean() - heights(*state)
        if not (np.isfinite(error).all() and np.isfinite(slope).all()):
            return pose
        spread = slope @ self.covariance @ slope.T + self.foot_sigma ** 2 * np.eye(len(error))
        if error @ np.linalg.solve(spread, error) > self.foot_gate ** 2 * len(error):
            return pose
        gain = self.covariance @ slope.T @ np.linalg.inv(spread)
        self.covariance = (np.eye(3) - gain @ slope) @ self.covariance
        pose = tuple(float(v) for v in state + gain @ error)
        self.foot_updates += 1
        self.reset(pose, odom_base)
        return pose

    def predict(self, odom_base):
        """The map <- base estimate from odometry alone (anchoring at the initial pose first)."""
        if self.map_odom is None:
            self.reset(self.initial, odom_base)
        return compose(self.map_odom, odom_base)

    def update(self, odom_base, scanner, tilt, ranges, angles):
        """One scan at odometry pose ``odom_base``; returns the map <- base estimate."""
        predicted = self.propagate(odom_base)
        ranges, angles = np.asarray(ranges, dtype=float), np.asarray(angles, dtype=float)
        if len(ranges) < self.min_returns:
            self.skipped += 1
            return predicted
        pose, score, at_prediction = match_pose(self.height, scanner, tilt, predicted, ranges, angles,
                                                **self.search)
        # A clear minimum only: on flat or uniformly sloped ground every pose fits alike.
        if not (score <= self.max_score and at_prediction - score >= self.min_gain):
            self.skipped += 1
            return predicted
        self.matched += 1
        w = self.blend
        dyaw = math.atan2(math.sin(pose[2] - predicted[2]), math.cos(pose[2] - predicted[2]))
        estimate = (predicted[0] + w * (pose[0] - predicted[0]), predicted[1] + w * (pose[1] - predicted[1]),
                    predicted[2] + w * dyaw)
        # The match's own error is about its search step.
        self.covariance = ((1.0 - w) ** 2 * self.covariance
                           + w ** 2 * np.diag([0.05, 0.05, math.radians(1.0)]) ** 2)
        self.reset(estimate, odom_base)
        return estimate


def main(args=None):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Imu, LaserScan
    from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

    from robot_lab_algorithms.leg_odometry import LegKinematics, quaternion_matrix

    def transform_matrix(t):
        q, p = t.transform.rotation, t.transform.translation
        return quaternion_matrix(q.x, q.y, q.z, q.w), np.array([p.x, p.y, p.z])

    def planar(t):
        rotation, position = transform_matrix(t)
        return (float(position[0]), float(position[1]), yaw_of(rotation))

    class TerrainLocalization(Node):
        def __init__(self):
            super().__init__('terrain_localization')
            for name, default in (('terrain_manifest', ''), ('input_topic', '/scan_raw'), ('output_topic', '/scan'),
                                  ('imu_topic', '/imu/out'), ('map_frame', 'map'), ('odom_frame', 'odom'),
                                  ('base_frame', 'base'), ('robot_description', ''), ('contact_radius', 0.02),
                                  ('ground_clearance', 0.25), ('initial_pose', [0.0, 0.0, 0.0]),
                                  ('level_scan', False), ('localize', True), ('transform_tolerance', 1.0),
                                  ('beam_pitch_deg', 0.0)):
                self.declare_parameter(name, default)
            self.declare_parameter('contact_frames', [''])
            g = lambda name: self.get_parameter(name).value  # noqa: E731
            self.height = TerrainHeight.from_manifest(str(g('terrain_manifest')))
            self.clearance = float(g('ground_clearance'))
            self.level_scan = bool(g('level_scan'))
            self.beam_pitch = math.radians(float(g('beam_pitch_deg')))
            self.radius = float(g('contact_radius'))
            self.tolerance = Duration(seconds=float(g('transform_tolerance')))
            self.map_frame, self.odom_frame, self.base_frame = g('map_frame'), g('odom_frame'), g('base_frame')
            contacts = [f for f in (g('contact_frames') or []) if f]
            self.soles = {}                # foot link: its sole's corners in the link frame
            if not contacts and str(g('robot_description')).strip():
                try:
                    legs = LegKinematics(str(g('robot_description')), base_link=self.base_frame)
                    contacts = legs.foot_links
                    self.soles = {f: centres for f, (_, centres) in legs.foot_balls.items() if len(centres) > 1}
                    if self.soles:
                        self.radius = max(legs.foot_balls[f][0] for f in self.soles)
                except ValueError:
                    contacts = []
            # No feet: the base frame is a footprint on the ground.
            self.contacts = contacts
            if not contacts:
                self.radius = 0.0
            initial = tuple(float(v) for v in g('initial_pose'))
            # Two flat soles on the ground show a lifted one less than four feet do, and measure the ground
            # closer: 2 cm fitted three recorded G1 runs best (2026-12-25).
            feet = {'flatness': 0.02, 'foot_sigma': 0.02} if self.soles else {}
            self.localizer = TerrainLocalizer(self.height, initial, **feet) if bool(g('localize')) else None
            self.initial = initial
            self.tf = Buffer(cache_time=Duration(seconds=10.0))
            self.listener = TransformListener(self.tf, self)
            self.broadcaster = TransformBroadcaster(self) if self.localizer else None
            self.imu = None
            self.imu_history = deque(maxlen=200)
            self.imu_frame_warned = False
            self.dropped = self.total = self.scans = self.unfiltered = 0
            # Reliable, so reliable and best-effort subscribers both receive it.
            self.pub = self.create_publisher(LaserScan, str(g('output_topic')), 10)
            if self.localizer:
                self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/terrain_localization/pose', 10)
                self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 10)
            self.create_subscription(Imu, str(g('imu_topic')), self.on_imu, qos_profile_sensor_data)
            self.create_subscription(LaserScan, str(g('input_topic')), self.on_scan, qos_profile_sensor_data)
            self.create_timer(10.0, self.report)
            if self.localizer:
                # Republish the latest correction between scans: a slow scan stream (G1 on MuJoCo, 95 scans in
                # 54 s of simulation) otherwise left map -> odom stale for the controller (2026-12-18).
                self.last_map_odom = None
                self.create_timer(0.1, self.republish)
                if sum(len(self.soles.get(f, (0,))) for f in self.contacts) >= 4:
                    self.create_timer(0.02, self.on_feet)
            self.get_logger().info('terrain localization: %s -> %s, localize %s, clearance %.2f m, contacts %s'
                                   % (g('input_topic'), g('output_topic'), bool(self.localizer), self.clearance,
                                      ', '.join(self.contacts) or self.base_frame))

        def on_imu(self, msg):
            q = msg.orientation
            self.imu = (msg.header.frame_id, quaternion_matrix(q.x, q.y, q.z, q.w))
            self.imu_history.append((Time.from_msg(msg.header.stamp).nanoseconds, self.imu[1]))

        def imu_at(self, stamp):
            """The IMU orientation nearest the scan's stamp: a trotting trunk pitches within a scan period."""
            t = Time.from_msg(stamp).nanoseconds
            return min(self.imu_history, key=lambda sample: abs(sample[0] - t))[1] if self.imu_history else self.imu[1]

        def lookup(self, target, source, stamp):
            """The transform at the scan's stamp, else the newest one."""
            try:
                return self.tf.lookup_transform(target, source, Time.from_msg(stamp))
            except TransformException:
                return self.tf.lookup_transform(target, source, Time())

        def on_initial_pose(self, msg):
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            try:
                odom_base = planar(self.tf.lookup_transform(self.odom_frame, self.base_frame, Time()))
            except TransformException:
                return
            self.localizer.relocate(pose, odom_base)
            self.get_logger().info('terrain localization: pose set to (%.2f, %.2f, %.2f)' % pose)

        def base_from_imu(self):
            try:
                rotation, _ = transform_matrix(self.tf.lookup_transform(self.base_frame, self.imu[0], Time()))
            except TransformException:
                # An IMU frame outside the description (G1's spawner stamps imu_link; its URDF has
                # imu_in_pelvis): the simulators report the base orientation, as leg_odometry assumes.
                if not self.imu_frame_warned:
                    self.get_logger().warning('terrain localization: no transform %s -> %s; using the IMU '
                                              'orientation as the base orientation' % (self.base_frame, self.imu[0]))
                    self.imu_frame_warned = True
                rotation = np.eye(3)
            return rotation

        def contact_points(self, transforms):
            """Contacts in the base frame from the contact frames' transforms: sole corners, else frame origins."""
            points = []
            for frame, transform in zip(self.contacts, transforms):
                rotation, position = transform_matrix(transform)
                points.extend(position + self.soles.get(frame, np.zeros((1, 3))) @ rotation.T)
            return points

        def on_feet(self):
            """Correct the estimate with the feet between scans."""
            if self.imu is None or self.last_map_odom is None:
                return
            try:
                # One stamp for feet, odometry and tilt: the newest that has them all.
                newest = min((self.tf.get_latest_common_time(self.odom_frame, f) for f in self.contacts),
                             key=lambda t: t.nanoseconds)
                stamp = newest.to_msg()
                contacts = self.contact_points([self.tf.lookup_transform(self.base_frame, f, newest)
                                                for f in self.contacts])
                odom_base = planar(self.tf.lookup_transform(self.odom_frame, self.base_frame, newest))
            except TransformException:
                return
            tilt = tilt_matrix(self.imu_at(stamp) @ self.base_from_imu().T)
            updates = self.localizer.foot_updates
            pose = self.localizer.update_feet(odom_base, contacts, tilt)
            if self.localizer.foot_updates > updates:
                self.publish_estimate(stamp, pose, odom_base)

        def scanner(self, frame, stamp):
            imu_rotation = self.base_from_imu()
            laser_rotation, laser = transform_matrix(self.tf.lookup_transform(self.base_frame, frame, Time()))
            contacts = self.contact_points([self.lookup(self.base_frame, f, stamp)
                                            for f in self.contacts]) or [np.zeros(3)]
            tilt = tilt_matrix(self.imu_at(stamp) @ imu_rotation.T)     # world <- base, yaw removed
            return Scanner(laser, laser_rotation, contacts, self.radius, self.level_scan, self.beam_pitch), tilt

        def on_scan(self, msg):
            self.scans += 1
            mask = None
            ranges = np.asarray(msg.ranges, dtype=float)
            angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
            valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges < msg.range_max)
            try:
                scanner, tilt = None, None
                if self.imu is not None:
                    try:
                        scanner, tilt = self.scanner(msg.header.frame_id, msg.header.stamp)
                    except TransformException:
                        pass                          # no scanner geometry yet: odometry carries the estimate
                if self.localizer:
                    odom_base = planar(self.lookup(self.odom_frame, self.base_frame, msg.header.stamp))
                    pose = (self.localizer.update(odom_base, scanner, tilt, ranges[valid], angles[valid])
                            if scanner is not None else self.localizer.predict(odom_base))
                    self.publish_estimate(msg.header.stamp, pose, odom_base)
                else:
                    pose = planar(self.lookup(self.map_frame, self.base_frame, msg.header.stamp))
                if scanner is not None:
                    rotation = rotation_z(pose[2]) @ tilt
                    z = base_height(self.height, pose[:2], rotation, scanner.contacts, scanner.radius)
                    if z is not None:
                        origin = np.array([pose[0], pose[1], z]) + rotation @ scanner.laser
                        mask = ground_returns(ranges, msg.angle_min, msg.angle_increment, origin,
                                              scanner.beams(rotation), self.height, self.clearance,
                                              msg.range_min, msg.range_max, scanner.pitch)
            except TransformException:
                mask = None
            if mask is None:
                # No pose yet: pass the scan through rather than starve the consumers.
                self.unfiltered += 1
                self.pub.publish(msg)
                return
            self.total += int(valid.sum())
            self.dropped += int(mask.sum())
            ranges[mask] = math.inf
            msg.ranges = ranges.tolist()
            self.pub.publish(msg)

        def republish(self):
            if self.last_map_odom is not None:
                self.send_map_odom(self.get_clock().now(), self.last_map_odom)

        def send_map_odom(self, time, map_odom):
            t = TransformStamped()
            # Future-dated like AMCL's, so lookups at the newest odometry succeed.
            t.header.stamp = (time + self.tolerance).to_msg()
            t.header.frame_id, t.child_frame_id = self.map_frame, self.odom_frame
            t.transform.translation.x, t.transform.translation.y = map_odom[0], map_odom[1]
            t.transform.rotation.z, t.transform.rotation.w = math.sin(map_odom[2] / 2), math.cos(map_odom[2] / 2)
            self.broadcaster.sendTransform(t)

        def publish_estimate(self, stamp, pose, odom_base):
            self.last_map_odom = compose(pose, inverse(odom_base))
            self.send_map_odom(Time.from_msg(stamp), self.last_map_odom)
            p = PoseWithCovarianceStamped()
            p.header.stamp, p.header.frame_id = stamp, self.map_frame
            p.pose.pose.position.x, p.pose.pose.position.y = pose[0], pose[1]
            p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
            self.pose_pub.publish(p)

        def report(self):
            if self.scans:
                matched = (', %d matched, %d on odometry, %d foot updates'
                           % (self.localizer.matched, self.localizer.skipped, self.localizer.foot_updates)
                           if self.localizer else '')
                self.get_logger().info('terrain localization: %d scans (%d unfiltered)%s, %d of %d returns '
                                       'dropped as ground' % (self.scans, self.unfiltered, matched,
                                                              self.dropped, self.total))

    rclpy.init(args=args)
    node = TerrainLocalization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
