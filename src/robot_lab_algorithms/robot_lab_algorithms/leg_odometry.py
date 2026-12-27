"""Leg kinematic odometry for walking robots (P7 mapping and navigation).

A foot in stance does not move in the world.  Its position in the base
frame, p_i(q), comes from the URDF kinematic chain, so

    0 = v_b + w_b x p_i + J_i(q) qdot      =>      v_b = -(J_i(q) qdot + w_b x p_i)

with v_b, w_b the base linear and angular velocity in the base frame (w_b
from the IMU gyro).  Each foot gives one such estimate; the stance feet are
chosen in two steps:

1. candidates: feet within ``stance_height`` of the lowest foot, measured
   from the least-squares plane through the feet in the gravity-aligned base
   frame (IMU roll and pitch), so that a slope does not hide the uphill feet;
   with fewer than three feet, measured along gravity;
2. stance: candidates whose estimate lies within a gate of the previous
   velocity (``gate + gate_per_speed * |v|``) - a foot in swing moves at
   about twice the body speed, so its estimate is far off.  If none passes,
   the previous velocity is held for up to ``hold`` seconds, then the
   candidate closest to it is used.

A ball foot is not a point: it rolls over its contact as the leg sweeps, so
its centre moves at w_f x (r n) in stance (w_f the foot's angular velocity in
the world, r its radius, n the ground normal), and

    v_b = w_f x (r n) - (J_i(q) qdot + w_b x p_i)

Without that term the estimate read 5-11% short on every quadruped
(2026-12-25).  r comes from the foot link's collision sphere.  A flat foot
whose collision shapes are spheres at the corners of its sole (Unitree G1)
pivots on its lowest corner as it lands and pushes off, not on its ankle: the
same term applies with that corner's sphere.  Other feet keep r = 0.

The estimate is the per-axis median over stance feet, low-passed with time
constant ``tau``.  Position is integrated in the plane with the IMU yaw.

Height alone is not enough: the Go2 himloco trot lifts its feet only a few
millimetres, so a 2 cm height window counted swing feet as stance and the
estimate read 34% short (MuJoCo, 2026-10-13); the velocity gate cut that to
3.7%, the remainder being foot slip in stance.

Joints and IMU must be of the same instant.  The simulators publish the joint
states first, so the latest IMU message was always one sample (20 ms) old.  On
MuJoCo recordings of four robots, the matching sample cut the 99th percentile
of the error per step by 35 to 73% (2026-12-27).  ``StatePairing`` waits for
the IMU sample that belongs to the joints.

When a foot lands, the joint speeds of all legs are briefly wrong and no foot
agrees with the last velocity.  Holding that velocity for 0.05 s cut the mean
largest step error on MuJoCo from 53 to 38 mm on the B2, 20 to 11 mm on the A1,
18 to 10 mm on the Go2 and 15 to 8 mm on the G1; holding it for longer made the
error over 1 s worse on the A1 and G1 (2026-12-27).

The node publishes ``nav_msgs/Odometry`` (twist in the base frame with its roll
and pitch removed, angular z the yaw rate) for the
EKF's odom0, replacing the wheel odometry that a walking robot does not
have.  It uses only joint states, the IMU and the robot description - no
simulator truth.

Limits: no foot slip model, a flat humanoid foot without sole spheres is represented by its ankle
origin, and a wheeled foot (Go2W) violates the stance
assumption.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET

import numpy as np


# ---------------------------------------------------------------------------
# Kinematics (pure, unit-tested without ROS)
# ---------------------------------------------------------------------------

def _rpy_matrix(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _axis_angle(axis, angle):
    axis = np.asarray(axis, dtype=float)
    axis = axis / max(np.linalg.norm(axis), 1e-12)
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return np.array([[t * x * x + c, t * x * y - s * z, t * x * z + s * y],
                     [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
                     [t * x * z - s * y, t * y * z + s * x, t * z * z + c]])


def quaternion_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Joint:
    def __init__(self, element):
        self.name = element.get('name')
        self.type = element.get('type')
        self.parent = element.find('parent').get('link')
        self.child = element.find('child').get('link')
        origin = element.find('origin')
        xyz = [float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()]
        rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
        self.translation = np.array(xyz)
        self.rotation = _rpy_matrix(*rpy)
        axis = element.find('axis')
        self.axis = np.array([float(v) for v in axis.get('xyz').split()]) if axis is not None else np.array([1.0, 0, 0])


def _collision_balls(root, link):
    """(radius, (N, 3) centres in the link frame) of a link whose collision shapes are equal spheres, else (0, one 0)."""
    shapes = root.findall("link[@name='%s']/collision" % link)
    spheres = [shape.find('geometry/sphere') for shape in shapes]
    if not shapes or None in spheres or len({float(s.get('radius')) for s in spheres}) > 1:
        return 0.0, np.zeros((1, 3))
    origins = [shape.find('origin') for shape in shapes]
    centres = [origin.get('xyz', '0 0 0') if origin is not None else '0 0 0' for origin in origins]
    return float(spheres[0].get('radius')), np.array([[float(v) for v in centre.split()] for centre in centres])


class LegKinematics:
    """Base-frame foot positions and Jacobians from a URDF."""

    def __init__(self, urdf_xml, base_link=None, foot_links=None):
        root = ET.fromstring(urdf_xml)
        joints = [Joint(j) for j in root.findall('joint')]
        self.by_child = {j.child: j for j in joints}
        links = [link.get('name') for link in root.findall('link')]
        roots = [name for name in links if name not in self.by_child]
        self.base_link = base_link or (roots[0] if roots else links[0])
        if not foot_links:
            foot_links = [name for name in links if name.lower().endswith('foot')]
            if not foot_links:
                foot_links = [name for name in links if 'ankle_roll' in name.lower()]
        if not foot_links:
            raise ValueError('no foot links found; set foot_links')
        self.foot_links = list(foot_links)
        self.foot_balls = {foot: _collision_balls(root, foot) for foot in self.foot_links}
        self.chains = {foot: self._chain(foot) for foot in self.foot_links}
        self.joint_names = sorted({j.name for chain in self.chains.values() for j in chain
                                   if j.type in ('revolute', 'continuous', 'prismatic')})

    def _chain(self, link):
        chain = []
        while link != self.base_link:
            if link not in self.by_child:
                raise ValueError('%s is not below %s' % (link, self.base_link))
            joint = self.by_child[link]
            chain.append(joint)
            link = joint.parent
        return list(reversed(chain))

    def frame(self, link, positions=None):
        """(R, p) of ``link`` in the base frame for fixed or given joint positions."""
        positions = positions or {}
        rotation, translation = np.eye(3), np.zeros(3)
        for joint in self._chain(link):
            translation = translation + rotation @ joint.translation
            rotation = rotation @ joint.rotation
            q = float(positions.get(joint.name, 0.0))
            if joint.type in ('revolute', 'continuous'):
                rotation = rotation @ _axis_angle(joint.axis, q)
            elif joint.type == 'prismatic':
                translation = translation + rotation @ (joint.axis * q)
        return rotation, translation

    def foot(self, foot, positions, velocities):
        """(p, v_rel): foot position and its velocity relative to the base, base frame."""
        return self.foot_motion(foot, positions, velocities)[:2]

    def foot_motion(self, foot, positions, velocities):
        """(p, v_rel, R, w_rel): foot() plus its rotation and angular velocity relative to the base."""
        rotation, translation = np.eye(3), np.zeros(3)
        columns = []  # (axis in base, joint origin in base, type, qdot)
        for joint in self.chains[foot]:
            translation = translation + rotation @ joint.translation
            rotation = rotation @ joint.rotation
            if joint.type in ('revolute', 'continuous', 'prismatic'):
                q = float(positions.get(joint.name, 0.0))
                axis = rotation @ (joint.axis / max(np.linalg.norm(joint.axis), 1e-12))
                columns.append((axis, translation.copy(), joint.type, float(velocities.get(joint.name, 0.0))))
                if joint.type == 'prismatic':
                    translation = translation + axis * q
                else:
                    rotation = rotation @ _axis_angle(joint.axis, q)
        velocity, angular = np.zeros(3), np.zeros(3)
        for axis, origin, kind, qdot in columns:
            velocity += (axis if kind == 'prismatic' else np.cross(axis, translation - origin)) * qdot
            if kind != 'prismatic':
                angular += axis * qdot
        return translation, velocity, rotation, angular


def tilt_matrix(orientation):
    """Roll/pitch part of a base orientation (the yaw removed)."""
    yaw = math.atan2(orientation[1, 0], orientation[0, 0])
    return _axis_angle((0, 0, 1), -yaw) @ orientation


def heading_rate(orientation, angular):
    """Rate of the base's yaw (atan2 of its x axis) for a body-frame angular velocity.

    The body-frame gyro z is not the yaw rate once the body tilts: over 530
    degrees of turning on the hills it integrated 8 degrees short on the
    swaying G1, and 7 degrees off over 890 on the Go2 (2026-12-25).
    """
    level = tilt_matrix(orientation) @ np.asarray(angular, dtype=float)
    return float(level[2] - level[0] * orientation[2, 0] / max(math.hypot(orientation[0, 0], orientation[1, 0]), 1e-6))


def plane_heights(points):
    """Heights of the feet over the least-squares plane through them (gravity-aligned base frame).

    On a slope the uphill feet stand higher under gravity than the downhill
    ones (0.1 m for a Go2 on 15 degrees), so a gravity height window kept only
    the downhill feet as stance candidates and leg odometry read 0.44-0.71 of
    the straight distance on generated_hills (Isaac, 2026-12-18).  Measured
    from the plane of the feet, the stance feet are the low ones again; a
    trot's diagonal lift is a saddle, which the plane fit does not absorb.
    """
    names = sorted(points)
    p = np.array([points[name] for name in names], dtype=float)
    design = np.column_stack([p[:, 0], p[:, 1], np.ones(len(p))])
    coefficients = np.linalg.lstsq(design, p[:, 2], rcond=None)[0]
    return {name: float(p[i, 2] - design[i] @ coefficients) for i, name in enumerate(names)}


def ground_normal(points):
    """Unit normal (up) of the least-squares plane through three or more feet, gravity-aligned base frame."""
    p = np.array(list(points.values()), dtype=float)
    a, b, _ = np.linalg.lstsq(np.column_stack([p[:, 0], p[:, 1], np.ones(len(p))]), p[:, 2], rcond=None)[0]
    return np.array([-a, -b, 1.0]) / math.sqrt(a * a + b * b + 1.0)


def velocity_gate(previous, gate=0.15, gate_per_speed=0.3):
    """Largest planar difference (m/s) from the previous velocity that a stance foot may have."""
    return gate + gate_per_speed * float(np.linalg.norm(previous[:2]))


def stance_velocity(feet, angular_velocity, orientation, stance_height=0.03, previous=None,
                    gate=0.15, gate_per_speed=0.3, rolling=None):
    """Base velocity (base frame) from stance feet -> (velocity or None, stance names).

    ``feet``: {name: (p, v_rel)} in the base frame; ``orientation``: base
    rotation in the world (only roll and pitch are used to find the ground);
    ``previous``: the last velocity estimate, for the swing-foot gate;
    ``rolling``: {name: velocity of the foot in the world if it rolls on its contact}, base frame.
    """
    if not feet:
        return None, []
    tilt = tilt_matrix(orientation)
    if len(feet) >= 3:
        heights = plane_heights({name: tilt @ p for name, (p, _) in feet.items()})
    else:
        heights = {name: float((tilt @ p)[2]) for name, (p, _) in feet.items()}
    lowest = min(heights.values())
    rolling = rolling or {}
    estimates = {name: rolling.get(name, 0.0) - (v + np.cross(angular_velocity, p)) for name, (p, v) in feet.items()
                 if heights[name] <= lowest + stance_height}
    stance = sorted(estimates)
    if previous is not None:
        previous = np.asarray(previous, dtype=float)
        limit = velocity_gate(previous, gate, gate_per_speed)
        distance = {name: float(np.linalg.norm(e[:2] - previous[:2])) for name, e in estimates.items()}
        stance = sorted(name for name, d in distance.items() if d < limit) or [min(distance, key=distance.get)]
    return np.median(np.array([estimates[name] for name in stance]), axis=0), stance


class LegOdometry:
    """Integrates the stance velocity in the plane with the IMU yaw."""

    def __init__(self, kinematics, stance_height=0.03, imu_rotation=None, tau=0.02, hold=0.05):
        self.kinematics = kinematics
        self.stance_height = stance_height
        self.tau = tau
        self.hold = hold
        self.held = 0.0            # s since a foot last agreed with the velocity
        self.imu_rotation = np.eye(3) if imu_rotation is None else imu_rotation  # base <- imu
        self.x = self.y = 0.0
        self.last_time = None
        self.velocity = np.zeros(3)
        self.stance = []

    def _rolling(self, motion, angular, orientation):
        """Velocity of each foot rolling without slip on its ball, or on its sole's lowest corner, base frame."""
        balls = {name: self.kinematics.foot_balls[name] for name in motion}
        if not any(radius for radius, _ in balls.values()):
            return {}
        tilt = tilt_matrix(orientation)
        normal = tilt.T @ (ground_normal({name: tilt @ m[0] for name, m in motion.items()})
                           if len(motion) >= 3 else np.array([0.0, 0.0, 1.0]))
        rolling = {}
        for name, (_, _, rotation, w) in motion.items():
            radius, centres = balls[name]
            if radius:
                centres = centres @ rotation.T
                rolling[name] = np.cross(angular + w, radius * normal - centres[np.argmin(centres @ normal)])
        return rolling

    def _holding(self, velocity, dt):
        """True while no foot agrees with the last velocity and that has lasted at most ``hold``."""
        if float(np.linalg.norm((velocity - self.velocity)[:2])) < velocity_gate(self.velocity):
            self.held = 0.0
            return False
        self.held += dt
        return dt > 0 and self.held <= self.hold + 1e-9

    def update(self, stamp, positions, velocities, imu_orientation, imu_angular_velocity):
        """Advance to ``stamp`` (s); orientation as a 3x3 world <- imu matrix."""
        orientation = imu_orientation @ self.imu_rotation.T          # world <- base
        angular = self.imu_rotation @ np.asarray(imu_angular_velocity, dtype=float)
        motion = {name: self.kinematics.foot_motion(name, positions, velocities)
                  for name in self.kinematics.foot_links}
        feet = {name: m[:2] for name, m in motion.items()}
        velocity, self.stance = stance_velocity(feet, angular, orientation, self.stance_height,
                                                previous=self.velocity,
                                                rolling=self._rolling(motion, angular, orientation))
        dt = min(stamp - self.last_time, 0.2) if self.last_time is not None and stamp > self.last_time else 0.0
        if velocity is not None and not self._holding(velocity, dt):
            blend = 1.0 if dt <= 0 or self.tau <= 0 else min(1.0, dt / self.tau)
            self.velocity = self.velocity + blend * (velocity - self.velocity)
        world = orientation @ self.velocity
        if dt > 0:
            self.x += float(world[0]) * dt
            self.y += float(world[1]) * dt
        self.last_time = stamp
        return orientation, angular


class StatePairing:
    """Give each joint sample the IMU sample nearest to it in time.

    A joint sample newer than the latest IMU sample waits for the next one.  If
    another joint sample comes first (a slower IMU), it goes with the latest.
    """

    def __init__(self):
        self.imu = None            # (stamp, data)
        self.waiting = None        # (stamp, joints)

    def add_imu(self, stamp, data):
        """Pairs (joints, imu) that are now complete."""
        previous, self.imu = self.imu, (stamp, data)
        if self.waiting is None:
            return []
        joint_stamp, joints = self.waiting
        if previous is not None and stamp < joint_stamp and stamp > previous[0]:
            return []              # still older than the joints: a newer one may follow
        self.waiting = None
        if previous is not None and abs(previous[0] - joint_stamp) < abs(stamp - joint_stamp):
            return [(joints, previous[1])]
        return [(joints, data)]

    def add_joints(self, stamp, joints):
        """Pairs (joints, imu) that are now complete."""
        if self.imu is None:
            return []
        ready = [] if self.waiting is None else [(self.waiting[1], self.imu[1])]
        self.waiting = None
        if self.imu[0] >= stamp:
            ready.append((joints, self.imu[1]))
        else:
            self.waiting = (stamp, joints)
        return ready


# ---------------------------------------------------------------------------
# ROS node
# ---------------------------------------------------------------------------

def main(args=None):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, JointState

    class LegOdometryNode(Node):
        def __init__(self):
            super().__init__('leg_odometry')
            self.declare_parameter('robot_description', '')
            self.declare_parameter('base_link', '')
            self.declare_parameter('foot_links', [''])
            self.declare_parameter('imu_link', 'imu_link')
            self.declare_parameter('imu_topic', '/imu/out')
            self.declare_parameter('joint_states_topic', '/joint_states')
            self.declare_parameter('odom_topic', '/leg_odometry')
            self.declare_parameter('odom_frame', 'odom')
            self.declare_parameter('stance_height', 0.03)
            self.declare_parameter('velocity_variance', 0.01)
            g = lambda name: self.get_parameter(name).value  # noqa: E731
            description = str(g('robot_description'))
            if not description.strip():
                raise RuntimeError('leg_odometry needs the robot_description parameter')
            feet = [f for f in (g('foot_links') or []) if f]
            self.kinematics = LegKinematics(description, base_link=str(g('base_link')) or None,
                                            foot_links=feet or None)
            imu_rotation = np.eye(3)
            imu_link = str(g('imu_link'))
            if imu_link and imu_link in self.kinematics.by_child:
                imu_rotation = self.kinematics.frame(imu_link)[0]
            self.odometry = LegOdometry(self.kinematics, float(g('stance_height')), imu_rotation)
            self.variance = float(g('velocity_variance'))
            self.pairing = StatePairing()
            self.pub = self.create_publisher(Odometry, str(g('odom_topic')), 20)
            self.create_subscription(Imu, str(g('imu_topic')), self.on_imu, qos_profile_sensor_data)
            self.create_subscription(JointState, str(g('joint_states_topic')), self.on_joints, 20)
            self.get_logger().info('leg odometry: base %s, feet %s' % (self.kinematics.base_link,
                                                                       ', '.join(self.kinematics.foot_links)))

        def on_imu(self, msg):
            q = msg.orientation
            imu = (quaternion_matrix(q.x, q.y, q.z, q.w),
                   (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z))
            for joints, matched in self.pairing.add_imu(self.seconds(msg), imu):
                self.estimate(joints, matched)

        def on_joints(self, msg):
            for joints, matched in self.pairing.add_joints(self.seconds(msg), msg):
                self.estimate(joints, matched)

        @staticmethod
        def seconds(msg):
            return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        def estimate(self, msg, imu):
            positions = dict(zip(msg.name, msg.position))
            velocities = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
            orientation, angular = self.odometry.update(self.seconds(msg), positions, velocities, *imu)
            out = Odometry()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = str(self.get_parameter('odom_frame').value)
            out.child_frame_id = self.kinematics.base_link
            out.pose.pose.position.x, out.pose.pose.position.y = self.odometry.x, self.odometry.y
            yaw = math.atan2(orientation[1, 0], orientation[0, 0])
            out.pose.pose.orientation.z, out.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            # Levelled: the consumer is a planar filter, whose axes are the heading and gravity.
            tilt, yaw_rate = tilt_matrix(orientation), heading_rate(orientation, angular)
            v, angular = tilt @ self.odometry.velocity, tilt @ angular
            out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = (float(v[0]), float(v[1]),
                                                                                           float(v[2]))
            out.twist.twist.angular.x, out.twist.twist.angular.y, out.twist.twist.angular.z = (
                float(angular[0]), float(angular[1]), yaw_rate)
            variance = self.variance if self.odometry.stance else 1.0
            covariance = [0.0] * 36
            for i in range(6):
                covariance[i * 7] = variance
            out.twist.covariance = covariance
            out.pose.covariance = [c * 10 for c in covariance]
            self.pub.publish(out)

    rclpy.init(args=args)
    node = LegOdometryNode()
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
