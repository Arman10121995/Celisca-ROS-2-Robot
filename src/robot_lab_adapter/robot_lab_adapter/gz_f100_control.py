"""Connect the mounted Harmonic F100 to the shared ROS drive and arm controls."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry as RosOdometry
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock as RosClock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

from robot_lab_utils.drive_kinematics import drive_from_config
from robot_lab_utils.urdf_articulation import ArticulationROS


class F100Control(Node):
    def __init__(self, model, description, profile, world='f100_mounted'):
        super().__init__('harmonic_f100_control')
        from gz.msgs10.clock_pb2 import Clock as GazeboClock
        from gz.msgs10.double_pb2 import Double
        from gz.msgs10.odometry_pb2 import Odometry
        from gz.transport13 import Node as GazeboNode

        config = profile['articulation']
        leader, = config['grip_joints']
        shaft = config['joints'][leader]
        joints = dict(config['joints'], **{leader: dict(shaft, max_velocity=min(.24, shaft['max_velocity']))})
        self.articulation = ArticulationROS(self, dict(config, joints=joints), description.read_text(), str(description))
        self.mecanum = drive_from_config(profile['drive'])
        self.required = set(self.articulation.contract.joints)
        self.wheels = self.create_publisher(Float64MultiArray, '/mecanum_wheel_controller/commands', 1)
        clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.clock_pub = self.create_publisher(RosClock, '/clock', clock_qos)
        self.truth_pub = self.create_publisher(RosOdometry, '/odom/ground_truth', 10)
        self.joint_sample = self.body_sample = self.last_sim = None
        self.drive_cmd = None
        self.stale = True
        self.double = Double
        self.gz = GazeboNode()
        self.arm = {name: self.gz.advertise(f'/model/{model}/joint/{name}/0/cmd_pos', Double)
                    for name in self.articulation.contract.masters}
        self.gz_topics = (f'/model/{model}/odometry_truth', f'/world/{world}/clock')
        if not (self.gz.subscribe(Odometry, self.gz_topics[0], self.body)
                and self.gz.subscribe(GazeboClock, self.gz_topics[1], self.clock)):
            raise RuntimeError('Cannot subscribe to Gazebo body and simulation-clock feedback')
        self.create_subscription(JointState, '/joint_states', self.joints, 10)
        self.create_subscription(Twist, '/robot_lab_controller/cmd_vel_unstamped', self.drive, 1)
        self.create_service(Trigger, '/robot_lab/control_reset', self.reset_control)
        self.create_timer(.02, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def joints(self, message):
        if (len(message.name) != len(set(message.name))
                or not len(message.name) == len(message.position) == len(message.velocity)):
            self.joint_sample = None
            return
        positions = dict(zip(message.name, message.position))
        velocities = dict(zip(message.name, message.velocity))
        valid = self.required <= positions.keys() and all(
            math.isfinite(value) for name in self.required for value in (positions[name], velocities[name]))
        self.joint_sample = (time.monotonic(), positions, velocities) if valid else None

    def body(self, message):
        time_msg, pose, twist = message.header.stamp, message.pose, message.twist
        stamp = time_msg.sec + time_msg.nsec * 1e-9
        if self.body_sample is not None and stamp == self.body_sample[1]:
            return
        p, q = pose.position, pose.orientation
        lin, ang = twist.linear, twist.angular
        if not all(map(math.isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                                       lin.x, lin.y, lin.z, ang.x, ang.y, ang.z))):
            self.body_sample = None
            return
        self.body_sample = time.monotonic(), stamp, (lin.x, lin.y, ang.z)
        if rclpy.ok():
            truth = RosOdometry()
            truth.header.stamp.sec, truth.header.stamp.nanosec = time_msg.sec, time_msg.nsec
            truth.header.frame_id, truth.child_frame_id = 'world', 'base_footprint'
            truth.pose.pose.position.x, truth.pose.pose.position.y, truth.pose.pose.position.z = p.x, p.y, p.z
            orientation = truth.pose.pose.orientation
            orientation.x, orientation.y, orientation.z, orientation.w = q.x, q.y, q.z, q.w
            truth.twist.twist.linear.x, truth.twist.twist.linear.y, truth.twist.twist.linear.z = lin.x, lin.y, lin.z
            truth.twist.twist.angular.x, truth.twist.twist.angular.y, truth.twist.twist.angular.z = ang.x, ang.y, ang.z
            self.truth_pub.publish(truth)

    def clock(self, message):
        if rclpy.ok():
            clock = RosClock()
            clock.clock.sec, clock.clock.nanosec = message.sim.sec, message.sim.nsec
            self.clock_pub.publish(clock)

    def reset_control(self, _request, response):
        self.reset_plant('Control reset; drive and arm ownership revoked')
        response.success = True
        response.message = 'Harmonic F100 control reset; waiting for measured joint feedback'
        return response

    def drive(self, message):
        values = message.linear.x, message.linear.y, message.angular.z
        self.drive_cmd = (time.monotonic(), values) if all(map(math.isfinite, values)) else None

    def send_arm(self, targets):
        for name, publisher in self.arm.items():
            if name in targets:
                publisher.publish(self.double(data=targets[name]))

    def stop_wheels(self):
        self.drive_cmd = None
        self.mecanum.reset()
        self.wheels.publish(Float64MultiArray(data=[0.] * len(self.mecanum.wheel_joints)))

    def hold(self, reason):
        self.stop_wheels()
        self.articulation.contract.stop(reason)
        self.send_arm(self.articulation.contract.references)

    def reset_plant(self, reason):
        self.hold(reason)
        self.articulation.reset()
        self.articulation.base_moving = True
        self.joint_sample, self.last_sim = None, None
        self.stale = True

    def tick(self):
        now = time.monotonic()
        body, joints = self.body_sample, self.joint_sample
        if body is None or joints is None or now - min(body[0], joints[0]) > .35:
            if not self.stale:
                self.stale = True
                self.articulation.base_moving = True
                self.hold('Feedback lost; holding the last measured articulation')
            else:
                self.stop_wheels()
            return

        sim, velocity = body[1:]
        if self.last_sim is not None and sim < self.last_sim:
            self.reset_plant('Simulation reset; drive and arm ownership revoked')
            return
        advance = self.last_sim is None or sim > self.last_sim
        dt = min(.05, sim - self.last_sim) if self.last_sim is not None else 0.
        self.last_sim = sim
        self.stale = False
        max_linear, max_yaw = self.articulation.base_limits
        moving = math.hypot(*velocity[:2]) > max_linear or abs(velocity[2]) > max_yaw
        if advance:
            targets = self.articulation.step(*joints[1:], dt, base_moving=moving)
            self.send_arm(targets['position'])

        cmd = self.drive_cmd
        if self.articulation.base_inhibited or cmd is None or now - cmd[0] > .35:
            self.stop_wheels()
        elif advance:
            vx, vy, wz = cmd[1]
            if vy:
                # Featherstone permits lateral slip of the physical rollers.
                # Use measured body-frame velocity within the existing speed,
                # acceleration and wheel limits. Zero request stays neutral.
                correction = 2. * (vy - velocity[1])
                bound = 2. * abs(vy)
                vy += max(-bound, min(bound, correction))
            targets = self.mecanum.targets(vx, wz, dt=dt, vy=vy).velocity
            self.wheels.publish(Float64MultiArray(data=[targets[name] for name in self.mecanum.wheel_joints]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True, help='Harmonic model name in the scoped world')
    parser.add_argument('--world', default='f100_mounted', help='Harmonic world name in the scoped partition')
    parser.add_argument('--asset-receipt', required=True, type=Path)
    args, ros_args = parser.parse_known_args()
    asset = json.loads(args.asset_receipt.read_text())
    description = args.asset_receipt.resolve().with_name('drive.urdf')
    if (sha256(description.read_bytes()).hexdigest() != asset['description_sha256']
            or asset['variant'] != 'pro630-f100' or asset['drive']['type'] != 'mecanum'):
        parser.error('Use the installed F100 mounted mecanum integration receipt.')

    rclpy.init(args=ros_args)
    node = None
    try:
        node = F100Control(args.model, description, asset, args.world)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.hold('Control adapter exiting')
            for topic in node.gz_topics:
                node.gz.unsubscribe(topic)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
