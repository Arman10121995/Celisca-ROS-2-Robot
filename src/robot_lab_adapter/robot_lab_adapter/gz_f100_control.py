"""Connect the mounted Harmonic F100 to the shared ROS drive and arm controls."""
import argparse
from collections import deque
from hashlib import sha256
import json
import math
from pathlib import Path
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry as RosOdometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock as RosClock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

from robot_lab_utils.drive_kinematics import drive_from_config
from robot_lab_utils.urdf_articulation import ArticulationROS, DEFAULT_BASE_MOTION_LIMITS

from .gz_f100_contacts import PadNormalForces
from .prepare_f100_harmonic import F100_FETCH_WORLDS, NATIVE_ARM_GAINS


ARM_DRIVE_DEFLECTION_RAD = .05
GRIP_DRIVE_DEFLECTION_RAD = .008


def turn_trim(command, measured_yaw_rate, dt, previous, *, stowed=False):
    """Integrate lost yaw during in-place turns on the workcell rollers."""
    vx, vy, wz = command
    if vx or vy or not wz or dt <= 0.:
        return 0.
    # Discard the old turn on reversal. Bound the extra wheel demand even
    # if blocked, and shrink the bound during the final docking ramp.
    sign = math.copysign(1., wz)
    lost = sign * (wz - measured_yaw_rate)
    gain = 2. if stowed else 1.
    trim = max(0., sign * previous) + gain * dt * lost
    # Allow more compensation only in the upright travel pose. The
    # extended arm and payload retain the gentler loaded pivot limits.
    limit = min(.15, abs(wz)) if stowed else min(.06, .4 * abs(wz))
    return sign * min(limit, max(0., trim))


class F100Control(Node):
    def __init__(self, model, description, profile, body_topics=None, pad_config=None, *, compensate_gravity=False):
        super().__init__('harmonic_f100_control')
        from gz.msgs10.double_pb2 import Double
        from gz.msgs10.odometry_pb2 import Odometry
        # Load the generated Python descriptors before libgz-transport.
        # Otherwise the Humble/Harmonic binding can parse Pose_V but fails
        # to resolve the nested gz.msgs.Pose on the callback thread.
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GazeboNode

        config = profile['articulation']
        leader, = config['grip_joints']
        shaft = config['joints'][leader]
        joints = dict(config['joints'], **{leader: dict(shaft, max_velocity=min(.24, shaft['max_velocity']))})
        urdf = description.read_text()
        self.articulation = ArticulationROS(self, dict(config, joints=joints), urdf, str(description))
        self.arm_gravity = None
        if compensate_gravity:
            from .gz_f100_gravity import ArmGravity

            self.arm_gravity = ArmGravity(urdf, set(joints) - {leader})
        self.mecanum = drive_from_config(profile['drive'])
        self.required = set(self.articulation.contract.joints)
        self.wheels = self.create_publisher(Float64MultiArray, '/mecanum_wheel_controller/commands', 1)
        clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.clock_pub = self.create_publisher(RosClock, '/clock', clock_qos)
        self.truth_pub = self.create_publisher(RosOdometry, '/odom/ground_truth', 10)
        self.payload_topics = body_topics or {}
        self.payload_samples = {}
        self.payloads_pub = self.create_publisher(String, '/simulation/free_bodies', 10) if self.payload_topics else None
        self.joint_sample = self.body_sample = self.last_sim = None
        self.body_history = deque()
        self.sent_truth = None
        self.drive_cmd = None
        self.drive_hold = None
        self.correct_turns = bool(pad_config and pad_config['world'] in F100_FETCH_WORLDS)
        self.arm_axes = set(joints) - {leader}
        self.turn_trim = 0.
        self.stale = True
        self.double = Double
        self.gz = GazeboNode()
        self.pad_contacts = None
        self.tool_pose = None
        if pad_config:
            self.pad_contacts = PadNormalForces(self.gz, pad_config['world'], pad_config['pads'], pad_config['payloads'])
            self.articulation.grip_contacts = self.grip_contacts
            if pad_config.get('tool_body'):
                from .gz_f100_poses import ToolPose

                Pose_V().pose.add()  # Fail at startup if nested poses cannot be decoded.
                self.tool_pose = ToolPose(model, pad_config['tool_body'])
                self.tool_pub = self.create_publisher(String, '/simulation/link_poses', 1)
                topic = f"/world/{pad_config['world']}/dynamic_pose/info"
                if not self.gz.subscribe(Pose_V, topic, self._scene_frames):
                    raise RuntimeError('Cannot subscribe to the Harmonic tool pose')
        self.arm = {name: self.gz.advertise(f'/model/{model}/joint/{name}/0/cmd_pos', Double)
                    for name in self.articulation.contract.masters}
        self.gz_topic = f'/model/{model}/odometry_truth'
        if not self.gz.subscribe(Odometry, self.gz_topic, self.body):
            raise RuntimeError('Cannot subscribe to Gazebo body and simulation-clock feedback')
        for name, topic in self.payload_topics.items():
            if not self.gz.subscribe(Odometry, topic, self.payload_reader(name)):
                raise RuntimeError(f'Cannot subscribe to Gazebo pose for {name}')
        self.create_subscription(JointState, '/joint_states', self.joints, 10)
        self.create_subscription(Twist, '/robot_lab_controller/cmd_vel_unstamped', self.drive, 1)
        self.create_service(Trigger, '/robot_lab/control_reset', self.reset_control)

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
        time_msg, pose = message.header.stamp, message.pose
        stamp = time_msg.sec + time_msg.nsec * 1e-9
        p, q = pose.position, pose.orientation
        if (not all(map(math.isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w)))
                or not .99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01):
            self.body_sample = None
            self.body_history.clear()
            return
        history = self.body_history
        if history and stamp <= history[-1][0]:
            if stamp == history[-1][0]:
                return
            history.clear()
        # Use successive finite world poses for the planar interlock. The
        # plugin's reported twist can be non-finite even with valid poses.
        yaw = math.atan2(2. * (q.w*q.z + q.x*q.y), 1. - 2.*(q.y*q.y + q.z*q.z))
        history.append((stamp, p.x, p.y, yaw))
        while len(history) > 2 and history[1][0] <= stamp-.10:
            history.popleft()
        previous, x, y, heading = history[0]
        dt = stamp - previous
        velocity = (0., 0., 0.)
        if dt > 0.:
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy, angle = p.x-x, p.y-y, yaw-heading
            velocity = ((c*dx+s*dy)/dt, (c*dy-s*dx)/dt, math.atan2(math.sin(angle), math.cos(angle))/dt)
        self.body_sample = time.monotonic(), stamp, velocity, message

    def payload_reader(self, name):
        def receive(message):
            p, q = message.pose.position, message.pose.orientation
            sample = [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
            stamp = message.header.stamp
            if all(map(math.isfinite, sample)) and .99 <= math.hypot(*sample[3:]) <= 1.01:
                self.payload_samples[name] = (time.monotonic(), stamp.sec + stamp.nsec * 1e-9, sample)
            else:
                self.payload_samples.pop(name, None)
        return receive

    def _scene_frames(self, message):
        self.tool_pose.receive(message)
        self.pad_contacts.frames.receive(message)

    def grip_contacts(self):
        body = self.body_sample
        if body is None or self.last_sim is None or time.monotonic() - body[0] > .35:
            return None
        return self.pad_contacts.read(self.last_sim)

    def publish_observations(self, body):
        # Gazebo callbacks run on transport threads. Let the ROS executor
        # publish their latest snapshots from one thread at a bounded rate.
        if body is not None and body[1] != self.sent_truth:
            message = body[3]
            stamp, pose = message.header.stamp, message.pose
            clock = RosClock()
            clock.clock.sec, clock.clock.nanosec = stamp.sec, stamp.nsec
            self.clock_pub.publish(clock)
            p, q = pose.position, pose.orientation
            truth = RosOdometry()
            truth.header.stamp.sec, truth.header.stamp.nanosec = stamp.sec, stamp.nsec
            truth.header.frame_id, truth.child_frame_id = 'world', 'base_footprint'
            truth.pose.pose.position.x, truth.pose.pose.position.y, truth.pose.pose.position.z = p.x, p.y, p.z
            orientation = truth.pose.pose.orientation
            orientation.x, orientation.y, orientation.z, orientation.w = q.x, q.y, q.z, q.w
            truth.twist.twist.linear.x, truth.twist.twist.linear.y, truth.twist.twist.angular.z = body[2]
            self.truth_pub.publish(truth)
            self.sent_truth = body[1]
            if self.payloads_pub is not None:
                now = time.monotonic()
                payloads = {name: pose for name, (received, sim, pose) in self.payload_samples.copy().items()
                            if now - received < .35 and abs(sim - body[1]) < .12}
                self.payloads_pub.publish(String(data=json.dumps(payloads, allow_nan=False)))
                if self.tool_pose is not None:
                    tool = self.tool_pose.take(now, body[1])
                    if tool is not None:
                        self.tool_pub.publish(String(data=json.dumps(tool, allow_nan=False)))

    def reset_control(self, _request, response):
        self.reset_plant('Control reset; drive and arm ownership revoked')
        response.success = True
        response.message = 'Harmonic F100 control reset; waiting for measured joint feedback'
        return response

    def drive(self, message):
        values = message.linear.x, message.linear.y, message.angular.z
        self.drive_cmd = (time.monotonic(), values) if all(map(math.isfinite, values)) else None

    def send_arm(self, targets, body=None, positions=None):
        if self.arm_gravity is not None and body is not None and positions is not None:
            q = body.pose.orientation
            corrections = self.arm_gravity.torques(positions, (q.x, q.y, q.z, q.w))
            targets = dict(targets)
            for name in targets.keys() & corrections.keys():
                joint = self.articulation.contract.joints[name]
                moment = max(-joint['effort'], min(joint['effort'], corrections[name]))
                # The native P loop applies kp * (reference - measured).
                # Bias its reference to add this moment within the same cap.
                compensated = targets[name] + moment / NATIVE_ARM_GAINS[name][0]
                targets[name] = max(joint['lower'], min(joint['upper'], compensated))
        for name, publisher in self.arm.items():
            if name in targets:
                publisher.publish(self.double(data=targets[name]))

    def stop_wheels(self):
        self.drive_cmd = None
        self.turn_trim = 0.
        self.mecanum.reset()
        self.wheels.publish(Float64MultiArray(data=[0.] * len(self.mecanum.wheel_joints)))

    def hold(self, reason):
        self.stop_wheels()
        self.drive_hold = None
        self.articulation.contract.stop(reason)
        self.send_arm(self.articulation.contract.references)

    def reset_plant(self, reason):
        self.hold(reason)
        self.articulation.reset()
        if self.pad_contacts is not None:
            self.pad_contacts.clear()
        if self.tool_pose is not None:
            self.tool_pose.clear()
        self.articulation.base_moving = True
        self.joint_sample, self.last_sim = None, None
        self.stale = True

    def tick(self):
        now = time.monotonic()
        body, joints = self.body_sample, self.joint_sample
        self.publish_observations(body)
        if body is None or joints is None or now - min(body[0], joints[0]) > .35:
            if not self.stale:
                body_age = now - body[0] if body is not None else math.inf
                joint_age = now - joints[0] if joints is not None else math.inf
                self.get_logger().warning(f'Mounted feedback timed out: body {body_age:.3f}s, joints {joint_age:.3f}s')
                self.stale = True
                self.articulation.base_moving = True
                self.hold('Feedback lost; holding the last measured articulation')
            else:
                self.stop_wheels()
            return

        _, sim, velocity, _ = body
        if self.last_sim is not None and sim < self.last_sim:
            self.reset_plant('Simulation reset; drive and arm ownership revoked')
            return
        advance = self.last_sim is None or sim > self.last_sim
        dt = min(.05, sim - self.last_sim) if self.last_sim is not None else 0.
        self.last_sim = sim
        self.stale = False
        command = self.drive_cmd
        requested = command is not None and now - command[0] <= .35 and any(command[1])
        stopped_linear, stopped_yaw = DEFAULT_BASE_MOTION_LIMITS
        stopped = math.hypot(*velocity[:2]) <= stopped_linear and abs(velocity[2]) <= stopped_yaw
        if not requested and stopped and not self.articulation.contract.active:
            self.drive_hold = None
        if requested and self.drive_hold is None and not self.articulation.base_inhibited and stopped:
            contract = self.articulation.contract
            # A settled arm holds a measured envelope during chassis motion.
            # Keep the gripper and passive followers in a tighter envelope.
            self.drive_hold = {
                name: (joints[1][name], GRIP_DRIVE_DEFLECTION_RAD if name in contract.grip or name in contract.couplings
                       else ARM_DRIVE_DEFLECTION_RAD) for name in contract.joints}
        max_linear, max_yaw = self.articulation.base_limits
        moving = self.drive_hold is not None or math.hypot(*velocity[:2]) > max_linear or abs(velocity[2]) > max_yaw
        if advance:
            targets = self.articulation.step(*joints[1:], dt, base_moving=moving, base_hold=self.drive_hold)
            self.send_arm(targets['position'], body[3], joints[1])

        if self.articulation.base_inhibited or self.drive_hold is None or not requested:
            self.stop_wheels()
        elif advance:
            vx, vy, wz = command[1]
            if self.correct_turns:
                stowed = all(abs(joints[1][name]) < .05 for name in self.arm_axes)
                self.turn_trim = turn_trim(command[1], velocity[2], dt, self.turn_trim, stowed=stowed)
                wz += self.turn_trim
            targets = self.mecanum.targets(vx, wz, dt=dt, vy=vy).velocity
            self.wheels.publish(Float64MultiArray(data=[targets[name] for name in self.mecanum.wheel_joints]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True, help='Harmonic model name in the scoped world')
    parser.add_argument('--asset-receipt', required=True, type=Path)
    parser.add_argument('--body-topics', default='{}', type=json.loads,
                        help='JSON map of workcell object names to Gazebo odometry topics')
    parser.add_argument('--pad-config', type=json.loads,
                        help='scoped world, dedicated pad sensors and exact payload colliders')
    parser.add_argument('--arm-gravity-compensation', action='store_true',
                        help='apply measured-pose gravity support to the six arm joints')
    args, ros_args = parser.parse_known_args()
    asset = json.loads(args.asset_receipt.read_text())
    description = args.asset_receipt.resolve().with_name('drive.urdf')
    if (sha256(description.read_bytes()).hexdigest() != asset['description_sha256']
            or asset['variant'] != 'pro630-f100' or asset['drive']['type'] != 'mecanum'):
        parser.error('Use the installed F100 mounted mecanum integration receipt.')

    rclpy.init(args=ros_args)
    node = None
    try:
        node = F100Control(args.model, description, asset, args.body_topics, args.pad_config,
                           compensate_gravity=args.arm_gravity_compensation)
        next_tick = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=max(0., next_tick - time.monotonic()))
            if time.monotonic() >= next_tick:
                node.tick()
                next_tick = time.monotonic() + .04
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.hold('Control adapter exiting')
            node.gz.unsubscribe(node.gz_topic)
            for topic in node.payload_topics.values():
                node.gz.unsubscribe(topic)
            if node.pad_contacts is not None:
                node.pad_contacts.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
