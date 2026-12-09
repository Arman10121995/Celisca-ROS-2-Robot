#!/usr/bin/env python3
"""Measure mounted F100 drive or supported payload handling in Gazebo Harmonic."""
import argparse
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry as RosOdometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, Float64MultiArray, String
import yaml

from robot_lab_utils.drive_kinematics import drive_from_config
from robot_lab_utils.urdf_articulation import DEFAULT_BASE_MOTION_LIMITS


def make_world(path, model_path):
    world = ET.fromstring('''<sdf version="1.11"><world name="f100_mounted">
      <gravity>0 0 -9.81</gravity>
      <physics name="bench" type="ignored"><max_step_size>.001</max_step_size><real_time_factor>1</real_time_factor></physics>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
      <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
      <model name="floor"><static>true</static><link name="floor">
        <collision name="box"><pose>0 0 -.05 0 0 0</pose><geometry><box><size>8 8 .1</size></box></geometry></collision>
        <sensor name="ground_contacts" type="contact"><always_on>true</always_on><update_rate>50</update_rate>
          <contact><collision>box</collision></contact></sensor>
      </link></model>
    </world></sdf>''')
    model = ET.parse(model_path).find('model')
    ET.SubElement(model, 'pose').text = '0 0 .012 0 0 0'
    world.find('world').append(model)
    ET.ElementTree(world).write(path, encoding='utf-8', xml_declaration=True)
    return model.get('name')


class Pilot(Node):
    def __init__(self, asset, model, via_ros=False, contact_suffixes=None, description=None, pad_sensors=None,
                 *, grasp_angle=.45):
        super().__init__('mounted_f100_probe')
        from gz.msgs10.contacts_pb2 import Contacts
        from gz.msgs10.double_pb2 import Double
        from gz.msgs10.odometry_pb2 import Odometry
        from gz.transport13 import Node as GazeboNode

        articulation = asset['articulation']
        self.leader, = articulation['grip_joints']
        self.arm = list(articulation['joints'])
        self.followers = list(articulation['couplings'])
        self.drive = drive_from_config(asset['drive'])
        self.required = set(self.arm + self.followers + self.drive.wheel_joints)
        self.create_subscription(JointState, '/joint_states', self.joints, 10)
        self.gz = GazeboNode()
        if not self.gz.subscribe(Odometry, f'/model/{model}/odometry_truth', self.odometry):
            raise RuntimeError('Cannot subscribe to Gazebo body truth')
        self.ground = None
        if not self.gz.subscribe(Contacts, '/world/f100_mounted/model/floor/link/floor/sensor/ground_contacts/contact',
                                 self.ground_contacts):
            raise RuntimeError('Cannot subscribe to the Gazebo floor contacts')
        self.via_ros = via_ros
        self.articulation_state, self.grip_request = None, None
        self.grip_request_at = -math.inf
        self.base_still = None
        if via_ros:
            self.drive_request = self.create_publisher(Twist, '/robot_lab_controller/cmd_vel_unstamped', 1)
            self.lease = self.create_publisher(Empty, '/molar/articulation/heartbeat', 1)
            self.grip_command = self.create_publisher(String, '/molar/articulation/command', 1)
            self.create_subscription(String, '/molar/articulation/state', self.state, 10)
            self.create_subscription(RosOdometry, '/odom/ground_truth', self.base_motion, 10)
        else:
            self.wheels = self.create_publisher(Float64MultiArray, '/mecanum_wheel_controller/commands', 1)
            self.double = Double
            self.gripper = self.gz.advertise(f'/model/{model}/joint/{self.leader}/0/cmd_pos', Double)
        self.actual = {}
        self.body = None
        self.joint_at = -math.inf
        self.start_sim = self.last_sim = None
        self.reference = 0.
        self.trace = []
        self.payload = None
        self.payload_name = None
        if contact_suffixes is not None:
            from f100_harmonic_grasp_fixture import BLOCK, MountedGraspFixture
            self.payload_name = BLOCK
            self.payload = MountedGraspFixture(self.gz, model, contact_suffixes, self.leader,
                                               lambda: self.body[1], description, pad_sensors, closed_angle=grasp_angle)

    def joints(self, message):
        if (len(message.name) != len(set(message.name))
                or not len(message.name) == len(message.position) == len(message.velocity)):
            self.joint_at = -math.inf
            return
        readings = {name: (position, speed) for name, position, speed in
                    zip(message.name, message.position, message.velocity)}
        if not self.required <= readings.keys() or any(
                not all(map(math.isfinite, readings[name])) for name in self.required):
            self.joint_at = -math.inf
            return
        self.joint_at, self.actual = time.monotonic(), readings

    def odometry(self, message):
        p, q = message.pose.position, message.pose.orientation
        pose = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        stamp = message.header.stamp.sec + message.header.stamp.nsec * 1e-9
        if all(map(math.isfinite, pose)) and math.isfinite(stamp):
            self.body = stamp, pose, time.monotonic()

    def ground_contacts(self, message):
        stamp = message.header.stamp.sec + message.header.stamp.nsec * 1e-9
        collisions = sorted({name for contact in message.contact for name in
                             (contact.collision1.name, contact.collision2.name) if not name.startswith('floor::')})
        self.ground = stamp, collisions

    def neutral(self):
        self.drive.reset()
        if self.via_ros:
            self.drive_request.publish(Twist())
        else:
            self.wheels.publish(Float64MultiArray(data=[0.] * len(self.drive.wheel_joints)))

    def state(self, message):
        state = json.loads(message.data)
        self.articulation_state = state if state['initialized'] and not state['fault'] else None

    def base_motion(self, message):
        twist = message.twist.twist
        linear, yaw = DEFAULT_BASE_MOTION_LIMITS
        stopped = math.hypot(twist.linear.x, twist.linear.y) <= linear and abs(twist.angular.z) <= yaw
        self.base_still = time.monotonic(), stopped

    def send(self, angle, forward, lateral, dt, command_arm=True):
        if self.via_ros:
            self.lease.publish(Empty())
            state = self.articulation_state
            if state and command_arm:
                request = (state['plant_id'], angle)
                now = time.monotonic()
                acknowledged = any(joint['name'] == self.leader and joint['target'] == angle
                                   for joint in state['channels'])
                if request != self.grip_request or (not acknowledged and now-self.grip_request_at >= .25):
                    self.grip_command.publish(String(data=json.dumps({
                        'plant_id': request[0], 'targets': {self.leader: angle}})))
                    self.grip_request, self.grip_request_at = request, now
            if forward or lateral:
                command = Twist()
                command.linear.x, command.linear.y = forward, lateral
                self.drive_request.publish(command)
        else:
            self.gripper.publish(self.double(data=self.reference))
            targets = self.drive.targets(forward, 0., dt=dt, vy=lateral).velocity
            self.wheels.publish(Float64MultiArray(data=[targets[name] for name in self.drive.wheel_joints]))

    def tick(self):
        body = self.body
        now = time.monotonic()
        if body is None or now - self.joint_at > .35 or now - body[2] > .5:
            self.neutral()
            return
        sim, pose, _ = body
        if self.last_sim is not None:
            if sim < self.last_sim:
                raise RuntimeError('Gazebo simulation clock reset during qualification')
            if sim == self.last_sim:
                return
        if self.start_sim is None:
            if self.via_ros and (self.articulation_state is None or not all(
                    publisher.get_subscription_count() for publisher in (self.lease, self.grip_command, self.drive_request))):
                self.neutral()
                return
            self.start_sim = sim
        elapsed = sim - self.start_sim
        dt = min(.08, sim - self.last_sim) if self.last_sim is not None else .01
        self.last_sim = sim
        if self.payload is not None:
            stopped = not self.via_ros or (self.base_still is not None and
                                           now - self.base_still[0] <= .35 and self.base_still[1])
            target, forward, lateral = self.payload.commands(elapsed, sim, self.actual, base_stopped=stopped)
            if self.via_ros and 16. <= elapsed < 19.:
                self.drive_request.publish(Twist())
            command_arm = elapsed < 12. or (elapsed >= 19. and stopped)
        else:
            target = .55 if 3. <= elapsed < 8. else 0.
            forward = .10 if 13. <= elapsed < 17. else 0.
            lateral = .10 if 18. <= elapsed < 22. else 0.
            command_arm = elapsed < 13.
        self.reference += max(-.24 * dt, min(.24 * dt, target - self.reference))
        self.send(target, forward, lateral, dt, command_arm=command_arm)
        if not self.trace or elapsed - self.trace[-1]['sim_s'] >= .05:
            ground = self.ground
            self.trace.append(dict(sim_s=elapsed, body=pose, grip_target_rad=self.reference,
                                   joints={name: self.actual[name] for name in self.arm + self.followers},
                                   wheels={name: self.actual[name] for name in self.drive.wheel_joints},
                                   floor_collisions=ground[1] if ground and abs(sim - ground[0]) < .075 else None))
            if self.payload is not None:
                self.trace[-1]['payload'] = self.payload.observation(sim, self.actual)
            if self.via_ros and self.articulation_state is not None:
                self.trace[-1]['ros_arm'] = {key: self.articulation_state[key] for key in
                                             ('base_inhibited', 'active', 'holding', 'status', 'state_monotonic')}
                contacts = self.articulation_state.get('grip_contacts', {})
                if abs(contacts.get('sim_time_s', -math.inf) - sim) < .20:
                    self.trace[-1]['ros_pad_normal_force_n'] = contacts['normal_force_n'].get(self.payload_name, {})

    def result(self):
        if not self.trace or self.trace[-1]['sim_s'] < 25.:
            raise RuntimeError('Mounted feedback window did not complete')
        if self.payload is not None:
            result = self.payload.result(self.trace)
            if self.via_ros and result['passed']:
                carry = [row.get('ros_pad_normal_force_n', {}) for row in self.trace if 12.5 <= row['sim_s'] <= 16.]
                loads = [min(row.get(side, 0.) for side in ('left', 'right')) for row in carry]
                if len(loads) < 30 or min(loads) < .20:
                    result.update(passed=False, error='Fresh bilateral pad load was missing from ROS during carry')
                else:
                    result['minimum_ros_carry_pad_normal_force_n'] = min(loads)
            return result

        def pose_at(moment):
            return min(self.trace, key=lambda row: abs(row['sim_s'] - moment))['body']

        def shaft_limits(start, stop):
            positions = [row['joints'][self.leader][0] for row in self.trace if start <= row['sim_s'] <= stop]
            return [min(positions), max(positions)]

        open_range = shaft_limits(7., 7.8)
        closed_range = shaft_limits(11.5, 12.5)
        skew = max(abs(row['joints'][follower][0] - row['joints'][self.leader][0])
                   for row in self.trace for follower in self.followers)
        speed = max(abs(row['joints'][self.leader][1]) for row in self.trace)
        home_error = max(abs(row['joints'][name][0]) for row in self.trace for name in self.arm if name != self.leader)
        start, strafe, stop = (pose_at(moment) for moment in (13., 18., 23.))
        final = self.trace[-1]['body']
        forward, lateral = strafe[0] - start[0], stop[1] - strafe[1]
        drift = math.dist(final[:2], stop[:2])
        passed = (.50 < open_range[0] <= open_range[1] < .60 and max(map(abs, closed_range)) < .04
                  and speed <= .5 and skew < .03 and home_error < .15
                  and forward > .20 and lateral > .15 and drift < .04)
        return dict(passed=passed, open_shaft_rad=open_range, closed_shaft_rad=closed_range,
                    max_follower_error_rad=skew, max_arm_home_error_rad=home_error, peak_shaft_rate_rad_s=speed,
                    forward_x_m=forward, lateral_y_m=lateral, halt_drift_m=drift,
                    forward_start_pose=start, strafe_start_pose=strafe, stop_pose=stop,
                    final_pose=final, samples=len(self.trace))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', required=True, type=Path, help='prepared native-control directory')
    parser.add_argument('--asset-receipt', required=True, type=Path, help='installed F100 integration.json')
    parser.add_argument('--output', required=True, type=Path, help='new SSD directory')
    parser.add_argument('--ros-domain', required=True, type=int)
    parser.add_argument('--via-ros', action='store_true', help='use the shared drive and arm ROS endpoints')
    parser.add_argument('--physics-engine', type=Path, help='optional absolute path to a private Harmonic engine')
    parser.add_argument('--grasp-fixture', action='store_true', help='run the short-block grasp and support fixture')
    parser.add_argument('--grasp-angle', type=float, help='closed shaft reference in radians for the supported fixture')
    args = parser.parse_args()
    root = Path(os.environ['ROBOT_LAB_RUNTIME_ROOT'])
    model, asset_path, output = (path.resolve() for path in (args.model, args.asset_receipt, args.output))
    if output.parent.stat().st_dev == Path('/').stat().st_dev or not 0 <= args.ros_domain < 233:
        parser.error('Use an SSD output directory and a ROS domain in 0–232.')
    asset = json.loads(asset_path.read_text())
    grasp_angle = .45 if args.grasp_angle is None else args.grasp_angle
    articulation = asset['articulation']
    shaft, = articulation['grip_joints']
    if args.grasp_angle is not None and (not args.grasp_fixture or not
                                        articulation['joints'][shaft]['lower'] <= grasp_angle < .58):
        parser.error('Use --grasp-angle with the grasp fixture and stay between the shaft lower limit and open angle.')
    adaptations = json.loads((model / 'adaptations.json').read_text())
    if adaptations['arm_control'] != 'native' or adaptations['source_sha256'] != asset['description_sha256']:
        parser.error('Use a native position-control model generated from this exact asset.')
    contacts = adaptations['finger_contact_topic_suffixes'] if args.grasp_fixture else None
    if contacts is not None and set(contacts) != {'left', 'right'}:
        parser.error('The grasp fixture requires both distal finger contact topics.')
    pad_sensors = adaptations.get('dedicated_pad_sensors', {}) if contacts else {}
    if pad_sensors and (set(pad_sensors) != {'left', 'right'} or any(
            spec['topic_suffix'] not in contacts[side] for side, spec in pad_sensors.items())):
        parser.error('Dedicated pad feedback requires both scoped contact sensors in the prepared model.')
    if pad_sensors and args.physics_engine is not None:
        parser.error('The pad normal-force readout is scoped to the stock Featherstone engine.')
    if args.via_ros and contacts and not pad_sensors:
        parser.error('The shared ROS grasp fixture requires dedicated pad sensors.')
    overlay = root / 'gazebo_harmonic/gz_ros2_control-0.7.21/install/gz_ros2_control'
    if not (overlay / 'lib/libgz_ros2_control-system.so').is_file():
        parser.error('Provision the Harmonic ros2_control overlay in the runtime root.')
    engine = 'gz-physics-bullet-featherstone-plugin'
    if args.physics_engine is not None:
        private_engine = args.physics_engine
        if not private_engine.is_absolute() or not private_engine.is_file():
            parser.error('The private Harmonic engine must be an existing absolute file path.')
        engine = str(private_engine.resolve())
    output.mkdir()
    for name in ('ros', 'tmp'):
        (output / name).mkdir()
    os.environ.update(ROS_DOMAIN_ID=str(args.ros_domain), GZ_PARTITION='robot_lab_f100_' + uuid.uuid4().hex,
                      GZ_DISCOVERY_MSG_PORT='10427', GZ_DISCOVERY_SRV_PORT='10428',
                      ROS_LOG_DIR=str(output / 'ros'), TMPDIR=str(output / 'tmp'))
    for key, directory in (('GZ_SIM_SYSTEM_PLUGIN_PATH', overlay / 'lib'),
                           ('LD_LIBRARY_PATH', overlay / 'lib'), ('AMENT_PREFIX_PATH', overlay)):
        os.environ[key] = os.pathsep.join(filter(None, (str(directory), os.environ.get(key))))
    world = output / 'world.sdf'
    name = make_world(world, model / 'robot.sdf')
    parameters = output / 'robot-state-publisher.yaml'
    parameters.write_text(yaml.safe_dump({'robot_state_publisher': {'ros__parameters': {
        'robot_description': (model / 'robot.urdf').read_text(), 'use_sim_time': args.via_ros}}}))
    processes = []
    controls = 'shared ROS drive and arm endpoints' if args.via_ros else 'direct ROS and Gazebo controls'
    work = 'mounted F100 short-block fixture' if args.grasp_fixture else 'mounted unloaded F100 and mecanum motion'
    result = dict(passed=False, scope=f'{work}, {controls}',
                  source_sha256=asset['description_sha256'],
                  model_sha256=sha256((model / 'robot.sdf').read_bytes()).hexdigest(), physics_engine=engine)
    if args.grasp_fixture:
        result['grasp_angle_rad'] = grasp_angle
    if pad_sensors:
        result['dedicated_pad_sensors'] = pad_sensors
    if args.physics_engine is not None:
        result['physics_engine_sha256'] = sha256(Path(engine).read_bytes()).hexdigest()

    def start(name, command, env=None):
        with (output / (name + '.log')).open('w') as log:
            process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True, env=env)
        processes.append(process)
        return process

    def stop(process):
        for sig, seconds in ((signal.SIGINT, 8.), (signal.SIGTERM, 3.), (signal.SIGKILL, 2.)):
            if process.poll() is not None:
                return
            try:
                os.killpg(process.pid, sig)
                process.wait(timeout=seconds)
            except ProcessLookupError:
                return
            except subprocess.TimeoutExpired:
                continue

    pilot = None
    rclpy.init()
    try:
        start('robot-state-publisher', ['ros2', 'run', 'robot_state_publisher', 'robot_state_publisher',
                                       '--ros-args', '--params-file', str(parameters)])
        gazebo = start('gazebo', ['gz', 'sim', '-s', '-r', '-v', '3',
                                  '--physics-engine', engine, str(world)])
        controllers = start('controllers', ['ros2', 'run', 'controller_manager', 'spawner',
                                            'joint_state_broadcaster', 'mecanum_wheel_controller',
                                            '--controller-manager-timeout', '50', '--switch-timeout', '30'])
        adapter = None
        if args.via_ros:
            package = Path(__file__).resolve().parents[1] / 'src/robot_lab_adapter'
            pythonpath = os.pathsep.join(filter(None, (str(package), os.environ.get('PYTHONPATH'))))
            adapter_cmd = [sys.executable, '-s', '-m', 'robot_lab_adapter.gz_f100_control',
                           '--model', name, '--asset-receipt', str(asset_path)]
            if pad_sensors:
                from f100_harmonic_grasp_fixture import BLOCK, WORLD
                adapter_cmd += ['--pad-config', json.dumps(dict(world=WORLD, pads=pad_sensors,
                                                               payloads={BLOCK: f'{BLOCK}::link::box'}))]
            adapter = start('adapter', adapter_cmd,
                            env=dict(os.environ, PYTHONPATH=pythonpath))
        pilot = Pilot(asset, name, args.via_ros, contacts, model / 'robot.urdf', pad_sensors, grasp_angle=grasp_angle)
        deadline = time.monotonic() + 165.
        while time.monotonic() < deadline:
            if (gazebo.poll() is not None or controllers.poll() not in (None, 0)
                    or (adapter is not None and adapter.poll() is not None)):
                raise RuntimeError('Gazebo or controller bringup stopped')
            rclpy.spin_once(pilot, timeout_sec=.01)
            pilot.tick()
            if pilot.trace and pilot.trace[-1]['sim_s'] >= 25.:
                break
        result.update(pilot.result())
    except (ExternalShutdownException, KeyboardInterrupt):
        result['error'] = 'Qualification interrupted before a terminal result'
    except (OSError, RuntimeError, ValueError) as error:
        result['error'] = str(error)
    finally:
        if pilot is not None:
            if rclpy.ok():
                pilot.neutral()
            if pilot.payload is not None:
                result.setdefault('stages', pilot.payload.checkpoints)
            if pad_sensors:
                result['peak_observed_pad_normal_force_n'] = {
                    side: max((row['payload']['pad_normal_force_n'][side] for row in pilot.trace), default=0.)
                    for side in pad_sensors}
            pilot.destroy_node()
        rclpy.try_shutdown()
        for process in reversed(processes):
            stop(process)
        if pilot is not None:
            (output / 'trace.json').write_text(json.dumps(pilot.trace, indent=2) + '\n')
        (output / 'report.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
