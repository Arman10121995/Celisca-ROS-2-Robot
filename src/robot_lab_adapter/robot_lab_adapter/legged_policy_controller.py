#!/usr/bin/env python3
"""ROS node: velocity command -> model-matched legged policy -> joint PD targets.

Runs one provisioned rl_sar policy (robot_lab_adapter/legged_policy.py) at
its trained period (dt x decimation, in simulation time) from the
simulator's /joint_states and /imu/out, and publishes joint targets that
the simulator tracks with the policy's own PD law: the MuJoCo and Isaac
bridges take ``targets_topic`` (robot_lab_mujoco/joint_pd.py, PhysX
drives); Gazebo takes the same targets as a one-point JointTrajectory on
``trajectory_topic`` for an effort joint_trajectory_controller carrying the
policy gains (legged_policy.ros2_control_pd_parameters).

Safety: commands are clamped to the policy's command range and expire
after ``command_timeout_s`` (zero velocity: the policy stands); stale
joint/IMU state or a tilt beyond ``fall_tilt_rad`` latches SAFE_STOP,
which publishes the default standing pose until ``/legged_policy/reset``.
A policy trained to get up (``source.json`` task in ``GET_UP_TASKS``) acts
at any tilt: lying on its side or back is its starting state, so only
stale state and policy failures stop it.

Yaw-rate trim: with ``yaw_rate_trim_gain`` > 0 (-1 takes the policy's
entry in ``legged_policy.YAW_RATE_TRIM``, else off), the yaw command handed
to the policy is trimmed by integral feedback from the measured world yaw
rate, within the command limit (``YawRateTrim``); status reports it.

Fall recovery: with ``recovery_policy`` (a get-up policy with the main
policy's timing, for all or some of its joints), a tilt beyond ``fall_tilt_rad`` hands control to it instead of
SAFE_STOP. Once the body has stayed within ``recovered_tilt_rad`` for
``recovered_hold_s`` of sim time, the main policy resumes from a reset
history. An attempt still down after ``get_up_retry_s`` is stuck: the legs
take the policy's retry pose for ``get_up_retry_pose_s`` and it starts over
(``retry_pose_targets``). ``/legged_policy/status`` reports the active policy and switches.
The get-up policy's ``source.json`` can ask for more: ``settle`` (limp legs until the
robot lies still, for a policy trained from robots at rest) and ``ready`` (hand back only
once the body is slow and its joints are near the default pose). A joint that it does not
drive holds the main policy's default pose (``with_held_joints``).
The simulator keeps the main policy's PD gains and torque limits throughout.
If the get-up policy was trained with other gains, its targets are shifted
from the measured joint state so the simulator's law gives the trained
torque (``matched_targets``), refreshed with every joint state.
"""
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import Trigger

# Training tasks whose policies start from fallen poses (legged_training.py).
GET_UP_TASKS = ('get_up', 'get_up_roll')
# Contract fields two policies must share for one to take over from the other.
SHARED_FIELDS = ('dt', 'decimation')


def recovery_mismatch(main, recovery):
    """Why ``recovery`` cannot take over from ``main`` (a reason string), or ''."""
    if recovery.source.get('task') not in GET_UP_TASKS:
        return 'recovery policy task %r is not a get-up task' % recovery.source.get('task')
    for name in SHARED_FIELDS:
        if not np.array_equal(np.asarray(getattr(main, name)), np.asarray(getattr(recovery, name))):
            return 'recovery policy %s differs from the main policy' % name
    if set(recovery.training_joint_names()) - set(main.training_joint_names()):
        return 'recovery policy joints differ from the main policy'
    if not same_pd_law(main, recovery):
        if len(main.wheel_indices) or len(recovery.wheel_indices):
            return 'recovery policy gains differ from the main policy on a wheeled robot'
        if not np.all(np.asarray(main.rl_kp) > 0):
            return 'the main policy has a joint without a position gain'
    return ''


def _by_joint(contract, values):
    return dict(zip(contract.training_joint_names(), np.asarray(values, float)))


def same_pd_law(main, recovery):
    """Whether both policies were trained with the same gains and wheels, joint by joint."""
    wheels = [{c.training_joint_names()[i] for i in c.wheel_indices} for c in (main, recovery)]
    return wheels[0] == wheels[1] and all(
        _by_joint(main, getattr(main, name)) == _by_joint(recovery, getattr(recovery, name))
        for name in ('rl_kp', 'rl_kd'))


def with_held_joints(targets, main):
    """``targets`` plus the main policy's default pose and gains for each joint they lack."""
    missing = [i for i, name in enumerate(main.training_joint_names()) if name not in targets.names]
    if not missing:
        return targets
    names = main.training_joint_names()
    return JointTargets(
        targets.names + [names[i] for i in missing],
        *(np.concatenate([own, np.asarray(held, float)[missing]]) for own, held in (
            (targets.position, main.default_dof_pos), (targets.velocity, np.zeros(len(names))),
            (targets.kp, main.rl_kp), (targets.kd, main.rl_kd), (targets.torque_limit, main.torque_limits))))


def limp_targets(policy):
    """No position gain, only the policy's damping."""
    targets = policy.targets()
    targets.kp = np.zeros_like(targets.kp)
    return targets


def is_still(settle, gyro, velocities):
    """Whether the robot lies still, by a ``settle`` entry's ``max_gyro`` and ``max_joint_velocity``."""
    return math.hypot(*gyro) < settle['max_gyro'] and max(map(abs, velocities)) < settle['max_joint_velocity']


def is_ready(policy, gyro, positions):
    """Whether the main policy can take over, by ``ready`` in the get-up policy's source.json, if any."""
    ready = policy.contract.source.get('ready')
    if not ready:
        return True
    off = [abs(positions[name]-default) for name, default in zip(policy.names, policy.contract.default_dof_pos)
           if any(part in name for part in ready['joints'])]
    return math.hypot(*gyro) < ready['max_gyro'] and max(off) < ready['max_joint_error']


def targets_with_gains(targets, names):
    """Positions, then kp, then kd, in ``names`` order, for a simulator that applies them itself."""
    index = [targets.names.index(name) for name in names]
    return [float(values[i]) for values in (targets.position, targets.kp, targets.kd) for i in index]


def matched_targets(targets, names, kp, kd, q, dq):
    """``targets`` in ``names`` order, for a simulator that runs gains ``kp``/``kd``.

    The simulator applies kp (target - q) - kd dq. Where the policy's own gains differ, its
    position target is shifted so that this equals the policy's torque at the measured q, dq.
    """
    index = [targets.names.index(name) for name in names]
    position, velocity, own_kp, own_kd = (
        np.asarray(values, float)[index]
        for values in (targets.position, targets.velocity, targets.kp, targets.kd))
    kp, kd, q, dq = (np.asarray(values, float) for values in (kp, kd, q, dq))
    same = (own_kp == kp) & (own_kd == kd)
    shifted = q+(own_kp*(position-q)-(own_kd-kd)*dq)/np.where(same, 1.0, kp)
    return JointTargets(list(names), np.where(same, position, shifted), velocity, kp, kd,
                        np.asarray(targets.torque_limit, float)[index])


def retry_pose_targets(policy):
    """Targets of the pose taken between two get-up attempts, with the get-up policy's gains.

    ``retry_pose`` in the policy's source.json, by joint; the default pose for any other joint.
    A policy can settle in a motionless pose on its side, and only another pose gets it out.
    """
    targets, pose = policy.targets(), policy.contract.source.get('retry_pose') or {}
    targets.position = np.array([pose.get(name, value) for name, value in zip(targets.names, targets.position)], float)
    return targets


from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from robot_lab_adapter.legged_policy import (
    YAW_RATE_TRIM, JointTargets, LeggedPolicy, LeggedState, PolicyContract, YawRateTrim, clamp_command, mujoco_pd_config,
    world_yaw_rate,
)


def policy_directory(name):
    """Installed policy directory for an rl_sar '<robot>_<variant>' name or a path."""
    if os.path.isdir(name):
        return name
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('robot_lab_adapter'), 'policies', 'rl_sar', name)


# The bridge config lives with the pure contract module; kept under the
# old name so existing callers of this node module keep working.
pd_config = mujoco_pd_config


def trajectory_message(names, positions, velocities, velocity_joint):
    """One-point JointTrajectory for an effort joint_trajectory_controller.

    Position joints carry their target position and zero velocity (the
    policy's ``kd (0 - dq)`` term); velocity joints (wheels, controller
    gain p = 0) carry their target velocity.  An unstamped header and
    time_from_start 0 make the controller apply it immediately.
    """
    point = JointTrajectoryPoint()
    point.positions = [0.0 if wheel else float(p) for p, wheel in zip(positions, velocity_joint)]
    point.velocities = [float(v) if wheel else 0.0 for v, wheel in zip(velocities, velocity_joint)]
    message = JointTrajectory(joint_names=list(names))
    message.points = [point]
    return message


class LeggedPolicyController(Node):
    def __init__(self):
        super().__init__('legged_policy_controller')
        self.declare_parameter('policy', '')
        self.declare_parameter('targets_topic', '/legged_policy/joint_targets')
        self.declare_parameter('trajectory_topic', '')
        self.declare_parameter('command_topics', ['/robot_lab_controller/cmd_vel_unstamped', '/cmd_vel'])
        self.declare_parameter('command_limits', [0.8, 0.4, 1.0])
        self.declare_parameter('command_timeout_s', 0.5)
        self.declare_parameter('state_timeout_s', 0.5)
        self.declare_parameter('fall_tilt_rad', 1.0)
        self.declare_parameter('recovery_policy', '')
        self.declare_parameter('recovered_tilt_rad', 0.35)
        self.declare_parameter('recovered_hold_s', 1.0)
        # Successful get-ups took under 4 s (2026-12-23); a longer attempt is stuck.
        self.declare_parameter('get_up_retry_s', 5.0)
        self.declare_parameter('get_up_retry_pose_s', 0.8)
        # The simulator takes gains with the targets (MuJoCo, robot_lab_mujoco/joint_pd.py).
        self.declare_parameter('gains_in_targets', False)
        self.declare_parameter('yaw_rate_trim_gain', -1.0)
        directory = policy_directory(self.get_parameter('policy').value)
        self.contract = PolicyContract.load(directory)
        self.policy = LeggedPolicy(self.contract, model_path=os.path.join(directory, 'policy.onnx'))
        self.get_up = self.contract.source.get('task') in GET_UP_TASKS
        self.recovery, self.recovering, self.upright_since, self.switches = None, False, None, []
        self.attempt_since, self.pose_until = None, None
        self.settle_since, self.still_since = None, None
        recovery_name = str(self.get_parameter('recovery_policy').value or '')
        if recovery_name and not self.get_up:
            recovery_directory = policy_directory(recovery_name)
            recovery_contract = PolicyContract.load(recovery_directory)
            reason = recovery_mismatch(self.contract, recovery_contract)
            if reason:
                raise ValueError(reason)
            self.recovery = LeggedPolicy(recovery_contract,
                                         model_path=os.path.join(recovery_directory, 'policy.onnx'))
            self.recovery_name = recovery_contract.source.get('variant', recovery_name)
            self.recovery_matched = not same_pd_law(self.contract, recovery_contract)
            self.recovery_targets = None
        self.limits = [float(v) for v in self.get_parameter('command_limits').value]
        gain = float(self.get_parameter('yaw_rate_trim_gain').value)
        if gain < 0.0:
            gain = float(YAW_RATE_TRIM.get(os.path.basename(os.path.normpath(directory)), 0.0))
        self.yaw_trim, self.policy_yaw = YawRateTrim(gain, self.limits[2]), 0.0
        self.command, self.command_time = [0.0, 0.0, 0.0], None
        self.joints, self.joint_time = None, None
        self.imu, self.imu_time = None, None
        # Terrain heights around the base, for policies that observe them
        # (the simulator's height-scan publisher; see legged_policy.HEIGHT_SCAN).
        self.scan, self.scan_time = None, None
        self.state, self.reason = 'waiting_for_state', ''
        self.steps = 0
        self.targets_pub = self.create_publisher(
            Float64MultiArray, self.get_parameter('targets_topic').value, 1)
        self.status_pub = self.create_publisher(String, '/legged_policy/status', 1)
        trajectory_topic = str(self.get_parameter('trajectory_topic').value or '')
        self.trajectory_pub = (self.create_publisher(JointTrajectory, trajectory_topic, 1)
                               if trajectory_topic else None)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 5)
        self.create_subscription(Imu, '/imu/out', self.on_imu, 5)
        if self.contract.height_scan is not None:
            from std_msgs.msg import Float32MultiArray
            from robot_lab_adapter.legged_policy import HEIGHT_SCAN_TOPIC
            self.create_subscription(Float32MultiArray, HEIGHT_SCAN_TOPIC, self.on_scan, 5)
        for topic in self.get_parameter('command_topics').value:
            self.create_subscription(Twist, topic, self.on_command, 5)
        self.create_service(Trigger, '/legged_policy/reset', self.on_reset)
        self.create_timer(self.contract.policy_period, self.tick)
        self.create_timer(0.5, self.report)
        self.get_logger().info('Legged policy %s/%s (%s, revision %s): %d joints, %.0f Hz%s'
                               % (self.contract.source.get('robot'), self.contract.source.get('variant'),
                                  self.contract.source.get('upstream'), self.contract.source.get('revision', '')[:8],
                                  self.contract.num_dofs, 1.0/self.contract.policy_period,
                                  '; get-up policy: no tilt stop' if self.get_up else ''))

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def on_joints(self, message):
        positions = dict(zip(message.name, message.position))
        velocities = dict(zip(message.name, message.velocity)) if message.velocity else {}
        if self.joints is None:
            self.joints = ({}, {})
        self.joints[0].update(positions)
        self.joints[1].update({name: velocities.get(name, 0.0) for name in positions})
        self.joint_time = self.now()
        if self.recovery is not None and self.state == 'recovering' and self.recovery_matched \
                and self.recovery_targets is not None and not self.get_parameter('gains_in_targets').value:
            self.publish_recovery()

    def on_imu(self, message):
        q, w = message.orientation, message.angular_velocity
        self.imu = ((q.w, q.x, q.y, q.z), (w.x, w.y, w.z))
        self.imu_time = self.now()

    def on_scan(self, message):
        self.scan = list(message.data)
        self.scan_time = self.now()

    def on_command(self, message):
        self.command = clamp_command((message.linear.x, message.linear.y, message.angular.z), self.limits)
        self.command_time = self.now()

    def on_reset(self, _request, response):
        self.policy.reset()
        self.yaw_trim.reset()
        self.state, self.reason = 'waiting_for_state', ''
        response.success, response.message = True, 'Policy state reset; standing pose until fresh state.'
        return response

    def publish(self, targets):
        velocity_joint = [m == 'velocity' for m in self._modes()]
        values = np.where(velocity_joint, targets.velocity, targets.position)
        self.targets_pub.publish(Float64MultiArray(data=[float(v) for v in values]))
        if self.trajectory_pub is not None:
            self.trajectory_pub.publish(trajectory_message(
                self.policy.names, targets.position, targets.velocity, velocity_joint))

    def publish_recovery(self):
        names = self.policy.names
        if self.recovery_matched and self.get_parameter('gains_in_targets').value:
            self.targets_pub.publish(Float64MultiArray(data=targets_with_gains(self.recovery_targets, names)))
            return
        self.publish(matched_targets(
            self.recovery_targets, names, self.contract.rl_kp, self.contract.rl_kd,
            [self.joints[0][name] for name in names], [self.joints[1][name] for name in names]))

    def retry_get_up(self, now, tilt):
        """After an attempt of get_up_retry_s: the retry pose for a moment, then a fresh attempt."""
        if self.pose_until is not None:
            if now >= self.pose_until:
                self.attempt_since, self.pose_until = now, None
                self.recovery.reset()
        elif now - self.attempt_since >= float(self.get_parameter('get_up_retry_s').value):
            self.pose_until = now + float(self.get_parameter('get_up_retry_pose_s').value)
            self.recovery.reset()
            self.switches.append(dict(t=round(now, 3), to='retry', tilt_rad=round(tilt, 3)))
            self.get_logger().warn('Still down (tilt %.2f rad): moving the legs and trying again' % tilt)

    def settle(self, now, gyro):
        """Limp until the robot has lain still for ``still_s``, or for ``max_s`` in all; then the attempt starts."""
        settle = self.recovery.contract.source['settle']
        still = is_still(settle, gyro, [self.joints[1][name] for name in self.recovery.names])
        self.still_since = (now if self.still_since is None else self.still_since) if still else None
        if (still and now - self.still_since >= settle['still_s']) or now - self.settle_since >= settle['max_s']:
            self.settle_since, self.attempt_since = None, now
            self.switches.append(dict(t=round(now, 3), to='attempt'))

    def _modes(self):
        wheels = set(self.contract.wheel_indices)
        return ['velocity' if i in wheels else 'position' for i in range(self.contract.num_dofs)]

    def standing(self):
        self.policy.actions[:] = 0.0
        self.publish(self.policy.targets())

    def tick(self):
        now = self.now()
        timeout = float(self.get_parameter('state_timeout_s').value)
        fresh = (self.joints is not None and self.imu is not None
                 and now-self.joint_time <= timeout and now-self.imu_time <= timeout
                 and (self.contract.height_scan is None
                      or (self.scan is not None and now-self.scan_time <= timeout)))
        if self.state == 'safe_stop':
            self.standing()
            return
        if not fresh:
            if self.state in ('running', 'recovering'):
                self.state, self.reason = 'safe_stop', 'joint/IMU/height-scan state went stale'
            self.standing()
            return
        names = self.policy.names
        if any(name not in self.joints[0] for name in names):
            self.state, self.reason = 'safe_stop', 'joint_states lacks policy joints'
            self.standing()
            return
        quaternion, gyro = self.imu
        gravity_z = 1.0-2.0*(quaternion[1]**2+quaternion[2]**2)   # body z in world z
        tilt = math.acos(max(-1.0, min(1.0, gravity_z)))
        fallen = tilt > float(self.get_parameter('fall_tilt_rad').value)
        if self.recovery is not None:
            if fallen and not self.recovering:
                self.recovering, self.upright_since = True, None
                self.attempt_since, self.pose_until = now, None
                self.settle_since = now if self.recovery.contract.source.get('settle') else None
                self.still_since = None
                self.recovery.reset()
                self.recovery_targets = None
                self.switches.append(dict(t=round(now, 3), to='recovery', tilt_rad=round(tilt, 3)))
                self.get_logger().warn('Fall (tilt %.2f rad): %s takes over' % (tilt, self.recovery_name))
            elif self.recovering and self.settle_since is not None:
                self.settle(now, gyro)
            elif self.recovering:
                if tilt < float(self.get_parameter('recovered_tilt_rad').value) \
                        and is_ready(self.recovery, gyro, self.joints[0]):
                    self.upright_since = now if self.upright_since is None else self.upright_since
                    # A robot that got up and wobbles gets a full attempt, not the retry pose at once.
                    self.attempt_since, self.pose_until = now, None
                    if now - self.upright_since >= float(self.get_parameter('recovered_hold_s').value):
                        self.recovering = False
                        self.policy.reset()
                        self.switches.append(dict(t=round(now, 3), to='main', tilt_rad=round(tilt, 3)))
                        self.get_logger().info('Upright again: main policy resumes')
                else:
                    self.upright_since = None
                    self.retry_get_up(now, tilt)
        elif not self.get_up and fallen:
            self.state, self.reason = 'safe_stop', 'tilt %.2f rad exceeds the fall limit' % tilt
            self.standing()
            return
        command = list(self.command)
        if self.recovering or self.command_time is None or \
                now-self.command_time > float(self.get_parameter('command_timeout_s').value):
            command = [0.0, 0.0, 0.0]
        command[2] = self.policy_yaw = self.yaw_trim(command[2], world_yaw_rate(quaternion, gyro),
                                                     self.contract.policy_period)
        state = LeggedState(self.joints[0], self.joints[1], quaternion, gyro, height_scan=self.scan)
        try:
            if self.recovering and self.settle_since is not None:
                targets = limp_targets(self.recovery)
            elif self.recovering and self.pose_until is not None:
                targets = retry_pose_targets(self.recovery)
            else:
                targets = (self.recovery if self.recovering else self.policy).step(state, command)
        except (ValueError, RuntimeError) as exc:
            self.state, self.reason = 'safe_stop', 'policy failure: %s' % exc
            self.standing()
            return
        self.state = 'recovering' if self.recovering else 'running'
        self.steps += 1
        if self.recovering:
            self.recovery_targets = with_held_joints(targets, self.contract)
            self.publish_recovery()
        else:
            self.publish(targets)

    def report(self):
        self.status_pub.publish(String(data=json.dumps(dict(
            state=self.state, reason=self.reason, steps=self.steps, command=self.command,
            yaw_rate_trim_gain=self.yaw_trim.gain, policy_yaw_command=round(self.policy_yaw, 3),
            policy=self.contract.source.get('robot', '')+'/'+self.contract.source.get('variant', ''),
            recovery_policy=getattr(self, 'recovery_name', None), recovering=self.recovering,
            switches=self.switches[-20:],
            qualification='experimental model-matched policy; validation per robot/map pending'))))


def main():
    rclpy.init()
    node = LeggedPolicyController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
