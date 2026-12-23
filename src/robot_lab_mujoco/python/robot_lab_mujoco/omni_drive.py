"""Velocity drive for a native MJCF base on omnidirectional wheels.

The model carries velocity servos on its wheels and free rollers on their rims,
so the drive is the inverse kinematics of the rollers' contact points: wheel w
with axis a and centre c drives along t = a x z, and turns at

    (v . t + yaw * (c_x t_y - c_y t_x)) / contact_radius

Commands are ramped, and scaled together when a wheel would saturate, so the
direction of travel is kept. Speeds are open loop: there is no odometry.
"""
import math
import time
from pathlib import Path

import numpy as np
import yaml

from robot_lab_mujoco.unitree_policy import file_digest, projected_gravity


def wheel_matrix(axes, centres, contact_radius):
    """Wheel speeds per unit [vx, vy, yaw rate], from wheel axes and centres in the base frame."""
    rows = []
    for axis, centre in zip(axes, centres):
        drive = np.cross(axis, [0., 0., 1.])
        drive /= np.linalg.norm(drive)
        rows.append([drive[0], drive[1], centre[0] * drive[1] - centre[1] * drive[0]])
    return np.array(rows) / contact_radius


class NativeOmniDrive:
    """Watchdog, ramp and saturation around the wheel kinematics of one native model."""

    def __init__(self, model, data, manifest_path, native_path):
        import mujoco

        self.mj, self.model, self.data = mujoco, model, data
        manifest = yaml.safe_load(Path(manifest_path).read_text())
        if manifest.get('schema_version') != 1 or manifest.get('controller') != 'omni_drive':
            raise ValueError('Not an omnidirectional drive contract')
        if Path(native_path).resolve() != Path(manifest['native_model']).resolve():
            raise ValueError('The drive must use its exact native robot model')
        for resource in manifest['resources']:
            if file_digest(resource['path']) != resource['sha256']:
                raise ValueError('Changed drive resource: ' + resource['path'])
        actuators = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
                     for name in manifest['wheel_actuators']]
        if len(actuators) < 3 or min(actuators) < 0:
            raise ValueError('An omnidirectional drive needs at least three wheel servos')
        for actuator in actuators:
            if (model.actuator_trntype[actuator] != mujoco.mjtTrn.mjTRN_JOINT
                    or not model.actuator_ctrllimited[actuator]
                    or model.actuator_gainprm[actuator, 0] <= 0
                    or model.actuator_biasprm[actuator, 2] != -model.actuator_gainprm[actuator, 0]):
                raise ValueError('The drive requires limited wheel velocity servos')
        self.actuators = np.array(actuators, dtype=int)
        self.joints = model.actuator_trnid[self.actuators, 0]
        self.wheel_limit = float(np.min(np.abs(model.actuator_ctrlrange[self.actuators])))
        free = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
        if not free:
            raise ValueError('The drive requires a native free root joint')
        self.base_q, self.base = int(model.jnt_qposadr[free[0]]), int(model.jnt_bodyid[free[0]])
        # The operator owns no joint pose: wheels and rollers start where the model puts them.
        self.qpos, self.nominal = np.zeros(0, dtype=int), np.zeros(0)
        self.command_limits = np.asarray(manifest['command_limits'], dtype=float)
        self.acceleration = np.asarray(manifest['acceleration_limits'], dtype=float)
        self.timeout = float(manifest.get('command_timeout_s', .5))
        self.max_tilt = float(manifest.get('max_tilt_rad', .9))
        for limits in (self.command_limits, self.acceleration):
            if limits.shape != (3,) or not np.all(np.isfinite(limits)) or np.any(limits <= 0):
                raise ValueError('Invalid velocity command contract')
        if not 0 < self.timeout <= 2 or not 0 < self.max_tilt < math.pi / 2:
            raise ValueError('Invalid watchdog or tilt threshold')
        self.matrix = self.kinematics(float(manifest['contact_radius_m']))
        if np.linalg.matrix_rank(self.matrix) < 3:
            raise ValueError('The wheels cannot drive in every direction')
        self.dt = float(model.opt.timestep)
        self.robot = manifest['robot']
        self.reset()

    def kinematics(self, contact_radius):
        """Wheel axes and centres of the model at its reference pose; the rollers define the centre."""
        model, state = self.model, self.mj.MjData(self.model)
        self.mj.mj_kinematics(model, state)
        rotation, origin = state.xmat[self.base].reshape(3, 3), state.xpos[self.base]
        axes, centres = [], []
        for joint in self.joints:
            wheel = int(model.jnt_bodyid[joint])
            rollers = [int(model.body_jntadr[body]) for body in range(model.nbody)
                       if model.body_parentid[body] == wheel and model.body_jntnum[body]]
            if len(rollers) < 3:
                raise ValueError('An omnidirectional wheel needs free rollers')
            axes.append(rotation.T @ state.xaxis[joint])
            centres.append(rotation.T @ (np.mean(state.xanchor[rollers], axis=0) - origin))
        return wheel_matrix(axes, centres, contact_radius)

    def reset(self):
        self.steps = 0
        self.command, self.ramped = np.zeros(3), np.zeros(3)
        self.last_command = None
        self.fault, self.status = '', 'stopped'
        self.data.ctrl[self.actuators] = 0

    def receive(self, vx, vy, yaw, now=None):
        values = np.array([vx, vy, yaw], dtype=float)
        if not np.all(np.isfinite(values)):
            self.stop('Non-finite velocity command')
            return False
        if self.fault:
            return False
        self.command = np.clip(values, -self.command_limits, self.command_limits)
        self.last_command = time.monotonic() if now is None else now
        return True

    def stop(self, reason):
        self.fault, self.status = reason, 'safe_stop'
        self.command[:], self.ramped[:] = 0, 0
        self.data.ctrl[self.actuators] = 0

    def current_command(self, now=None):
        now = time.monotonic() if now is None else now
        if self.fault or self.last_command is None or now - self.last_command > self.timeout:
            return np.zeros(3)
        return self.command.copy()

    def before_step(self):
        quaternion = self.data.qpos[self.base_q + 3:self.base_q + 7]
        if (not np.all(np.isfinite(self.data.qpos)) or not np.all(np.isfinite(self.data.qvel))
                or abs(float(np.linalg.norm(quaternion)) - 1) > .01):
            self.stop('Non-finite or invalid native state')
        elif projected_gravity(quaternion)[2] > -math.cos(self.max_tilt):
            self.stop('Tilt threshold exceeded; reset required')
        if self.fault:
            self.data.ctrl[self.actuators] = 0
            return
        step = self.acceleration * self.dt
        self.ramped += np.clip(self.current_command() - self.ramped, -step, step)
        wheels = self.matrix @ self.ramped
        wheels /= max(1., float(np.max(np.abs(wheels))) / self.wheel_limit)
        self.data.ctrl[self.actuators] = wheels
        self.status = 'driving' if np.any(self.ramped) else 'stopped'

    def after_step(self):
        self.steps += 1

    def state(self):
        return dict(robot=self.robot, status=self.status, fault=self.fault, sim_time=float(self.data.time),
                    root_pose_truth=self.data.qpos[self.base_q:self.base_q + 7].tolist(),
                    command=self.current_command().tolist(), physics_steps=self.steps,
                    wheel_speed_targets=self.data.ctrl[self.actuators].tolist(),
                    qualification='experimental open-loop drive; no odometry, terrain or navigation claim')
