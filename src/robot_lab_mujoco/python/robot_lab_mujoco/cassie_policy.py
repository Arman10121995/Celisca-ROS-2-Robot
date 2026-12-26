"""Native locomotion of Agility's Cassie with a published walking policy (R3.6).

The actor comes from Oregon State's apex project (osudrl/apex, MIT). Its
control step follows the project's Cassie environment and the motor model of
its simulator:

- A feed-forward ReLU network decides at 33 Hz; its output plus a fixed pose
  is the target of a PD law on the ten geared motors.
- The motors give full torque up to half of their no-load speed and less
  above it. A command reaches the joint six 0.5 ms steps later.
- A gait clock runs all the time, so the robot steps in place at zero speed.
- The policy takes a forward speed only. It turns because the orientation and
  the velocities it observes are expressed in the heading it should have,
  which is the integral of the commanded yaw rate.

The leg springs and the tarsus joints are passive and only observed. The
policy also sees the simulator's true base velocity and acceleration, which a
real robot has to estimate. This is an experimental controller, not a walking
certificate.
"""
import math
from pathlib import Path

import numpy as np
import yaml

from robot_lab_mujoco.mujoco_spawner import height_scan
from robot_lab_mujoco.toddlerbot_policy import heading_of, relative_orientation
from robot_lab_mujoco.unitree_policy import NativeUnitreePolicy, file_digest


class Actor:
    """Normalised input, linear layers with ReLU between them."""

    def __init__(self, weights):
        layers = sorted(int(key.split('.')[1]) for key in weights if key.endswith('.weight'))
        self.layers = [(weights['actor.%d.weight' % n], weights['actor.%d.bias' % n]) for n in layers]
        self.mean, self.std = weights['obs_mean'], weights['obs_std']
        self.inputs, self.outputs = self.layers[0][0].shape[1], self.layers[-1][0].shape[0]
        if self.mean.shape != (self.inputs,) or self.std.shape != (self.inputs,) or np.any(self.std <= 0):
            raise ValueError('Invalid observation normalisation')

    def __call__(self, x):
        x = (x - self.mean) / self.std
        for index, (weight, bias) in enumerate(self.layers):
            x = weight @ x + bias
            if index < len(self.layers) - 1:
                x = np.maximum(x, 0)
        return x


def motor_torque(command, velocity, limit, no_load):
    """Motor-side torque within the speed-dependent limit: full up to half the no-load speed, zero at it."""
    available = np.clip(2 * limit * (1 - np.abs(velocity) / no_load), 0, limit)
    return np.clip(command, -available, available)


def in_heading(vector, heading):
    """A world vector in the frame turned by *heading* about the vertical."""
    c, s = math.cos(heading), math.sin(heading)
    return np.array([c * vector[0] + s * vector[1], -s * vector[0] + c * vector[1], vector[2]])


class NativeCassiePolicy(NativeUnitreePolicy):
    """Speed and heading policy at 33 Hz over the geared motor model at every physics step."""

    def __init__(self, model, data, manifest_path, native_path):  # noqa: D107 - see the module docstring
        import mujoco

        self.mj, self.model, self.data = mujoco, model, data
        manifest = yaml.safe_load(Path(manifest_path).read_text())
        if manifest.get('schema_version') != 1 or manifest.get('controller') != 'cassie':
            raise ValueError('Not a Cassie native locomotion contract')
        if Path(native_path).resolve() != Path(manifest['native_model']).resolve():
            raise ValueError('Policy must use its exact native robot model')
        for resource in manifest['resources']:
            if file_digest(resource['path']) != resource['sha256']:
                raise ValueError('Changed policy resource: ' + resource['path'])
        self.names = list(manifest['joint_names'])
        self.count = len(self.names)
        joints = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in self.names]
        passive = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in manifest['passive_joints']]
        actuators = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
                     for name in manifest['actuator_names']]
        if len(actuators) != self.count or min(joints + passive + actuators) < 0:
            raise ValueError('Native policy joint/actuator is missing')
        self.gear = self.vector(manifest['gears'], 'gears')
        for index, (joint, actuator) in enumerate(zip(joints, actuators)):
            if (model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_HINGE
                    or model.actuator_trntype[actuator] != mujoco.mjtTrn.mjTRN_JOINT
                    or model.actuator_trnid[actuator, 0] != joint
                    or not np.allclose(model.actuator_gear[actuator], [self.gear[index], 0, 0, 0, 0, 0])
                    or model.actuator_gaintype[actuator] != mujoco.mjtGain.mjGAIN_FIXED
                    or model.actuator_gainprm[actuator, 0] != 1
                    or model.actuator_biastype[actuator] != mujoco.mjtBias.mjBIAS_NONE):
                raise ValueError('Policy requires the original geared torque motors')
        self.actuators = np.array(actuators, dtype=int)
        free = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
        if not free:
            raise ValueError('Locomotion requires a native free root joint')
        self.base_q, self.base_v = int(model.jnt_qposadr[free[0]]), int(model.jnt_dofadr[free[0]])
        self.root = int(model.body_rootid[model.jnt_bodyid[free[0]]])
        self.qpos = np.array([model.jnt_qposadr[j] for j in joints], dtype=int)
        self.dof = np.array([model.jnt_dofadr[j] for j in joints], dtype=int)
        self.passive_q = np.array([model.jnt_qposadr[j] for j in passive], dtype=int)
        self.passive_v = np.array([model.jnt_dofadr[j] for j in passive], dtype=int)
        self.nominal = self.vector(manifest['nominal'], 'nominal')
        self.offset = self.vector(manifest['action_offset'], 'action offset')
        self.kp, self.kd = self.vector(manifest['kps'], 'kp'), self.vector(manifest['kds'], 'kd')
        self.torque = self.vector(manifest['motor_torque_nm'], 'motor torque')
        self.no_load = self.vector(manifest['motor_no_load_rad_s'], 'no-load speed')
        if np.any(np.concatenate([self.kp, self.kd, self.torque, self.no_load]) <= 0):
            raise ValueError('Invalid gains or motor limits')
        # Forward speed, no sidestepping, yaw rate.
        self.command_limits = np.asarray(manifest['command_limits'], dtype=np.float32)
        self.reverse = float(manifest['reverse_limit'])
        if (self.command_limits.shape != (3,) or not np.all(np.isfinite(self.command_limits))
                or self.command_limits[1] != 0 or min(self.command_limits[0], self.command_limits[2]) <= 0
                or not 0 <= self.reverse <= self.command_limits[0]):
            raise ValueError('Invalid speed and heading contract')
        clock = manifest['gait']
        self.phase_length, self.phase_step = float(clock['length']), float(clock['step'])
        self.dt, self.decimation = float(manifest['simulation_dt']), int(manifest['decimation'])
        self.delay = int(manifest['torque_delay_steps'])
        if (not 0 < self.phase_step < self.phase_length or not 0 < self.dt <= .001 or self.decimation < 1
                or self.delay < 0):
            raise ValueError('Invalid gait clock, cadence or torque delay')
        self.model.opt.timestep = self.dt
        self.timeout = float(manifest.get('command_timeout_s', .5))
        self.max_tilt = float(manifest.get('max_tilt_rad', .9))
        if not 0 < self.timeout <= 2 or not 0 < self.max_tilt < math.pi / 2:
            raise ValueError('Invalid watchdog or fall threshold')
        self.policy = Actor(dict(np.load(manifest['checkpoint'], allow_pickle=False)))
        if (self.policy.inputs, self.policy.outputs) != (17 + 2 * (self.count + len(passive)), self.count):
            raise ValueError('Policy/contract dimensions differ')
        self.robot = manifest['robot']
        self.reset()

    def reset(self):
        super().reset()
        self.target = self.offset.copy()
        self.phase, self.heading = 0., None
        self.line = [np.zeros(self.count) for _ in range(self.delay)]
        self.status = 'zero_velocity_balance'

    def receive(self, vx, vy, yaw, now=None):
        accepted = super().receive(vx, vy, yaw, now)
        self.command[0] = max(self.command[0], -self.reverse)
        return accepted

    def before_step(self):
        q, v = self.data.qpos, self.data.qvel
        quaternion = q[self.base_q + 3:self.base_q + 7]
        if (not np.all(np.isfinite(q)) or not np.all(np.isfinite(v))
                or abs(float(np.linalg.norm(quaternion)) - 1) > .01):
            self.stop('Non-finite or invalid native state')
        elif 1 - 2 * (quaternion[1]**2 + quaternion[2]**2) < math.cos(self.max_tilt):
            self.stop('Fall threshold exceeded; reset required')
        if self.fault:
            self.data.ctrl[self.actuators] = 0
            return
        joint = self.kp * (self.target - q[self.qpos]) - self.kd * v[self.dof]
        self.line.append(motor_torque(joint / self.gear, v[self.dof] * self.gear, self.torque, self.no_load))
        self.data.ctrl[self.actuators] = self.line.pop(0)

    def observe(self, speed):
        q, v = self.data.qpos, self.data.qvel
        clock = 2 * math.pi * self.phase / self.phase_length
        return np.concatenate([
            [self.height()], relative_orientation(q[self.base_q + 3:self.base_q + 7], self.heading), q[self.qpos],
            in_heading(v[self.base_v:self.base_v + 3], self.heading), v[self.base_v + 3:self.base_v + 6],
            v[self.dof], in_heading(self.data.qacc[self.base_v:self.base_v + 3], self.heading),
            q[self.passive_q], v[self.passive_v], [math.sin(clock), math.cos(clock), speed]])

    def height(self):
        """Pelvis height over the ground below it; over nothing, its height in the world."""
        x, y, z = self.data.qpos[self.base_q:self.base_q + 3]
        ground = height_scan(self.model, self.data, [(x, y)], float(z), self.root)[0]
        return float(z - ground) if ground > -1e3 else float(z)

    def after_step(self):
        self.steps += 1
        if self.fault or self.steps % self.decimation:
            return
        command = self.current_command()
        if self.heading is None:
            self.heading = heading_of(self.data.qpos[self.base_q + 3:self.base_q + 7])
        try:
            obs = self.observe(float(command[0]))
            if not np.all(np.isfinite(obs)):
                raise ValueError('Non-finite observation')
            self.action = self.vector(self.policy(obs), 'policy action')
        except Exception as exc:
            self.stop('Policy inference failed: ' + str(exc))
            return
        self.target = self.action + self.offset
        self.heading = math.remainder(self.heading + float(command[2]) * self.dt * self.decimation, 2 * math.pi)
        self.phase += self.phase_step
        if self.phase > self.phase_length:
            self.phase = 0.
        self.status = 'policy_active' if np.any(command) else 'zero_velocity_balance'
