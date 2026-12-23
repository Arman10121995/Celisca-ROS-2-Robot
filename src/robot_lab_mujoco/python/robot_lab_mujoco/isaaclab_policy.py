"""Native quadruped locomotion with the velocity policies NVIDIA publishes for Isaac Lab (R3.6).

The checkpoints are the flat-ground rsl_rl actors of the Isaac-Velocity-Flat
tasks. Observation, action and actuator models follow the Isaac Lab configs:

    obs = [v_body, w_body, gravity_body, vx, vy, wyaw, q - q0, dq, previous action]
    q* = q0 + action_scale * action,  every 20 ms

The torque between two decisions comes from the actuator model of the training:
the ANYdrive network (an LSTM on position error and velocity) for ANYmal, and a
PD law with an angle-dependent knee limit for Spot.

Policy and network run in NumPy on weights read from the published files. The
policies were trained on NVIDIA's USD models in PhysX; here they run on the
Menagerie models, so this is an experimental sim-to-sim controller, not a
walking certificate. They also observe the simulator's true base velocity,
which a real robot has to estimate.
"""
import math
from pathlib import Path

import numpy as np
import yaml

from robot_lab_mujoco.unitree_policy import NativeUnitreePolicy, file_digest


def elu(x):
    return np.where(x > 0, x, np.expm1(np.minimum(x, 0)))


def sigmoid(x):
    return 1 / (1 + np.exp(-x))


class Actor:
    """The rsl_rl actor: linear layers with ELU between them."""

    def __init__(self, weights):
        layers = sorted(int(key.split('.')[1]) for key in weights if key.endswith('.weight'))
        self.layers = [(weights['actor.%d.weight' % n], weights['actor.%d.bias' % n]) for n in layers]
        self.inputs, self.outputs = self.layers[0][0].shape[1], self.layers[-1][0].shape[0]

    def __call__(self, x):
        for index, (weight, bias) in enumerate(self.layers):
            x = weight @ x + bias
            if index < len(self.layers) - 1:
                x = elu(x)
        return x


class SeriesElasticNetwork:
    """The published ANYdrive 3 actuator network, one recurrent state per joint."""

    def __init__(self, weights, joints, limits):
        self.weights, self.joints = weights, joints
        self.effort, self.stall, self.speed = (float(limits[key]) for key in
                                               ('effort_nm', 'stall_nm', 'no_load_rad_s'))
        self.layers = sum(key.startswith('lstm.weight_ih') for key in weights)
        self.hidden = weights['lstm.weight_hh_l0'].shape[1]
        self.reset()

    def reset(self):
        self.h = np.zeros((self.layers, self.joints, self.hidden))
        self.c = np.zeros_like(self.h)

    def __call__(self, error, position, velocity):
        w = self.weights
        x = np.stack([error, velocity], axis=1) * w['in_scale']
        for n in range(self.layers):
            gates = (x @ w['lstm.weight_ih_l%d' % n].T + w['lstm.bias_ih_l%d' % n]
                     + self.h[n] @ w['lstm.weight_hh_l%d' % n].T + w['lstm.bias_hh_l%d' % n])
            i, f, g, o = np.split(gates, 4, axis=1)
            self.c[n] = sigmoid(f) * self.c[n] + sigmoid(i) * np.tanh(g)
            self.h[n] = x = sigmoid(o) * np.tanh(self.c[n])
        torque = (x @ w['linear.weight'].T + w['linear.bias'])[:, 0] * w['out_scale']
        # Isaac Lab's four-quadrant DC motor limit.
        corner = self.speed * (1 + self.effort / self.stall)
        ratio = np.clip(velocity, -corner, corner) / self.speed
        return np.clip(torque, np.maximum(self.stall * (-1 - ratio), -self.effort),
                       np.minimum(self.stall * (1 - ratio), self.effort))


class TablePD:
    """PD with a constant torque limit, or one that depends on the joint angle."""

    def __init__(self, kp, kd, effort, table, table_joints):
        self.kp, self.kd, self.effort = kp, kd, effort
        self.table, self.table_joints = np.asarray(table, dtype=float), np.asarray(table_joints, dtype=int)
        if self.table.shape[1] != 2 or np.any(np.diff(self.table[:, 0]) <= 0) or np.any(self.table[:, 1] <= 0):
            raise ValueError('Invalid angle/torque table')

    def reset(self):
        pass

    def __call__(self, error, position, velocity):
        limit = self.effort.copy()
        limit[self.table_joints] = np.interp(position[self.table_joints], *self.table.T)
        return np.clip(self.kp * error - self.kd * velocity, -limit, limit)


class NativeIsaacLabPolicy(NativeUnitreePolicy):
    """Per-physics-step actuator model with decimated inference."""

    def __init__(self, model, data, manifest_path, native_path):  # noqa: D107 - see the module docstring
        import mujoco

        self.mj, self.model, self.data = mujoco, model, data
        manifest = yaml.safe_load(Path(manifest_path).read_text())
        if manifest.get('schema_version') != 1 or manifest.get('controller') != 'isaaclab':
            raise ValueError('Not an Isaac Lab native locomotion contract')
        if Path(native_path).resolve() != Path(manifest['native_model']).resolve():
            raise ValueError('Policy must use its exact native robot model')
        for resource in manifest['resources']:
            if file_digest(resource['path']) != resource['sha256']:
                raise ValueError('Changed policy resource: ' + resource['path'])
        self.config = manifest
        self.names = list(manifest['joint_names'])
        self.count = len(self.names)
        joints = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in self.names]
        actuators = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
                     for name in manifest['actuator_names']]
        if len(actuators) != self.count or min(joints + actuators) < 0:
            raise ValueError('Native policy joint/actuator is missing')
        for joint, actuator in zip(joints, actuators):
            if (model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_HINGE
                    or model.actuator_trntype[actuator] != mujoco.mjtTrn.mjTRN_JOINT
                    or model.actuator_trnid[actuator, 0] != joint
                    or not np.allclose(model.actuator_gear[actuator], [1, 0, 0, 0, 0, 0])
                    or model.actuator_gaintype[actuator] != mujoco.mjtGain.mjGAIN_FIXED
                    or model.actuator_gainprm[actuator, 0] != 1
                    or model.actuator_biastype[actuator] != mujoco.mjtBias.mjBIAS_NONE):
                raise ValueError('Policy requires unit-gear torque motors')
        self.actuators = np.array(actuators, dtype=int)
        free = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
        if not free:
            raise ValueError('Locomotion requires a native free root joint')
        self.base = int(model.jnt_bodyid[free[0]])
        self.base_q, self.base_v = int(model.jnt_qposadr[free[0]]), int(model.jnt_dofadr[free[0]])
        self.qpos = np.array([model.jnt_qposadr[j] for j in joints], dtype=int)
        self.dof = np.array([model.jnt_dofadr[j] for j in joints], dtype=int)
        self.nominal = self.vector(manifest['nominal'], 'nominal')
        self.command_limits = np.asarray(manifest['command_limits'], dtype=np.float32)
        if (self.command_limits.shape != (3,) or not np.all(np.isfinite(self.command_limits))
                or np.any(self.command_limits <= 0)):
            raise ValueError('Invalid velocity command contract')
        self.action_scale = float(manifest['action_scale'])
        self.dt, self.decimation = float(manifest['simulation_dt']), int(manifest['decimation'])
        if self.action_scale <= 0 or not 0 < self.dt <= .005 or self.decimation < 1:
            raise ValueError('Invalid native policy cadence or action scale')
        self.model.opt.timestep = self.dt
        self.timeout = float(manifest.get('command_timeout_s', .5))
        self.max_tilt = float(manifest.get('max_tilt_rad', .9))
        if not 0 < self.timeout <= 2 or not 0 < self.max_tilt < math.pi / 2:
            raise ValueError('Invalid watchdog or fall threshold')
        self.policy = Actor(dict(np.load(manifest['checkpoint'], allow_pickle=False)))
        if (self.policy.inputs, self.policy.outputs) != (12 + 3 * self.count, self.count):
            raise ValueError('Policy/contract dimensions differ')
        actuator = manifest['actuator']
        if actuator['kind'] == 'series_elastic_network':
            self.motor = SeriesElasticNetwork(dict(np.load(actuator['network'], allow_pickle=False)),
                                              self.count, actuator)
        elif actuator['kind'] == 'table_pd':
            self.motor = TablePD(self.vector(actuator['kps'], 'kp'), self.vector(actuator['kds'], 'kd'),
                                 self.vector(actuator['effort_limits'], 'effort limits'), actuator['torque_table'],
                                 [self.names.index(name) for name in actuator['table_joints']])
        else:
            raise ValueError('Unknown actuator model: ' + str(actuator['kind']))
        self.robot = manifest['robot']
        self.reset()

    def reset(self):
        super().reset()
        self.motor.reset()
        self.status = 'zero_velocity_balance'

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
        position, velocity = q[self.qpos], v[self.dof]
        self.data.ctrl[self.actuators] = self.motor(self.target - position, position, velocity)

    def observe(self, command):
        rotation = np.zeros(9)
        self.mj.mju_quat2Mat(rotation, self.data.qpos[self.base_q + 3:self.base_q + 7])
        rotation = rotation.reshape(3, 3)
        gyro = self.data.qvel[self.base_v + 3:self.base_v + 6]
        # Isaac Lab reports the velocity of the base's centre of mass.
        linear = (rotation.T @ self.data.qvel[self.base_v:self.base_v + 3]
                  + np.cross(gyro, self.model.body_ipos[self.base]))
        return np.concatenate([linear, gyro, -rotation[2], command, self.data.qpos[self.qpos] - self.nominal,
                               self.data.qvel[self.dof], self.action])

    def after_step(self):
        self.steps += 1
        if self.fault or self.steps % self.decimation:
            return
        # The actor also balances the robot, so it runs from the start, on the zero command.
        command = self.current_command()
        try:
            obs = self.observe(command)
            if not np.all(np.isfinite(obs)):
                raise ValueError('Non-finite observation')
            self.action = self.vector(self.policy(obs), 'policy action')
            self.target = self.nominal + self.action * self.action_scale
        except Exception as exc:
            self.stop('Policy inference failed: ' + str(exc))
            return
        self.status = 'policy_active' if np.any(command) else 'zero_velocity_balance'
