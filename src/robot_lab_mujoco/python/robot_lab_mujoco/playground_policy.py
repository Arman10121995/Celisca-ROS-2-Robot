"""Native, model-matched joystick locomotion from MuJoCo Playground (R3.6).

The policies are the ONNX actors MuJoCo Playground publishes with its MuJoCo
sim-to-sim scripts (experimental/sim2sim/play_*_joystick.py), run on the MJCF
they were trained on. One contract describes every robot, because the scripts
differ only in the order of the observation terms, the gait clock, the action
scale and the joints they mask:

    q* = q0 + action_scale * action,  every 20 ms, to the model's own position
    actuators; q0 is the training keyframe

The model's actuators carry the trained gains and torque limits, so this class
commands joint targets, not torques. Observations are read after the physics
step, as in the training environments.

The policies observe the simulator's true base linear velocity, which a real
robot has to estimate. This is an experimental controller, not a walking
certificate.
"""
import math
from pathlib import Path

import numpy as np
import yaml

from robot_lab_mujoco.unitree_policy import NativeUnitreePolicy, file_digest

TERMS = ('linvel', 'gyro', 'gravity', 'command', 'joint_pos', 'joint_vel', 'action', 'phase')
STANDING = .01    # |command| below which the scripts treat the robot as standing


def advance_phase(phase, frequency, period):
    """The scripts' two-leg gait clock, wrapped to (-pi, pi]."""
    return np.fmod(phase + 2 * np.pi * frequency * period + np.pi, 2 * np.pi) - np.pi


def gait_frequency(gait, speed):
    """Constant for most robots; Apollo's rises with the commanded speed."""
    rise = float(gait.get('speed_hz', 0.))
    return float(gait['base_hz']) + (rise * min(speed, gait['speed_max']) / gait['speed_max'] if rise else 0.)


def observed_phase(gait, phase, speed):
    """cos and sin of the clock; robots trained to stand still see pi on both legs at zero command."""
    if gait.get('stands_at_zero_command') and speed < STANDING:
        phase = np.full(2, np.pi)
    return np.concatenate([np.cos(phase), np.sin(phase)])


class NativePlaygroundPolicy(NativeUnitreePolicy):
    """Decimated ONNX inference commanding the source model's position actuators."""

    controller = 'playground'      # the contract's key
    terms_known = TERMS
    output = 'continuous_actions'  # the actor's ONNX output
    actuation = 'position'

    def __init__(self, model, data, manifest_path, native_path):  # noqa: D107 - see the module docstring
        import mujoco
        import onnxruntime

        self.mj, self.model, self.data = mujoco, model, data
        manifest = yaml.safe_load(Path(manifest_path).read_text())
        if manifest.get('schema_version') != 1 or manifest.get('controller') != self.controller:
            raise ValueError('Not a %s native locomotion contract' % self.controller)
        if Path(native_path).resolve() != Path(manifest['native_model']).resolve():
            raise ValueError('Policy must use its exact upstream native robot model')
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
                    or model.actuator_gaintype[actuator] != mujoco.mjtGain.mjGAIN_FIXED
                    or not self.original_actuator(actuator)):
                raise ValueError('Policy requires the original %s actuators' % self.actuation)
        self.actuators = np.array(actuators, dtype=int)
        free = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
        if not free:
            raise ValueError('Locomotion requires a native free root joint')
        self.base_q, self.base_v = int(model.jnt_qposadr[free[0]]), int(model.jnt_dofadr[free[0]])
        self.qpos = np.array([model.jnt_qposadr[j] for j in joints], dtype=int)
        self.dof = np.array([model.jnt_dofadr[j] for j in joints], dtype=int)
        self.nominal = self.vector(manifest['nominal'], 'nominal')
        self.observed = np.array([name not in manifest.get('masked_joints', []) for name in self.names])
        self.terms = list(manifest['observation'])
        if len(set(self.terms)) != len(self.terms) or not set(self.terms) <= set(self.terms_known):
            raise ValueError('Unsupported %s observation layout' % self.controller)
        self.gait = manifest.get('gait')
        if ('phase' in self.terms) != bool(self.gait):
            raise ValueError('The gait clock and the phase observation belong together')
        self.command_limits = np.asarray(manifest['command_limits'], dtype=np.float32)
        if (self.command_limits.shape != (3,) or not np.all(np.isfinite(self.command_limits))
                or np.any(self.command_limits <= 0)):
            raise ValueError('Invalid velocity command contract')
        self.action_scale = np.asarray(manifest['action_scale'], dtype=float)    # one, or one per joint
        self.dt = float(manifest['simulation_dt'])
        self.decimation = int(round(manifest['control_dt'] / self.dt))
        if (self.action_scale.shape not in ((), (self.count,)) or np.any(self.action_scale < 0)
                or not np.any(self.action_scale > 0) or not 0 < self.dt < .01 or self.decimation < 1
                or not math.isclose(self.decimation * self.dt, manifest['control_dt'])):
            raise ValueError('Invalid native policy cadence or action scale')
        self.model.opt.timestep = self.dt
        self.timeout = float(manifest.get('command_timeout_s', .5))
        self.max_tilt = float(manifest.get('max_tilt_rad', .9))
        if not 0 < self.timeout <= 2 or not 0 < self.max_tilt < math.pi / 2:
            raise ValueError('Invalid watchdog or fall threshold')
        self.find_sensors(manifest)
        options = onnxruntime.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        self.policy = onnxruntime.InferenceSession(manifest['checkpoint'], options,
                                                   providers=['CPUExecutionProvider'])
        self.robot = manifest['robot']
        self.reset()
        width = self.policy.get_inputs()[0].shape[-1]
        if self.observe(np.zeros(3)).size != width:
            raise ValueError('The policy expects %s observations, the contract gives %d'
                             % (width, self.observe(np.zeros(3)).size))

    def original_actuator(self, actuator):
        gain, bias = self.model.actuator_gainprm[actuator, 0], self.model.actuator_biasprm[actuator, 1]
        return (self.model.actuator_biastype[actuator] == self.mj.mjtBias.mjBIAS_AFFINE
                and gain > 0 and bias == -gain)

    def find_sensors(self, manifest):
        sensors = manifest['sensors']
        self.linvel, self.gyro = (self.model.sensor(sensors[key]).id for key in ('linvel', 'gyro'))
        self.imu = self.model.site(sensors['imu_site']).id

    def reset(self):
        super().reset()
        self.phase = np.array([0., np.pi])
        self.status = 'zero_velocity_balance'

    def stop(self, reason):
        self.fault = reason
        self.command[:] = 0
        self.release()
        self.status = 'safe_stop'

    def release(self):
        """Position actuators cannot be switched off: following the measured joints leaves only their damping."""
        measured = self.data.qpos[self.qpos]
        self.data.ctrl[self.actuators] = np.where(np.isfinite(measured), measured, self.nominal)

    def before_step(self):
        q, v = self.data.qpos, self.data.qvel
        quaternion = q[self.base_q + 3:self.base_q + 7]
        if (not np.all(np.isfinite(q)) or not np.all(np.isfinite(v))
                or abs(float(np.linalg.norm(quaternion)) - 1) > .01):
            self.stop('Non-finite or invalid native state')
        elif 1 - 2 * (quaternion[1]**2 + quaternion[2]**2) < math.cos(self.max_tilt):
            self.stop('Fall threshold exceeded; reset required')
        if self.fault:
            self.release()
        else:
            self.data.ctrl[self.actuators] = self.target

    def _sensor(self, sensor):
        start, size = int(self.model.sensor_adr[sensor]), int(self.model.sensor_dim[sensor])
        return self.data.sensordata[start:start + size]

    def observe(self, command):
        rotation = self.data.site_xmat[self.imu].reshape(3, 3)
        terms = dict(linvel=self._sensor(self.linvel), gyro=self._sensor(self.gyro),
                     gravity=rotation.T @ np.array([0., 0., -1.]), command=command,
                     joint_pos=(self.data.qpos[self.qpos] - self.nominal) * self.observed,
                     joint_vel=self.data.qvel[self.dof] * self.observed, action=self.action)
        if self.gait:
            terms['phase'] = observed_phase(self.gait, self.phase, float(np.linalg.norm(command)))
        return np.concatenate([terms[name] for name in self.terms]).astype(np.float32)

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
            output = self.policy.run([self.output], {'obs': obs[None]})[0]
            self.action = self.vector(output.reshape(-1), 'policy action')
            self.target = self.nominal + self.action * self.action_scale
        except Exception as exc:
            self.stop('Policy inference failed: ' + str(exc))
            return
        speed = float(np.linalg.norm(command))
        if self.gait:
            self.phase = advance_phase(self.phase, gait_frequency(self.gait, speed), self.dt * self.decimation)
        self.status = 'policy_active' if speed >= STANDING else 'zero_velocity_balance'
