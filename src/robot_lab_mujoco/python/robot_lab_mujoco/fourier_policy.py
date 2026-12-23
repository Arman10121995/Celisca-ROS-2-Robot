"""Native, model-matched Fourier N1 locomotion from the vendor's Wiki-GRx-Mujoco.

The policy is the vendor's exported actor, run on the vendor's MuJoCo model.
The observation, PD law, clipping and cadence follow its MuJoCo script
(src/wiki_grx_mujoco/scripts/mjsim.py):

    frame = [vx, vy, s wyaw, s gyro, gravity_body, q - q0, 0.1 dq, previous action]
    q* = q0 + action,  tau = kp (q* - q) - kd dq,  clipped to the torque limits

The actor sees the last frames, oldest first, starting from zeros. It moves the
legs and the waist; the same PD law holds the arms at zero. This is an
experimental controller, not a walking certificate.
"""
import math
from pathlib import Path

import numpy as np
import yaml

from robot_lab_mujoco.unitree_policy import NativeUnitreePolicy, file_digest, projected_gravity


class NativeFourierPolicy(NativeUnitreePolicy):
    """Per-physics-step PD on every joint with decimated TorchScript inference for the first ones."""

    def __init__(self, model, data, manifest_path, native_path):  # noqa: D107 - see the module docstring
        import mujoco
        import torch

        self.mj, self.model, self.data = mujoco, model, data
        manifest = yaml.safe_load(Path(manifest_path).read_text())
        if manifest.get('schema_version') != 1 or manifest.get('controller') != 'fourier':
            raise ValueError('Not a Fourier native locomotion contract')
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
                    or not np.allclose(model.actuator_gear[actuator], [1, 0, 0, 0, 0, 0])
                    or model.actuator_gaintype[actuator] != mujoco.mjtGain.mjGAIN_FIXED
                    or model.actuator_gainprm[actuator, 0] != 1
                    or model.actuator_biastype[actuator] != mujoco.mjtBias.mjBIAS_NONE):
                raise ValueError('Policy requires the original unit-gear torque motors')
        self.actuators = np.array(actuators, dtype=int)
        free = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
        if not free:
            raise ValueError('Locomotion requires a native free root joint')
        self.base_q, self.base_v = int(model.jnt_qposadr[free[0]]), int(model.jnt_dofadr[free[0]])
        self.qpos = np.array([model.jnt_qposadr[j] for j in joints], dtype=int)
        self.dof = np.array([model.jnt_dofadr[j] for j in joints], dtype=int)
        self.nominal = self.vector(manifest['nominal'], 'nominal')
        self.kp, self.kd = self.vector(manifest['kps'], 'kp'), self.vector(manifest['kds'], 'kd')
        self.effort_limits = self.vector(manifest['effort_limits'], 'effort limits')
        if np.any(self.kp <= 0) or np.any(self.kd < 0) or np.any(self.effort_limits <= 0):
            raise ValueError('Invalid gains or effort envelope')
        self.action_low, self.action_high = (np.asarray(manifest[key], dtype=np.float32)
                                             for key in ('action_low', 'action_high'))
        self.moved = self.action_low.size
        if (not 0 < self.moved <= self.count or self.action_high.shape != self.action_low.shape
                or not np.all(self.action_low < self.action_high)):
            raise ValueError('Invalid policy action bounds')
        self.frames = int(manifest['history'])
        self.frame_size = 9 + 3 * self.moved
        self.ang_vel_scale, self.dof_vel_scale = float(manifest['ang_vel_scale']), float(manifest['dof_vel_scale'])
        self.clip = float(manifest['clip_observations'])
        self.command_limits = np.asarray(manifest['command_limits'], dtype=np.float32)
        if (self.command_limits.shape != (3,) or not np.all(np.isfinite(self.command_limits))
                or np.any(self.command_limits <= 0)):
            raise ValueError('Invalid velocity command contract')
        self.dt, self.decimation = float(manifest['simulation_dt']), int(manifest['decimation'])
        if not 0 < self.dt <= .01 or self.decimation < 1 or self.frames < 1:
            raise ValueError('Invalid native policy cadence or history')
        self.model.opt.timestep = self.dt
        self.timeout = float(manifest.get('command_timeout_s', .5))
        self.max_tilt = float(manifest.get('max_tilt_rad', .9))
        if not 0 < self.timeout <= 2 or not 0 < self.max_tilt < math.pi / 2:
            raise ValueError('Invalid watchdog or fall threshold')
        self.orientation, self.gyro = (model.sensor(name).id for name in ('orientation', 'angular-velocity'))
        torch.set_num_threads(1)
        self.torch = torch
        self.policy = torch.jit.load(manifest['checkpoint'], map_location='cpu').eval()
        self.robot = manifest['robot']
        self.reset()

    def reset(self):
        super().reset()
        self.action = np.zeros(self.moved, dtype=np.float32)
        self.history = np.zeros((self.frames, self.frame_size), dtype=np.float32)
        self.status = 'zero_velocity_balance'

    def _sensor(self, sensor):
        start, size = int(self.model.sensor_adr[sensor]), int(self.model.sensor_dim[sensor])
        return self.data.sensordata[start:start + size]

    def observe(self, command):
        """One observation frame."""
        n = self.moved
        frame = np.concatenate([
            command[:2], [command[2] * self.ang_vel_scale], self._sensor(self.gyro) * self.ang_vel_scale,
            projected_gravity(self._sensor(self.orientation)), self.data.qpos[self.qpos[:n]] - self.nominal[:n],
            self.data.qvel[self.dof[:n]] * self.dof_vel_scale, self.action])
        return np.clip(frame, -self.clip, self.clip).astype(np.float32)

    def after_step(self):
        self.steps += 1
        if self.fault or self.steps % self.decimation:
            return
        # The actor also balances the robot, so it runs from the start, on the zero command.
        command = self.current_command()
        try:
            frame = self.observe(command)
            if not np.all(np.isfinite(frame)):
                raise ValueError('Non-finite observation')
            self.history = np.concatenate([self.history[1:], frame[None]])
            with self.torch.inference_mode():
                output = self.policy(self.torch.from_numpy(self.history.reshape(1, -1)))
            action = output.cpu().numpy().reshape(-1)
            if action.shape != (self.moved,) or not np.all(np.isfinite(action)):
                raise ValueError('Invalid policy action vector')
            self.action = np.clip(action, self.action_low, self.action_high).astype(np.float32)
            self.target = self.nominal.copy()
            self.target[:self.moved] += self.action
            self.status = 'policy_active' if np.any(command) else 'zero_velocity_balance'
        except Exception as exc:
            self.stop('Policy inference failed: ' + str(exc))
