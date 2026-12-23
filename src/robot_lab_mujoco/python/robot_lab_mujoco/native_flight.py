"""Velocity-commanded flight for native MJCF multirotors.

A cascaded geometric controller (Lee, Leok and McClamroch, 2010) runs at every
physics step on the simulator's true state:

    position reference -> bounded acceleration -> thrust direction + yaw
                       -> body moments -> the model's own thrust/moment motors

The operator commands [vx, vy, vz] in the heading frame and a yaw rate. Zero
command holds position, and so does a lost publisher. Motors stay off until an
upward command, and stop again on the ground when the command is still down.

The state is the simulator's truth, not an estimate: this is an experimental
controller, not a flight certificate and not an autopilot.
"""
import math
import time
from pathlib import Path

import numpy as np
import yaml

from robot_lab_mujoco.unitree_policy import file_digest

GRAVITY = 9.81
TOUCHDOWN_S = .3      # held contact under a downward command before the motors stop


def bounded(vector, limit):
    """Shorten a vector to a length without turning it."""
    length = float(np.linalg.norm(vector))
    return vector * (limit / length) if length > limit else vector


def allocate(inverse, thrust, moment, low, high):
    """Motor controls for a thrust and body moment; saturation gives up yaw first, then tilt, never thrust."""
    controls = np.clip(inverse[:, 0] * thrust, low, high)
    for part in (inverse[:, 1:3] @ moment[:2], inverse[:, 3] * moment[2]):
        with np.errstate(divide='ignore', invalid='ignore'):
            room = np.where(part > 0, (high - controls) / part, np.where(part < 0, (low - controls) / part, np.inf))
        controls = controls + part * float(np.clip(np.min(room), 0., 1.))
    return np.clip(controls, low, high)


class NativeFlight:
    """One free body lifted by site motors, commanded in velocity."""

    accepts_vertical = True

    def __init__(self, model, data, manifest_path, native_path):
        import mujoco

        self.mj, self.model, self.data = mujoco, model, data
        manifest = yaml.safe_load(Path(manifest_path).read_text())
        if manifest.get('schema_version') != 1 or manifest.get('controller') != 'flight':
            raise ValueError('Not a native flight contract')
        if Path(native_path).resolve() != Path(manifest['native_model']).resolve():
            raise ValueError('The flight controller must use its exact native robot model')
        for resource in manifest['resources']:
            if file_digest(resource['path']) != resource['sha256']:
                raise ValueError('Changed flight resource: ' + resource['path'])
        actuators = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
                     for name in manifest['actuator_names']]
        free = [j for j in range(model.njnt) if model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
        if not free or not actuators or min(actuators) < 0:
            raise ValueError('Flight requires a native free root joint and its motors')
        self.actuators = np.array(actuators, dtype=int)
        self.body = int(model.jnt_bodyid[free[0]])
        self.base_q, self.base_v = int(model.jnt_qposadr[free[0]]), int(model.jnt_dofadr[free[0]])
        self.qpos, self.nominal = np.zeros(0, dtype=int), np.zeros(0)
        if any(model.body_rootid[b] == self.body for b in range(model.nbody) if b != self.body):
            raise ValueError('The flight controller supports a single rigid body')
        self.geoms = {g for g in range(model.ngeom) if model.geom_bodyid[g] == self.body}
        self.mass = float(model.body_mass[self.body])
        inertial = np.zeros(9)
        mujoco.mju_quat2Mat(inertial, model.body_iquat[self.body])
        inertial = inertial.reshape(3, 3)
        self.inertia = inertial @ np.diag(model.body_inertia[self.body]) @ inertial.T
        self.inverse = self.allocation()
        self.low, self.high = model.actuator_ctrlrange[self.actuators].T
        # Forward, lateral, vertical speed and yaw rate.
        self.command_limits = self.positive(manifest['command_limits'], 4, 'velocity command contract')
        self.acceleration = self.positive(manifest['acceleration_limits'], 4, 'acceleration limits')
        gains = manifest['bandwidth_rad_s']
        self.position_rate, self.tilt_rate, self.yaw_rate = self.positive(
            [gains['position'], gains['tilt'], gains['yaw']], 3, 'control bandwidth')
        self.lead = float(manifest['max_position_lead_m'])
        self.tilt = float(manifest['max_command_tilt_rad'])
        self.timeout = float(manifest.get('command_timeout_s', .5))
        self.max_tilt = float(manifest.get('max_tilt_rad', .9))
        self.dt = float(manifest['simulation_dt'])
        if (not 0 < self.timeout <= 2 or not 0 < self.tilt < self.max_tilt < math.pi / 2
                or self.lead <= 0 or not 0 < self.dt <= .01):
            raise ValueError('Invalid watchdog, tilt, lead or cadence')
        self.model.opt.timestep = self.dt
        self.robot = manifest['robot']
        self.reset()

    @staticmethod
    def positive(values, count, label):
        values = np.asarray(values, dtype=float)
        if values.shape != (count,) or not np.all(np.isfinite(values)) or np.any(values <= 0):
            raise ValueError('Invalid ' + label)
        return values

    def allocation(self):
        """Inverse of the map from motor controls to thrust along z and moments about the centre of mass."""
        model, mj, columns = self.model, self.mj, []
        for actuator in self.actuators:
            site = int(model.actuator_trnid[actuator, 0])
            if (model.actuator_trntype[actuator] != mj.mjtTrn.mjTRN_SITE
                    or model.site_bodyid[site] != self.body
                    or model.actuator_dyntype[actuator] != mj.mjtDyn.mjDYN_NONE
                    or model.actuator_gainprm[actuator, 0] != 1
                    or model.actuator_biastype[actuator] != mj.mjtBias.mjBIAS_NONE
                    or not model.actuator_ctrllimited[actuator]):
                raise ValueError('Flight requires limited direct motors on sites of the body')
            rotation = np.zeros(9)
            mj.mju_quat2Mat(rotation, model.site_quat[site])
            rotation = rotation.reshape(3, 3)
            gear = model.actuator_gear[actuator]
            force = rotation @ gear[:3]
            if not np.allclose(force[:2], 0.):
                raise ValueError('Flight requires thrust along the body z axis')
            arm = model.site_pos[site] - model.body_ipos[self.body]
            columns.append([force[2], *(np.cross(arm, force) + rotation @ gear[3:])])
        matrix = np.array(columns).T
        # Moments are far smaller numbers than thrust: judge the rank on scaled rows.
        scale = np.max(np.abs(matrix), axis=1)
        if np.any(scale <= 0) or np.linalg.matrix_rank(matrix / scale[:, None]) < 4:
            raise ValueError('The motors do not control thrust and all three moments')
        return np.linalg.pinv(matrix / scale[:, None]) / scale

    def reset(self):
        self.steps = 0
        self.command, self.ramped = np.zeros(4), np.zeros(4)
        self.clear_ramp()
        self.last_command = None
        self.fault, self.status, self.flying = '', 'landed', False
        self.contact_s = 0.
        self.reference, self.heading = np.zeros(3), 0.
        self.data.ctrl[self.actuators] = 0

    def clear_ramp(self):
        self.ramped[:] = 0
        self.planned, self.lagged, self.expected = np.zeros(3), np.zeros(2), np.zeros(2)

    def receive(self, vx, vy, yaw, vz=0., now=None):
        values = np.array([vx, vy, vz, yaw], dtype=float)
        if not np.all(np.isfinite(values)):
            self.stop('Non-finite velocity command')
            return False
        if self.fault:
            return False
        self.command = np.clip(values, -self.command_limits, self.command_limits)
        self.last_command = time.monotonic() if now is None else now
        return True

    def stop(self, reason):
        self.fault, self.status, self.flying = reason, 'safe_stop', False
        self.command[:] = 0
        self.clear_ramp()
        self.data.ctrl[self.actuators] = 0

    def current_command(self, now=None):
        """[vx, vy, vz, yaw rate]; a lost publisher means hover."""
        now = time.monotonic() if now is None else now
        if self.fault or self.last_command is None or now - self.last_command > self.timeout:
            return np.zeros(4)
        return self.command.copy()

    def touching(self):
        return any((int(c.geom1) in self.geoms) != (int(c.geom2) in self.geoms)
                   for c in self.data.contact[:self.data.ncon])

    def before_step(self):
        q, v = self.data.qpos, self.data.qvel
        quaternion = q[self.base_q + 3:self.base_q + 7]
        if (not np.all(np.isfinite(q)) or not np.all(np.isfinite(v))
                or abs(float(np.linalg.norm(quaternion)) - 1) > .01):
            self.stop('Non-finite or invalid native state')
        rotation = np.zeros(9)
        if not self.fault:
            self.mj.mju_quat2Mat(rotation, quaternion)
            if rotation[8] < math.cos(self.max_tilt):
                self.stop('Tilt threshold exceeded; reset required')
        if self.fault:
            self.data.ctrl[self.actuators] = 0
            return
        rotation = rotation.reshape(3, 3)
        position = q[self.base_q:self.base_q + 3].copy()
        velocity = v[self.base_v:self.base_v + 3].copy()
        rates = v[self.base_v + 3:self.base_v + 6].copy()
        command = self.current_command()
        if not self.flying:
            if command[2] <= 0:
                self.data.ctrl[self.actuators] = 0
                self.status = 'landed'
                return
            self.flying, self.contact_s = True, 0.
            self.clear_ramp()
            self.reference, self.heading = position.copy(), math.atan2(rotation[1, 0], rotation[0, 0])
        self.contact_s = self.contact_s + self.dt if command[2] < 0 and self.touching() else 0.
        if self.contact_s >= TOUCHDOWN_S:
            self.flying, self.status = False, 'landed'
            self.clear_ramp()
            self.data.ctrl[self.actuators] = 0
            return
        thrust, moment = self.control(command, rotation, position, velocity, rates)
        self.data.ctrl[self.actuators] = allocate(self.inverse, thrust, moment, self.low, self.high)
        self.status = 'flying' if np.any(command) else 'hovering'

    def control(self, command, rotation, position, velocity, rates):
        """Thrust along body z and body moments that follow the ramped command."""
        step = self.acceleration * self.dt
        change = np.clip(command - self.ramped, -step, step)
        self.ramped += change
        self.heading += self.ramped[3] * self.dt
        cos, sin = math.cos(self.heading), math.sin(self.heading)
        planned = np.array([cos * self.ramped[0] - sin * self.ramped[1],
                            sin * self.ramped[0] + cos * self.ramped[1], self.ramped[2]])
        feed, self.planned = (planned - self.planned) / self.dt, planned
        # The vehicle tilts before it accelerates: expect the horizontal velocity
        # after the tilt loop's own lag, or every stop overshoots.
        self.lagged += (planned[:2] - self.lagged) * self.tilt_rate * self.dt
        self.expected += (self.lagged - self.expected) * self.tilt_rate * self.dt
        wanted = np.array([*self.expected, planned[2]])
        # A blocked vehicle must not wind the reference away from itself.
        self.reference = position + bounded(self.reference + wanted * self.dt - position, self.lead)
        rate = self.position_rate
        acceleration = feed + rate**2 * (self.reference - position) + 2 * rate * (wanted - velocity)
        acceleration[2] = np.clip(acceleration[2], -.5 * GRAVITY, .5 * GRAVITY)
        lift = GRAVITY + acceleration[2]
        acceleration[:2] = bounded(acceleration[:2], lift * math.tan(self.tilt))
        force = np.array([acceleration[0], acceleration[1], lift])
        up = force / np.linalg.norm(force)
        side = np.cross(up, [cos, sin, 0.])
        side /= np.linalg.norm(side)
        target = np.column_stack([np.cross(side, up), side, up])
        error = .5 * (target.T @ rotation - rotation.T @ target)
        error = np.array([error[2, 1], error[0, 2], error[1, 0]])
        turning = rotation.T @ np.array([0., 0., self.ramped[3]])
        bandwidth = np.array([self.tilt_rate, self.tilt_rate, self.yaw_rate])
        angular = -bandwidth**2 * error - 2 * bandwidth * (rates - turning)
        angular += rotation.T @ np.array([0., 0., change[3] / self.dt])
        moment = self.inertia @ angular + np.cross(rates, self.inertia @ rates)
        return self.mass * max(0., float(force @ rotation[:, 2])), moment

    def after_step(self):
        self.steps += 1

    def state(self):
        command = self.current_command()
        return dict(robot=self.robot, status=self.status, fault=self.fault, sim_time=float(self.data.time),
                    root_pose_truth=self.data.qpos[self.base_q:self.base_q + 7].tolist(),
                    command=[float(command[0]), float(command[1]), float(command[3])],
                    vertical_command=float(command[2]), position_reference=self.reference.tolist(),
                    motor_controls=self.data.ctrl[self.actuators].tolist(), physics_steps=self.steps,
                    qualification='experimental velocity flight on simulator truth; no estimator, wind or '
                                  'mission claim')
