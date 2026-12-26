"""Native locomotion of ToddlerBot with its published walking policy (R3.6).

The checkpoint comes from the ToddlerBot project's public folder, the control
step from the project's source (policies/walk.py, locomotion/mjx_env.py and
sim/motor_control.py). It differs from the other 50 Hz actors in four ways:

- The policy moves the twelve leg motors; neck, waist and arms hold the
  keyframe.
- An action takes effect one control period after its observation, and the
  observation contains the action in effect.
- The actor sees the last fifteen frames, the newest one first.
- The Dynamixel servos are modelled as torques: a proportional controller whose
  gain triples while the motor is driven back, a speed-dependent torque limit
  and a separate braking limit.

The 2XM is walked by the policy of the 2XC, its sibling with the same links and
other hip servos. A joint whose axis points the other way on the 2XM has the
joint sign -1, which mirrors its observation and its action.

The orientation observation is the torso quaternion relative to the heading at
the start. The training mixes neither walking and turning nor the two walking
speeds with a turn, so the policy follows either a velocity or a yaw rate.
This is an experimental controller, not a walking certificate.
"""
import math

import numpy as np

from robot_lab_mujoco.playground_policy import STANDING, NativePlaygroundPolicy

LAYOUT = ('phase', 'command', 'motor_pos', 'motor_vel', 'action', 'gyro', 'orientation')
MOTOR = ('kp', 'kd', 'tau_max', 'speed_max', 'tau_at_speed_max', 'speed_at_tau_max', 'tau_brake_max')


def servo_torque(motor, back_drive, position, velocity, acceleration, target):
    """The project's Dynamixel model; back_drive multiplies kp while the motor is driven away from its target."""
    error, speed = target - position, np.abs(velocity)
    kp = np.where(acceleration * error < 0, motor['kp'] * back_drive, motor['kp'])
    torque = kp * error - motor['kd'] * velocity
    slope = (motor['tau_at_speed_max'] - motor['tau_max']) / (motor['speed_max'] - motor['speed_at_tau_max'])
    drive = np.where(speed <= motor['speed_at_tau_max'], motor['tau_max'],
                     motor['tau_max'] + slope * (speed - motor['speed_at_tau_max']))
    brake = motor['tau_brake_max']
    forward = velocity > 0
    # Above its rated speed the servo protects itself and brakes.
    return np.where((speed > motor['speed_max']) & (velocity * target > 0), np.where(forward, -brake, brake),
                    np.where(forward, np.clip(torque, -brake, drive), np.clip(torque, -drive, brake)))


def relative_orientation(quaternion, heading):
    """Quaternion (wxyz, w >= 0) with the start heading removed."""
    w, x, y, z = quaternion
    c, s = math.cos(heading / 2), -math.sin(heading / 2)
    turned = np.array([c * w - s * z, c * x - s * y, c * y + s * x, c * z + s * w])
    return -turned if turned[0] < 0 else turned


def heading_of(quaternion):
    w, x, y, z = quaternion
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class NativeToddlerBotPolicy(NativePlaygroundPolicy):
    """Leg policy at 50 Hz over the servo model at every physics step."""

    controller = 'toddlerbot'
    terms_known = LAYOUT
    output = 'action'
    actuation = 'torque'

    def original_actuator(self, actuator):
        return (self.model.actuator_biastype[actuator] == self.mj.mjtBias.mjBIAS_NONE
                and self.model.actuator_gainprm[actuator, 0] == 1
                and np.allclose(self.model.actuator_gear[actuator], [1, 0, 0, 0, 0, 0]))

    def find_sensors(self, manifest):
        """The state comes from the free joint; the servo model and the action's joints are read here."""
        self.motor = {key: self.vector(manifest['motors'][key], key) for key in MOTOR}
        self.back_drive = float(manifest['back_drive_ratio'])
        if any(np.any(values < 0) for values in self.motor.values()) or self.back_drive < 1:
            raise ValueError('Invalid servo model')
        self.policy_joints = np.array([self.names.index(name) for name in manifest['policy_joints']])
        self.signs = self.vector(manifest.get('joint_signs', [1.] * self.count), 'joint_signs')
        if np.any(np.abs(self.signs) != 1):
            raise ValueError('A joint sign is 1 or -1')
        joints = self.model.actuator_trnid[self.actuators, 0]
        self.ranges = self.model.jnt_range[joints].copy()
        self.gait_period = float(manifest['gait']['period_s'])
        self.frames = int(manifest['frame_stack'])
        if self.gait_period <= 0 or self.frames < 1:
            raise ValueError('Invalid gait clock or frame stack')

    def reset(self):
        super().reset()
        self.action = np.zeros(len(self.policy_joints), dtype=np.float32)   # the action in effect
        self.next_action = self.action.copy()
        self.periods, self.heading, self.history = 0, None, None

    def release(self):
        self.data.ctrl[self.actuators] = 0

    def before_step(self):
        super().before_step()
        if not self.fault:
            self.data.ctrl[self.actuators] = servo_torque(
                self.motor, self.back_drive, self.data.qpos[self.qpos], self.data.qvel[self.dof],
                self.data.qacc[self.dof], self.target)

    def observe(self, command):
        """The stacked observation, newest frame first."""
        quaternion = self.data.qpos[self.base_q + 3:self.base_q + 7]
        heading = heading_of(quaternion) if self.heading is None else self.heading
        phase = 2 * math.pi * self.periods * self.dt * self.decimation / self.gait_period
        terms = dict(phase=[math.sin(phase), math.cos(phase)], command=command,
                     motor_pos=(self.data.qpos[self.qpos] - self.nominal) * self.signs * self.observed,
                     motor_vel=self.data.qvel[self.dof] * self.signs * float(self.config['velocity_scale']),
                     action=self.action, gyro=self.data.qvel[self.base_v + 3:self.base_v + 6],
                     orientation=relative_orientation(quaternion, heading))
        frame = np.concatenate([terms[name] for name in self.terms]).astype(np.float32)
        history = np.zeros(frame.size * self.frames, dtype=np.float32) if self.history is None else self.history
        return np.concatenate([frame, history[:-frame.size]]) if self.frames > 1 else frame

    def after_step(self):
        self.steps += 1
        if self.fault or self.steps % self.decimation:
            return
        command = self.current_command()
        if self.heading is None:
            self.heading = heading_of(self.data.qpos[self.base_q + 3:self.base_q + 7])
        try:
            obs = self.observe(command)
            if not np.all(np.isfinite(obs)):
                raise ValueError('Non-finite observation')
            output = self.policy.run([self.output], {'obs': obs[None]})[0].reshape(-1)
            if output.shape != self.action.shape or not np.all(np.isfinite(output)):
                raise ValueError('Invalid policy action vector')
        except Exception as exc:
            self.stop('Policy inference failed: ' + str(exc))
            return
        self.history = obs
        self.action, self.next_action = self.next_action, output.astype(np.float32)
        target = self.nominal.copy()
        target[self.policy_joints] += self.action_scale * self.signs[self.policy_joints] * self.action
        self.target = np.clip(target, self.ranges[:, 0], self.ranges[:, 1])
        self.periods += 1
        self.status = 'policy_active' if np.linalg.norm(command) >= STANDING else 'zero_velocity_balance'
