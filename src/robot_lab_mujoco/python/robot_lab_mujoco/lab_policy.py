"""Native locomotion with a policy from the lab's own trainer (R3.6/R12).

``legged-train`` trains robots that only exist as a Menagerie MJCF on that
model with in-step PD actuators (robot_lab_adapter.legged_native). The
provisioner installs the same plant, and this class repeats the trainer's
control step on it:

    q* = q0 + action_scale * action,  every control period

The observation is the trainer's: body angular velocity, gravity direction,
command, joint angles, joint velocities and the previous action, each with the
scale of the contract, and for a biped the gait clock. The true base velocity
is not an input. This is an experimental controller, not a walking certificate.
"""
import numpy as np

from robot_lab_mujoco.playground_policy import NativePlaygroundPolicy, observed_phase

LAYOUT = ('ang_vel', 'gravity_vec', 'commands', 'dof_pos', 'dof_vel', 'actions')


class NativeLabPolicy(NativePlaygroundPolicy):
    """The shared 50 Hz loop with the trainer's observation layout and scales."""

    controller = 'lab'
    terms_known = LAYOUT + ('phase',)
    output = 'actions'

    def observe(self, command):
        rotation = self.data.site_xmat[self.imu].reshape(3, 3)
        terms = dict(ang_vel=self._sensor(self.gyro), gravity_vec=rotation.T @ np.array([0., 0., -1.]),
                     commands=np.asarray(command), dof_pos=self.data.qpos[self.qpos] - self.nominal,
                     dof_vel=self.data.qvel[self.dof], actions=self.action)
        if self.gait:
            terms['phase'] = observed_phase(self.gait, self.phase, float(np.linalg.norm(command)))
        scales = self.config['observation_scales']
        return np.concatenate([terms[name] * np.asarray(scales.get(name, 1.)) for name in self.terms]).astype(np.float32)
