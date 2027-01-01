"""A walking policy's per-joint PD targets, applied in Bullet at every physics step.

The config and the messages are those of robot_lab_mujoco/joint_pd.py. Bullet's
own position motor is a velocity constraint without physical gains, so the law
the policy was trained with goes in as joint torques::

    tau = (kp (q* - q - dt dq) + kd (dq* - dq)) / (1 + dt (kd + dt kp) / I)

clipped to the torque limits. I is the inertia the joint moves in the default
pose. This is the PD law evaluated at the end of the step, as MuJoCo's
implicitfast integrator does; the plain law is unstable on light legs at the
trained 200 Hz. Wheels track a velocity: their kp is not used.

The policies were trained at a friction near 1. Bullet multiplies the two
surfaces' values and gives both 0.5 unless declared otherwise, so grip() sets
the robot and the undeclared fixed surfaces to 1.
"""
import json

import numpy as np

from robot_lab_mujoco.joint_pd import JointPDCommand


_BULLET_DEFAULT_FRICTION = 0.5
_POLICY_TOPIC = '/legged_policy/joint_targets'


def is_policy_config(text):
    """Settled gaits send the same kind of config for their own plant (gait_plant.py)."""
    return bool(text) and json.loads(text).get('topic') == _POLICY_TOPIC


def fixed_bodies(sdk, robot):
    """The world: every body without mass or joints, except the robot."""
    bodies = [sdk.getBodyUniqueId(index) for index in range(sdk.getNumBodies())]
    return [body for body in bodies if body != robot and sdk.getNumJoints(body) == 0
            and sdk.getDynamicsInfo(body, -1)[0] == 0]


class JointPDPlant:
    def __init__(self, sdk, robot, config, dt):
        self.p, self.robot, self.dt = sdk, robot, dt
        self.command = JointPDCommand(config)
        joints = {sdk.getJointInfo(robot, index)[1].decode(): index for index in range(sdk.getNumJoints(robot))}
        missing = [name for name in self.command.names if name not in joints]
        if missing:
            raise ValueError('PD joints missing from the model: ' + ', '.join(missing))
        self.indices = [joints[name] for name in self.command.names]
        self.position = np.array([mode == 'position' for mode in self.command.mode])
        sdk.setJointMotorControlArray(robot, self.indices, sdk.VELOCITY_CONTROL,
                                      forces=[0.]*len(self.indices))
        self.seed()
        self.inertia = self._joint_inertia()

    def _joint_inertia(self):
        p = self.p
        movable = [i for i in range(p.getNumJoints(self.robot))
                   if p.getJointInfo(self.robot, i)[2] in (p.JOINT_REVOLUTE, p.JOINT_PRISMATIC)]
        matrix = np.asarray(p.calculateMassMatrix(
            self.robot, [p.getJointState(self.robot, i)[0] for i in movable]))
        inverse = np.diag(np.linalg.inv(matrix))[len(matrix)-len(movable):]
        return 1./np.array([inverse[movable.index(i)] for i in self.indices])

    def seed(self):
        """Spawn and reset only: the default pose, with no command."""
        self.command.clear()
        for index, value in zip(self.indices, self.command.default):
            self.p.resetJointState(self.robot, index, float(value), 0.)

    def grip(self, bodies):
        """Friction 1 between the robot and the surfaces that declare none of their own."""
        for link in range(-1, self.p.getNumJoints(self.robot)):
            self.p.changeDynamics(self.robot, link, lateralFriction=1.)
        for body in bodies:
            if abs(self.p.getDynamicsInfo(body, -1)[1]-_BULLET_DEFAULT_FRICTION) < 1e-6:
                self.p.changeDynamics(body, -1, lateralFriction=1.)

    def land(self, bodies, gap=.002, reach=1.):
        """Lower the robot until its lowest foot is gap above the world.

        The spawner placed it with straight legs; the default pose bends them.
        Each step is the distance to the closest surface, so it stops in front of
        a slope instead of in it. Returns how far it went.
        """
        p = self.p
        position, orientation = p.getBasePositionAndOrientation(self.robot)
        height = position[2]
        for _ in range(100):
            distance = min((point[8] for body in bodies
                            for point in p.getClosestPoints(self.robot, body, reach)), default=None)
            if distance is None or distance <= 2*gap or position[2]-height > reach:
                break
            height -= distance-gap
            p.resetBasePositionAndOrientation(self.robot, [*position[:2], height], orientation)
        return position[2]-height

    def step(self, now):
        """Before stepSimulation: this step's torques."""
        command, dt = self.command, self.dt
        target = command.command(now)
        stale = command.stale(now) and command.stale_mode != 'hold'
        kp, kd = (command.kp, command.kd) if stale else command.gains
        kp = np.where(self.position, kp, 0.)
        q, dq = np.array([s[:2] for s in self.p.getJointStates(self.robot, self.indices)]).T
        torque = kp*(target-q-dt*dq)+kd*(np.where(self.position, 0., target)-dq)
        torque = np.clip(torque/(1+dt*(kd+dt*kp)/self.inertia), -command.limits, command.limits)
        self.p.setJointMotorControlArray(self.robot, self.indices, self.p.TORQUE_CONTROL,
                                         forces=torque.tolist())
        return torque
