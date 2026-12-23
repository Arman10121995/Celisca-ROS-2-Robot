"""Directional tyre friction for MuJoCo wheels (P9, 2026-12-23).

A description can author less grip along the axle than along the rolling
direction (Husky: mu1 1.0, mu2 0.5). MuJoCo contacts carry two sliding
coefficients, but the tangent axes of a wheel's contact follow the contact
normal, not the wheel. So the step is split: after collision each wheel
contact's tangents are turned to the wheel's rolling and axle directions, its
axle coefficient is scaled, and the constraints are built again.
"""
import numpy as np


class TireFriction:
    def __init__(self, model, data, wheel_joints, axes):
        """``axes``: friction ratios about the wheel link's x, y and z (skid_steer.wheel_friction_axes)."""
        import mujoco
        if model.opt.integrator == mujoco.mjtIntegrator.mjINT_RK4:
            raise ValueError('Directional tyre friction needs a single-stage integrator, not RK4')
        self.mj, self.model, self.data = mujoco, model, data
        self.joint_of_body = np.full(model.nbody, -1)
        for name in wheel_joints:
            joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint < 0:
                raise ValueError('Wheel joint missing from the compiled model: ' + name)
            self.joint_of_body[model.jnt_bodyid[joint]] = joint
        self.joint_of_geom = self.joint_of_body[model.geom_bodyid]
        # The axle ratio, relative to the rolling direction's.
        axle = int(np.argmax(np.abs(model.jnt_axis[self.joint_of_body.max()])))
        rolling = [ratio for index, ratio in enumerate(axes) if index != axle]
        if rolling[0] != rolling[1]:
            raise ValueError('A tyre needs one friction ratio in every rolling direction')
        self.ratio = float(axes[axle])/float(rolling[0])

    def step(self):
        """mj_step, with directional friction on every contact of a wheel."""
        mj, model, data = self.mj, self.model, self.data
        mj.mj_step1(model, data)
        if self._orient():
            mj.mj_makeConstraint(model, data)
            mj.mj_projectConstraint(model, data)
            mj.mj_referenceConstraint(model, data)
        mj.mj_step2(model, data)

    def _orient(self):
        if not self.data.ncon:
            return False
        contact = self.data.contact
        pairs = contact.geom
        joints = self.joint_of_geom[pairs].max(axis=1)
        rows = np.flatnonzero((joints >= 0) & (contact.dim >= 3) & (pairs >= 0).all(axis=1))
        if not rows.size:
            return False
        normal = contact.frame[rows, :3]
        rolling = np.cross(self.data.xaxis[joints[rows]], normal)
        length = np.linalg.norm(rolling, axis=1)
        upright = length > 1e-3  # A wheel lying on its side has no rolling direction.
        rows, normal, rolling = rows[upright], normal[upright], rolling[upright]/length[upright, None]
        contact.frame[rows] = np.hstack((normal, rolling, np.cross(normal, rolling)))
        contact.friction[rows, 1] = contact.friction[rows, 0]*self.ratio
        return bool(rows.size)
