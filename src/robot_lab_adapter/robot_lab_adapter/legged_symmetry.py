"""Left/right mirror of a training environment's observations and actions.

The map comes from the model: with every joint at zero, a joint's partner is
the one whose anchor and axis are its own reflected in the robot's xz plane.
No joint names are needed, and a robot that is not symmetric is refused.
``legged_train --mirror-samples`` and ``--mirror-loss`` use it, as rsl_rl's
symmetry options do (Mittal et al. 2024, arXiv 2403.04359).
"""
import numpy as np

from .legged_policy import height_scan_points

ANCHOR_TOLERANCE_M = 0.01
AXIS_TOLERANCE = 0.01


def mirror_joints(env):
    """(partner, sign): joint i of the mirrored robot is at sign[i] * q[partner[i]]."""
    mujoco, model = env.mujoco, env.model
    data = mujoco.MjData(model)
    data.qpos[:] = model.qpos0
    data.qpos[0:7] = 0, 0, 0, 1, 0, 0, 0
    data.qpos[env.qpos_index] = 0.0
    mujoco.mj_forward(model, data)
    joints = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in env.names]
    anchors, axes = data.xanchor[joints], data.xaxis[joints]
    count = len(joints)
    partner, sign = np.zeros(count, dtype=np.int64), np.zeros(count)
    for i in range(count):
        # An axis is a pseudovector: its reflection keeps y and reverses x and z.
        turned = axes @ (axes[i] * [-1.0, 1.0, -1.0])
        offset = anchors - anchors[i] * [1.0, -1.0, 1.0]
        distance = np.linalg.norm(offset, axis=1)
        distance[np.abs(turned) < 1.0 - AXIS_TOLERANCE] = np.inf
        partner[i] = j = int(np.argmin(distance))
        # Where along its own axis a hinge is anchored does not matter.
        across = np.linalg.norm(offset[j] - axes[j] * (offset[j] @ axes[j]))
        if not np.isfinite(distance[j]) or across > ANCHOR_TOLERANCE_M:
            raise ValueError('%s has no mirrored joint: %s is not left/right symmetric' % (env.names[i], env.robot))
        sign[i] = np.sign(turned[partner[i]])
    if not np.array_equal(partner[partner], np.arange(count)):
        raise ValueError('the mirrored joints of %s do not pair up' % env.robot)
    c = env.contract
    for name in ('action_scale', 'rl_kp', 'rl_kd', 'torque_limits'):
        values = np.asarray(getattr(c, name), dtype=float)
        if not np.allclose(values, values[partner], rtol=1e-3):
            raise ValueError('%s of %s differs between left and right' % (name, env.robot))
    pose = np.where(env.wheels, 0.0, c.default_dof_pos)
    if not np.allclose(pose, sign * pose[partner], atol=1e-3):
        raise ValueError('the default pose of %s is not left/right symmetric' % env.robot)
    return partner, sign


def mirror_map(env):
    """(obs_index, obs_sign, action_index, action_sign): mirrored x is sign * x[..., index]."""
    partner, sign = mirror_joints(env)
    count = len(partner)
    index = [np.arange(9)] + [9 + k * count + partner for k in range(3)]
    # Angular velocity is a pseudovector, gravity a vector; then vx, vy and the yaw rate.
    signs = [np.array([-1.0, 1.0, -1.0, 1.0, -1.0, 1.0, 1.0, -1.0, -1.0]), sign, sign, sign]
    width = 9 + 3 * count
    if env.height_scan:
        points = height_scan_points()
        reflected = np.linalg.norm(points[:, None] * [1.0, -1.0] - points[None], axis=2)
        index.append(width + np.argmin(reflected, axis=1))
        signs.append(np.ones(len(points)))
        width += len(points)
    if env.task.gait_hz:
        index.append(width + np.array([1, 0, 3, 2]))     # cos, cos, sin, sin of the two feet
        signs.append(np.ones(4))
        width += 4
    if width != env.frame_dim:
        raise ValueError('the mirror covers %d of %d observations' % (width, env.frame_dim))
    index = (np.concatenate(index) + width * np.arange(env.history)[:, None]).ravel()
    return index, np.tile(np.concatenate(signs), env.history), partner, sign
