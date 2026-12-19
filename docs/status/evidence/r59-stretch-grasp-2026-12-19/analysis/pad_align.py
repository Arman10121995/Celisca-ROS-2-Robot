"""Rotation in each tip frame that turns the pad's +z onto the closing line at finger angle q."""
import sys, math, numpy as np, pybullet as p
from scipy.spatial.transform import Rotation
p.connect(p.DIRECT)
r = p.loadURDF(sys.argv[1], useFixedBase=True); q = float(sys.argv[2])
J = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
L = {p.getJointInfo(r, i)[12].decode(): i for i in range(p.getNumJoints(r))}
for n in ('joint_gripper_finger_right', 'joint_gripper_finger_left'): p.resetJointState(r, J[n], q)
s = {side: p.getLinkState(r, L['link_gripper_fingertip_' + side], computeForwardKinematics=1) for side in ('right', 'left')}
pos = {k: np.array(v[4]) for k, v in s.items()}; rot = {k: np.array(p.getMatrixFromQuaternion(v[5])).reshape(3, 3) for k, v in s.items()}
for side, other in (('right', 'left'), ('left', 'right')):
    inward = (pos[other] - pos[side]); inward /= np.linalg.norm(inward)
    n_local = rot[side].T @ inward
    z = np.array([0, 0, 1.])
    axis = np.cross(z, n_local); angle = math.acos(float(z @ n_local))
    R = Rotation.from_rotvec(axis / np.linalg.norm(axis) * angle)
    print(side, 'n_local', n_local.round(4), 'deg %.2f' % math.degrees(angle), 'rpy', [round(v, 5) for v in R.as_euler('xyz')])
