"""Angle between each fingertip pad's face normal (tip +z) and the jaw's closing line, vs finger angle."""
import sys, math, numpy as np, pybullet as p
p.connect(p.DIRECT)
r = p.loadURDF(sys.argv[1], useFixedBase=True)
J = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
L = {p.getJointInfo(r, i)[12].decode(): i for i in range(p.getNumJoints(r))}
for q in (0.1, 0.12, 0.138, 0.16, 0.2, 0.3):
    for n in ('joint_gripper_finger_right', 'joint_gripper_finger_left'): p.resetJointState(r, J[n], q)
    s = [p.getLinkState(r, L['link_gripper_fingertip_' + side], computeForwardKinematics=1) for side in ('right', 'left')]
    pos = [np.array(x[4]) for x in s]; normal = [np.array(p.getMatrixFromQuaternion(x[5])).reshape(3, 3)[:, 2] for x in s]
    line = (pos[1] - pos[0]) / np.linalg.norm(pos[1] - pos[0])
    tilt = [math.degrees(math.acos(abs(float(nrm @ line)))) for nrm in normal]
    print('q %.3f  pad face tilt from the closing line: right %.1f deg, left %.1f deg' % (q, *tilt))
