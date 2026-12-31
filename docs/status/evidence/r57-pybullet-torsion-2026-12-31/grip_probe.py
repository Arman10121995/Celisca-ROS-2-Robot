#!/usr/bin/env python3
"""Close the 2F-140 alone on a part in Bullet, shake it sideways and print how far the part turns and slips.

The hand hangs from a fixed base. Gravity starts after the close, together with a 1 Hz sideways acceleration."""
import glob
import math
import tempfile
import xml.etree.ElementTree as ET

import numpy as np
import pybullet as p

ROBOT = glob.glob('/workspace/molar/robot_lab_runtime/external_assets/models/asset_robotiq140_fer/*/robot.urdf')[0]


def hand_only():
    root = ET.parse(ROBOT).getroot()
    for element in list(root):
        if element.tag not in ('link', 'joint') or not element.get('name').startswith('robotiq_140'):
            root.remove(element)
    out = tempfile.NamedTemporaryFile(suffix='.urdf', delete=False).name
    ET.ElementTree(root).write(out)
    return out


S = hand_only()


def run(part, anchor, torsion, T=6., dt=1/240., g=.2, tilt=0., shift=0., close=.52, turn=math.pi/2, erp=.9, up=0., mis=0.):
    c = p.connect(p.DIRECT); p.setGravity(0, 0, 0); p.setTimeStep(dt)
    h = p.loadURDF(S, [0, 0, 1], p.getQuaternionFromEuler([math.pi + tilt, 0, 0]), useFixedBase=True)
    J = {p.getJointInfo(h, i)[1].decode(): i for i in range(p.getNumJoints(h))}
    L = {p.getJointInfo(h, i)[12].decode(): i for i in range(p.getNumJoints(h))}
    pre = '' if 'finger_joint' in J else 'robotiq_140_'
    d = J[pre + 'finger_joint']; rev = [i for i in range(p.getNumJoints(h)) if p.getJointInfo(h, i)[2] == p.JOINT_REVOLUTE]
    for i in rev:
        p.setJointMotorControl2(h, i, p.VELOCITY_CONTROL, force=0)
        if i != d:
            k = p.createConstraint(h, i, h, d, p.JOINT_GEAR, [1, 0, 0], [0, 0, 0], [0, 0, 0])
            p.changeConstraint(k, gearRatio=-1., erp=erp, maxForce=10.)
    for side in ('left', 'right'):
        kw = {}
        if anchor: kw['frictionAnchor'] = True
        if torsion: kw['spinningFriction'] = torsion
        p.changeDynamics(h, L[pre + side + '_inner_finger'], lateralFriction=1., **kw)
    z = 1 - .197 + up
    if part == 'cube': m, com, inr = .05, (0, 0, 0), None; sh = p.createCollisionShape(p.GEOM_BOX, halfExtents=[.02]*3)
    if part == 'box': m, com, inr = .05, (0, 0, 0), None; sh = p.createCollisionShape(p.GEOM_BOX, halfExtents=[.04, .02, .02])
    if part == 'offset':
        m, com, inr = .06, (.01667, 0, .00233), (4e-5, 7.3e-5, 8.4e-5)
        sh = p.createCollisionShapeArray([p.GEOM_BOX, p.GEOM_CYLINDER], halfExtents=[[.055, .0305, .01], [0, 0, 0]], radii=[0, .02], lengths=[0, .068],
            collisionFramePositions=[[.025, 0, -.012], [0, 0, .031]]); z -= .04
    q0 = p.getQuaternionFromEuler([0, 0, turn if part == 'offset' else mis]); b = p.createMultiBody(m, sh, -1, [0, shift, z], q0, baseInertialFramePosition=com)
    p.resetBasePositionAndOrientation(b, *p.multiplyTransforms([0, shift, z], q0, com, [0, 0, 0, 1])); fq = p.invertTransform([0, 0, 0], q0)[1]
    kw = dict(lateralFriction=1., frictionAnchor=True)
    if inr: kw['localInertiaDiagonal'] = inr
    p.changeDynamics(b, -1, **kw)
    out, start, n = [], None, []
    for i in range(int(T / dt)):
        t = i * dt
        p.setJointMotorControl2(h, d, p.POSITION_CONTROL, targetPosition=min(close, .35 * t), force=4., maxVelocity=1.)
        if t > 2.5:
            if start is None: start = p.getBasePositionAndOrientation(b)
            p.setGravity(g * 9.81 * math.sin(2 * math.pi * (t - 2.5)), 0, -9.81)
        p.stepSimulation()
        if t > 2.5:
            x, q = p.getBasePositionAndOrientation(b); out.append((x[0]-start[0][0], x[2]-start[0][2], p.getEulerFromQuaternion(p.multiplyTransforms([0,0,0], q, [0,0,0], fq)[1])[1]))
            n.append(len(p.getContactPoints(h, b)))
    f = sum(k[9] for k in p.getContactPoints(h, b)); a = np.array(out); y = np.round([p.getJointState(h, k)[0] for k in rev], 3); p.disconnect(c)
    return 'swing max %6.1f end %6.1f deg | slip end x %6.1f z %6.1f mm | points %.1f force %.0f joints %s' % (
        np.degrees(np.abs(a[:, 2]).max()), np.degrees(a[-1][2]), a[-1][0]*1e3, a[-1][1]*1e3, np.mean(n), f, y)


if __name__ == '__main__':
    for up in (-.014, -.02):                      # the offset part, with the pads on its 40 mm post
        for g in (.1, .3):
            for torsion in (0, .005):
                print('offset', 'up', up, 'g', g, 'torsion', torsion, run('offset', 0, torsion, up=up, g=g), flush=True)
    for part in ('cube', 'box'):
        for shift in (0, .008):                   # m beside the hand's centre
            for turn in (0, 6):                   # degrees off the pads
                for up in (0, -.01):
                    for torsion in (0, .005):
                        print(part, 'shift', shift, 'turn', turn, 'up', up, 'torsion', torsion,
                              run(part, 0, torsion, up=up, g=.3, shift=shift, mis=math.radians(turn)), flush=True)
