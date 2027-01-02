#!/usr/bin/env python3
"""Hold the 100 mm box in the 2F-140 alone in Bullet and start and stop the hand, abruptly or over 0.3 s.

The hand stays fixed; the box feels the acceleration instead. Hand, finger motors, couplings and pad friction
are those of ../r57-pybullet-torsion-2026-12-31/coupling_probe.py. Prints how far the box turned.
The pads close along y; z is vertical."""
import math
import sys
from pathlib import Path

import numpy as np
import pybullet as p

sys.path.insert(0, str(Path(__file__).parent.parent / 'r57-pybullet-torsion-2026-12-31'))
from grip_probe import S  # noqa: E402

RATE, PRE, HALF, CLOSE = 240., 'robotiq_140_', (.05, .05, .04), .198


def run(speed, ramp, period=1.5, seconds=9.6):
    """Change the speed by ``speed`` (m/s) within ``ramp`` seconds, forwards and back, every ``period``."""
    client = p.connect(p.DIRECT)
    p.setGravity(0, 0, 0)
    p.setTimeStep(1 / RATE)
    hand = p.loadURDF(S, [0, 0, 1], p.getQuaternionFromEuler([math.pi, 0, 0]), useFixedBase=True)
    info = [p.getJointInfo(hand, i) for i in range(p.getNumJoints(hand))]
    joints = [i for i, j in enumerate(info) if j[2] == p.JOINT_REVOLUTE]
    lead = next(i for i in joints if info[i][1].decode() == PRE + 'finger_joint')
    for i in joints:
        if i != lead:
            p.setJointMotorControl2(hand, i, p.VELOCITY_CONTROL, force=0)
            gear = p.createConstraint(hand, i, hand, lead, p.JOINT_GEAR, [1, 0, 0], [0, 0, 0], [0, 0, 0])
            p.changeConstraint(gear, gearRatio=-1., erp=.9, maxForce=10.)
    p.changeDynamics(hand, lead, frictionAnchor=True)
    for i, j in enumerate(info):
        if j[12].decode() in (PRE + 'left_inner_finger', PRE + 'right_inner_finger'):
            p.changeDynamics(hand, i, spinningFriction=.005)
    box = p.createMultiBody(.2, p.createCollisionShape(p.GEOM_BOX, halfExtents=HALF), -1, [0, 0, 1 - .207])
    p.changeDynamics(box, -1, lateralFriction=1., frictionAnchor=True)
    turned = 0.
    for n in range(int(seconds * RATE)):
        t = n / RATE
        if t > 4.:
            gravity, since = np.array([0., 0., -9.81]), t - 5.
            if since > 0 and since % period < ramp:
                gravity += np.array(speed) / ramp * (1 if int(since / period) % 2 == 0 else -1)
            p.setGravity(*gravity)
        target = min(CLOSE, .15 * t)
        for i in joints:
            force = 4. if i != lead else min(4., max(.2, 160. * abs(target - p.getJointState(hand, lead)[0])))
            p.setJointMotorControl2(hand, i, p.POSITION_CONTROL, targetPosition=target, maxVelocity=.35,
                                    positionGain=.1, velocityGain=1., force=force)
        p.stepSimulation()
        if t > 4.:
            w = p.getBasePositionAndOrientation(box)[1][3]
            turned = max(turned, math.degrees(2 * math.acos(min(1., abs(w)))))
    p.disconnect(client)
    return turned


if __name__ == '__main__':
    print('speed change (m/s)   within 0.03 s   within 0.3 s')
    for change in ((0, 0, 0), (.3, 0, 0), (0, .3, 0), (0, 0, .3), (.2, .2, .1)):
        print('%-19s  %8.1f deg   %7.1f deg' % (str(change), run(change, .03), run(change, .3)), flush=True)
