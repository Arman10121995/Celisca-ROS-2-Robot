#!/usr/bin/env python3
"""Carry the real parts in the 2F-140 alone with the spawner's own finger motors, and print how far the pads splay.

grip_probe.py used a light 40 mm part and one motor, and missed what the arm rounds then showed: under
the part's weight the inner finger joints leave the coupling, so the pads lean and grip an edge.
Every case changes one or two settings from the spawner's. The spawner limits only the driving joint's force to
kp times its error; its followers push with their full effort. "capped" gives them the same limit."""
import math
import sys

import numpy as np
import pybullet as p

from grip_probe import S

PRE = 'robotiq_140_'
# Half sizes (m), mass (kg), commanded knuckle angle and part centre below the tool point (m), as in the rounds.
PARTS = {'box': ((.05, .05, .04), .2, .198, .010), 'cube': ((.02, .02, .02), .05, .52, .0)}


def run(part, erp=.9, inner=1, iterations=50, rate=240., torsion=.005, powered=True, force=10., sway=.2, seconds=9.):
    half, mass, close, low = PARTS[part]
    c = p.connect(p.DIRECT); p.setGravity(0, 0, 0); p.setTimeStep(1 / rate)
    p.setPhysicsEngineParameter(numSolverIterations=iterations, numNonContactInnerIterations=inner)
    h = p.loadURDF(S, [0, 0, 1], p.getQuaternionFromEuler([math.pi, 0, 0]), useFixedBase=True)
    joints = {p.getJointInfo(h, i)[1].decode(): i for i in range(p.getNumJoints(h)) if p.getJointInfo(h, i)[2] == p.JOINT_REVOLUTE}
    links = {p.getJointInfo(h, i)[12].decode(): i for i in range(p.getNumJoints(h))}
    lead = joints[PRE + 'finger_joint']; followers = [i for i in joints.values() if i != lead]
    for i in followers:
        p.setJointMotorControl2(h, i, p.VELOCITY_CONTROL, force=0)
        k = p.createConstraint(h, i, h, lead, p.JOINT_GEAR, [1, 0, 0], [0, 0, 0], [0, 0, 0])
        p.changeConstraint(k, gearRatio=-1., erp=erp, maxForce=force)
    p.changeDynamics(h, lead, frictionAnchor=True)
    pads = [links[PRE + side + '_inner_finger'] for side in ('left', 'right')]
    for link in pads:
        p.changeDynamics(h, link, spinningFriction=torsion)
    b = p.createMultiBody(mass, p.createCollisionShape(p.GEOM_BOX, halfExtents=half), -1, [0, 0, 1 - .197 - low])
    p.changeDynamics(b, -1, lateralFriction=1., frictionAnchor=True)
    splay, knuckle, turn, slip, start = [], [], [], [], None
    for n in range(int(seconds * rate)):
        t = n / rate; target = min(close, .15 * t)
        if t > 4.:
            start = start or p.getBasePositionAndOrientation(b)
            p.setGravity(sway * 9.81 * math.sin(math.pi * (t - 4.)), 0, -9.81)
        q = p.getJointState(h, lead)[0]
        p.setJointMotorControl2(h, lead, p.POSITION_CONTROL, targetPosition=target, maxVelocity=.35, positionGain=.1,
                                velocityGain=1., force=min(4., max(.2, 160. * abs(target - q))))
        for i in followers if powered else ():
            push = min(4., max(.2, 160. * abs(target - p.getJointState(h, i)[0]))) if powered == 'capped' else 4.
            p.setJointMotorControl2(h, i, p.POSITION_CONTROL, targetPosition=target, maxVelocity=.35, positionGain=.1,
                                    velocityGain=1., force=push)
        p.stepSimulation()
        if t > 4.:
            a = {name: p.getJointState(h, i)[0] for name, i in joints.items()}
            knuckle.append(a[PRE + 'finger_joint'])
            splay.append([a[PRE + side + '_inner_finger_joint'] - a[PRE + side + '_inner_knuckle_joint'] for side in ('left', 'right')])
            x, r = p.getBasePositionAndOrientation(b)
            turn.append(2 * math.acos(min(1., abs(r[3])))); slip.append(np.subtract(x, start[0]))
    points = [k for k in p.getContactPoints(h, b)]; p.disconnect(c)
    height = [k[6][2] - (1 - .197) for k in points] or [float('nan')]
    return 'knuckle %.3f splay %5.2f %5.2f deg | part turned max %5.1f end %5.1f deg, moved x %5.1f z %5.1f mm | %2d points %3.0f N, %3.0f..%3.0f mm from tool point' % (
        np.mean(knuckle), *np.degrees(np.mean(splay, 0)), math.degrees(max(turn)), math.degrees(turn[-1]), slip[-1][0] * 1e3, slip[-1][2] * 1e3,
        len(points), sum(k[9] for k in points), min(height) * 1e3, max(height) * 1e3)


if __name__ == '__main__':
    base = {}
    cases = [base, {'torsion': 0.}, {'powered': 'capped'}, {'powered': False}, {'erp': .1}, {'erp': .3}, {'force': 100.}, {'inner': 5}, {'inner': 20},
             {'iterations': 200}, {'iterations': 1000}, {'rate': 480.}, {'rate': 960.}, {'inner': 20, 'erp': .3}, {'inner': 20, 'iterations': 200},
             {'powered': 'capped', 'torsion': 0.}, {'powered': 'capped', 'inner': 20}, {'powered': 'capped', 'iterations': 200}]
    for part in PARTS:
        for case in cases:
            print(part, case, run(part, **case), flush=True)
