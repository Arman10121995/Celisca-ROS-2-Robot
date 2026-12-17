"""Trace one LEAP candidate: contacts after closing and the block height while lifting. usage: trace.py <out> '<kwargs>'"""
import json, math, sys, design, pybullet as p
p.connect(p.DIRECT)
kw = json.loads(sys.argv[2]); m, d, th, tf = kw.pop('m', 1.8), kw.pop('d', 0.), kw.pop('th', 1.57), kw.pop('tf', .45)
fingers = {}
for base in (1, 5, 9): fingers.update({'joint_%d' % base: m, 'joint_%d' % (base+1): d, 'joint_%d' % (base+2): d})
thumb = {'joint_12': th, 'joint_14': tf, 'joint_15': tf}
log = []
orig = p.stepSimulation; n = [0]
def step():
    orig(); n[0] += 1
    if n[0] % 60 == 0:
        bodies = p.getNumBodies(); c = bodies-1
        pos, q = p.getBasePositionAndOrientation(c)
        touch = {}
        for cp in p.getContactPoints(0, c): touch[p.getJointInfo(0, cp[3])[12].decode()] = round(touch.get(p.getJointInfo(0, cp[3])[12].decode(), 0)+cp[9], 2)
        post = sum(cp[9] for cp in p.getContactPoints(c, bodies-2))
        log.append(dict(t=round(n[0]/240, 2), lift=round(p.getJointState(0, 0)[0], 3) if p.getNumJoints(0) else None,
                        z=round(pos[2], 4), x=round(pos[0], 4), y=round(pos[1], 4), touch=touch, post=round(post, 2)))
p.stepSimulation = step
try:
    r = design.run(dict(fingers, **thumb), stages=(fingers, thumb), **kw)
except AssertionError as error:
    r = dict(error=str(error))
open(sys.argv[1], 'w').write(json.dumps(dict(result=r, log=log)))
