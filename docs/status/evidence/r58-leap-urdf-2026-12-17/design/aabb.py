"""x/y/z extents of the LEAP bench links at a pose (lift 0), no object."""
import json, sys, design, pybullet as p
p.connect(p.DIRECT); s = design.load('leap_bench')
r = p.loadURDF(str(s['path']), useFixedBase=True)
idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
pose = dict(s['cfg']['home'], hand_lift=0., **json.loads(sys.argv[1]))
for n, v in pose.items(): p.resetJointState(r, idx[n], v)
p.performCollisionDetection()
out = {}
for i in range(p.getNumJoints(r)):
    if p.getCollisionShapeData(r, i):
        lo, hi = p.getAABB(r, i); out[p.getJointInfo(r, i)[12].decode()] = [[round(a, 3), round(b, 3)] for a, b in zip(lo, hi)]
open(sys.argv[2], 'w').write(json.dumps(out, indent=0))
