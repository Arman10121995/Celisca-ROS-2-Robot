"""Per-link collision bounds of the same URDF in PyBullet at the zero pose (fixed base at the origin)."""
import json, sys
import pybullet as p
p.connect(p.DIRECT)
r = p.loadURDF(sys.argv[1], useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
out = {}
for i in range(-1, p.getNumJoints(r)):
    name = 'base' if i == -1 else p.getJointInfo(r, i)[12].decode()
    lo, hi = p.getAABB(r, i)
    out[name] = dict(min=list(lo), max=list(hi), shapes=len(p.getCollisionShapeData(r, i)))
open(sys.argv[2], 'w').write(json.dumps(out, indent=1))
