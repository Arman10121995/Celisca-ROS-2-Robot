"""Exact lowest point of the LEAP palm's collision boxes at the lowest lift (no AABB margin), for the fixture heights."""
import itertools, json, sys, numpy as np, design, pybullet as p
p.connect(p.DIRECT); s = design.load('leap_bench')
r = p.loadURDF(str(s['path']), useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
link = next(i for i in range(p.getNumJoints(r)) if p.getJointInfo(r, i)[12].decode() == 'palm_lower')
p.resetJointState(r, idx['hand_lift'], 0.)
state = p.getLinkState(r, link, computeForwardKinematics=True)
# getCollisionShapeData frames are relative to the link's inertial frame (state[0], state[1]).
low = 9.
for shape in p.getCollisionShapeData(r, link):
    assert shape[2] == p.GEOM_BOX
    half = np.array(shape[3])/2
    pos, orn = p.multiplyTransforms(state[0], state[1], shape[5], shape[6])
    R = np.array(p.getMatrixFromQuaternion(orn)).reshape(3, 3)
    for signs in itertools.product((-1, 1), repeat=3):
        low = min(low, (np.array(pos)+R@(half*signs))[2])
p.performCollisionDetection(); lo, hi = p.getAABB(r, link)
open(sys.argv[1], 'w').write(json.dumps(dict(palm_low=round(low, 5), aabb_low=round(lo[2], 5))))
