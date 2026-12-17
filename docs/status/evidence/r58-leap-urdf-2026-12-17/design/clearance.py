"""Closest distances between the LEAP thumb and finger links at a pose in the air (PyBullet geometry), 2026-12-17:
on Isaac folding the fingers pushes the thumb roll (joint_13) even with the index straight.
usage: clearance.py <out> '<pose json>'"""
import json, sys, design, pybullet as p
p.connect(p.DIRECT); s = design.load('leap_bench')
r = p.loadURDF(str(s['path']), useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
names = {i: p.getJointInfo(r, i)[12].decode() for i in range(p.getNumJoints(r))}
for n, v in dict(s['cfg']['home'], **json.loads(sys.argv[2])).items(): p.resetJointState(r, idx[n], v)
thumb = [i for i, n in names.items() if n.startswith('thumb') and p.getCollisionShapeData(r, i)]
other = [i for i, n in names.items() if not n.startswith('thumb') and p.getCollisionShapeData(r, i)]
out = {}
for a in thumb:
    for b in other:
        pts = p.getClosestPoints(r, r, .03, a, b)
        if pts: out['%s|%s' % (names[a], names[b])] = round(min(c[8] for c in pts), 4)
open(sys.argv[1], 'w').write(json.dumps(dict(sorted(out.items(), key=lambda kv: kv[1])), indent=0))
