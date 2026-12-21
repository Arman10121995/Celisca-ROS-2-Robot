"""Isaac-in-the-loop candidates for the Shadow bench grasp (2026-12-21): the PyBullet pre-shape kept, the squeeze
varied (tripod2 inverse kinematics for a block shrunk by `sq` per side) and the fingertip joints J1 biased toward flexion,
since Isaac settled J1 at its zero stop and J2 0.15 rad past its target with the PyBullet grasp.
usage: candidates.py <out.jsonl>   (run from ../design, which holds tripod2/ik/design)"""
import json, sys
import tripod2, design
from robot_lab_utils.shadow_bench import GRASP_STAGES, GRASP_SECONDS
cfgj = design.load('shadow_bench')['cfg']['joints']
clip = lambda q: {k: min(max(round(float(v), 3), cfgj[k]['lower']+.1), cfgj[k]['upper']-.1) for k, v in q.items()}
size, cx, cy, spread, gap = .03, .36, .02, .016, .04   # the design point (the world block is 1 mm toward the fingers)
pre = dict(GRASP_STAGES[0])
out = open(sys.argv[1], 'w')
for tag, sq, j1, thumb_sq in (('sq3', .003, 0., None), ('sq5', .005, 0., None), ('j1+.2', .001, .2, None), ('sq3j1+.2', .003, .2, None),
                              ('sq5j1+.2', .005, .2, None), ('sq1th4', .001, 0., .004), ('sq3j1+.4', .003, .4, None)):
    q = clip(tripod2.design_pose(cx, size-2*sq, cy, gap+sq, spread)[0])
    if thumb_sq is not None:
        qt = clip(tripod2.design_pose(cx, size-2*thumb_sq, cy, gap+thumb_sq, spread)[0])
        q.update({k: v for k, v in qt.items() if k.startswith('TH')})
    for name in ('FFJ1', 'MFJ1'):
        q[name] = min(round(q[name]+j1, 3), round(cfgj[name]['upper']-.1, 3))
    out.write(json.dumps(dict(tag=tag, stages=[pre, q], seconds=list(GRASP_SECONDS)))+'\n')
