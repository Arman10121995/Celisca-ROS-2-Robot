"""Robustness 11: the s10 passes (tripod2 at cx 0.36, cy 0.02, spread 16 mm, pre-shape 10 mm outside, gap 0.04) - block
placed +-2 mm off the design, squeeze 1 and 2 mm, a 12 mm and a 20 mm post, friction 1.0 as the world declares."""
import itertools, json, sys
import numpy as np
import tripod2, design
ALL = ('FFJ4','FFJ3','FFJ2','FFJ1','MFJ4','MFJ3','MFJ2','MFJ1','THJ5','THJ4','THJ3','THJ2','THJ1')
cfgj = design.load('shadow_bench')['cfg']['joints']
size, cx, cy, spread, gap, offset = .03, .36, .02, .016, .04, .01
clip = lambda q: {k: min(max(round(float(v), 3), cfgj[k]['lower']+.1), cfgj[k]['upper']-.1) for k, v in q.items()}
q0 = clip(tripod2.design_pose(cx, size+2*offset, cy, gap-offset, spread)[0])
out = open(sys.argv[1], 'a')
for sq in (.001, .002):
    q = clip(tripod2.design_pose(cx, size-2*sq, cy, gap+sq, spread)[0])
    out.write(json.dumps(dict(sq=sq, design=[q0, q]))+'\n')
    for post, dx, dy in itertools.product((.012, .02), (-.002, 0., .002), (-.002, 0., .002)):
        row = dict(kw=dict(sq=sq, post=post, dx=dx, dy=dy))
        try:
            row.update(design.run({}, module='shadow_bench', cube=[cx+dx, cy+dy, size], mass=.1, gap=gap, post=post, close_s=[6., 4.],
                                  stages=[{k: q0[k] for k in ALL}, {k: q[k] for k in ALL}], release=[[list(ALL), 6.]], dt=1/240.))
        except Exception as exc:
            row['error'] = str(exc)
        out.write(json.dumps(row)+'\n'); out.flush()
