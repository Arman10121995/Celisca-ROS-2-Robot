"""Robustness 8: the s7 100 g pass (cx 0.365, cy 0.04, gap 0.04, squeeze 2 mm) - block placed +-2 mm off the design, friction 0.8 and 1.0."""
import itertools, json, sys
import numpy as np
import tripod, design
FING = ('FFJ4','FFJ3','FFJ2','FFJ1','MFJ4','MFJ3','MFJ2','MFJ1'); THUMB = ('THJ5','THJ4','THJ3','THJ2','THJ1')
cfgj = design.load('shadow_bench')['cfg']['joints']
size, sq, cx, cy, gap = .03, .002, .365, .04, .04
q, err = tripod.design_pose(cx, size-2*sq, cy=cy, gap=gap+sq, dz_f=0.)
q = {k: min(max(round(float(v), 3), cfgj[k]['lower']), cfgj[k]['upper']) for k, v in q.items()}
out = open(sys.argv[1], 'a'); out.write(json.dumps(dict(design=q))+'\n')
for dx, dy, mu, mass in itertools.product((-.002, 0., .002), (-.002, 0., .002), (.8, 1.), (.1, .05)):
    row = dict(kw=dict(dx=dx, dy=dy, mu=mu, mass=mass))
    try:
        row.update(design.run({}, module='shadow_bench', cube=[cx+dx, cy+dy, size], mass=mass, gap=gap, post=.012, close_s=[6., 6.], mu=mu,
                              stages=[{k: q[k] for k in FING}, {k: q[k] for k in THUMB}], release=[[list(FING)+list(THUMB), 6.]], dt=1/240.))
    except Exception as exc:
        row['error'] = str(exc)
    out.write(json.dumps(row)+'\n'); out.flush()
