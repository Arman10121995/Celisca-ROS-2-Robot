"""Search 2: dynamic cycles on IK tripod poses (targets for a block shrunk by `squeeze` per side)."""
import itertools, json, sys
import pybullet as p
import os, tripod, design
RATE = float(os.environ["RATE"])
FING = ('FFJ4','FFJ3','FFJ2','FFJ1','MFJ4','MFJ3','MFJ2','MFJ1')
THUMB = ('THJ5','THJ4','THJ3','THJ2','THJ1')
out = open(sys.argv[1], 'a')
for (size, gap, cx, cy), sq, order in itertools.product(
        ((.03,.045,.35,.03), (.04,.045,.35,.03), (.04,.045,.33,.03), (.03,.03,.35,.015), (.04,.03,.35,.015), (.03,.045,.33,.03)),
        (.003, .006), ('thumb_first', 'fingers_first')):
    q, err = tripod.design_pose(cx, size-2*sq, cy=cy, gap=gap+sq, dz_f=0.)
    cfgj = design.load('shadow_bench')['cfg']['joints']
    q = {k: min(max(round(float(v), 3), cfgj[k]['lower']), cfgj[k]['upper']) for k, v in q.items()}
    th = {k: q[k] for k in THUMB}; fi = {k: q[k] for k in FING}
    stages = [th, fi] if order == 'thumb_first' else [fi, th]
    rel = [[list(FING), 4.], [list(THUMB), 4.]]
    kw = dict(module='shadow_bench', cube=[cx, cy, size], gap=gap, post=.012, close_s=[6., 6.], stages=stages, release=rel, dt=1/RATE)
    try: res = design.run({}, **kw)
    except Exception as e: res = dict(error=str(e))
    res['kw'] = dict(size=size, gap=gap, cx=cx, cy=cy, sq=sq, order=order); res['q'] = q
    out.write(json.dumps(res)+'\n'); out.flush()
