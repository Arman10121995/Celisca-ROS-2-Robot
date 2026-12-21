"""Search 5: IK tripods kept 0.1 rad inside the limits; fingers close first; cycles only where every pad is within 8 mm."""
import itertools, json, os, sys
import numpy as np
import tripod, design
RATE = float(os.environ.get('RATE', 240))
FING = ('FFJ4','FFJ3','FFJ2','FFJ1','MFJ4','MFJ3','MFJ2','MFJ1'); THUMB = ('THJ5','THJ4','THJ3','THJ2','THJ1')
cfgj = design.load('shadow_bench')['cfg']['joints']
out = open(sys.argv[1], 'a')
for size, gap, cx, cy in itertools.product((.03, .035, .04), (.03, .04, .05, .06), (.34, .35, .36), (.01, .02, .03)):
    sq = .004
    q, err = tripod.design_pose(cx, size-2*sq, cy=cy, gap=gap+sq, dz_f=0.)
    e = {k: round(float(np.linalg.norm(v[:3])), 1) for k, v in err.items()}
    row = dict(kw=dict(size=size, gap=gap, cx=cx, cy=cy, sq=sq), ik_mm=e)
    if max(e.values()) < 8:
        q = {k: min(max(round(float(v), 3), cfgj[k]['lower']), cfgj[k]['upper']) for k, v in q.items()}
        rel = [[list(FING), 4.], [list(THUMB), 4.]]
        try:
            row.update(design.run({}, module='shadow_bench', cube=[cx, cy, size], gap=gap, post=.012, close_s=[6., 6.],
                                  stages=[{k: q[k] for k in FING}, {k: q[k] for k in THUMB}], release=rel, dt=1/RATE))
        except Exception as exc:
            row['error'] = str(exc)
        row['q'] = q
    out.write(json.dumps(row)+'\n'); out.flush()
