"""Search 9: a real tripod (first and middle fingertips spread across the +x face, tripod2), 100 g block, friction 1.0 and 0.8."""
import itertools, json, sys
import numpy as np
import tripod2, design
FING = ('FFJ4','FFJ3','FFJ2','FFJ1','MFJ4','MFJ3','MFJ2','MFJ1'); THUMB = ('THJ5','THJ4','THJ3','THJ2','THJ1')
cfgj = design.load('shadow_bench')['cfg']['joints']
out = open(sys.argv[1], 'a'); cache = {}
size = .03
for cx, cy, spread, sq, gap, mu in itertools.product((.355, .36), (.02, .025), (.012, .016), (.001, .002), (.03, .04), (1., .8)):
    key = (cx, cy, spread, sq, gap)
    if key not in cache:
        q, err = tripod2.design_pose(cx, size-2*sq, cy, gap+sq, spread)
        cache[key] = ({k: min(max(round(float(v), 3), cfgj[k]['lower']+.1), cfgj[k]['upper']-.1) for k, v in q.items()},
                      {k: round(float(np.linalg.norm(v[:3])), 1) for k, v in err.items()})
    q, e = cache[key]
    row = dict(kw=dict(cx=cx, cy=cy, spread=spread, sq=sq, gap=gap, mu=mu), ik_mm=e, q=q)
    if max(e.values()) < 8:
        try:
            row.update(design.run({}, module='shadow_bench', cube=[cx, cy, size], mass=.1, gap=gap, post=.012, close_s=[6., 6.], mu=mu,
                                  stages=[{k: q[k] for k in FING}, {k: q[k] for k in THUMB}], release=[[list(FING)+list(THUMB), 6.]], dt=1/240.))
        except Exception as exc:
            row['error'] = str(exc)
    out.write(json.dumps(row)+'\n'); out.flush()
