"""Search 10: the tripod2 grasp with a pre-shape - every digit first to its pose 'offset' outside the faces, then all
squeeze together; also the s7 pinch (cy 0.04) with the same pre-shape. 100 g block, friction 1.0 and 0.8."""
import itertools, json, sys
import numpy as np
import tripod2, design
ALL = ('FFJ4','FFJ3','FFJ2','FFJ1','MFJ4','MFJ3','MFJ2','MFJ1','THJ5','THJ4','THJ3','THJ2','THJ1')
cfgj = design.load('shadow_bench')['cfg']['joints']
out = open(sys.argv[1], 'a'); cache = {}
size = .03
def pose(cx, face, cy, gap, spread):
    key = (cx, face, cy, gap, spread)
    if key not in cache:
        q, err = tripod2.design_pose(cx, face, cy, gap, spread)
        cache[key] = ({k: min(max(round(float(v), 3), cfgj[k]['lower']+.1), cfgj[k]['upper']-.1) for k, v in q.items()},
                      {k: round(float(np.linalg.norm(v[:3])), 1) for k, v in err.items()})
    return cache[key]
for (cx, cy, spread), sq, offset, mu in itertools.product(((.36, .025, .016), (.36, .02, .016), (.355, .025, .016), (.355, .02, .016), (.365, .04, .0)),
                                                         (.001, .002), (.005, .01), (1., .8)):
    gap = .04
    q, e = pose(cx, size-2*sq, cy, gap+sq, spread)
    q0, e0 = pose(cx, size+2*offset, cy, gap-offset, spread)
    row = dict(kw=dict(cx=cx, cy=cy, spread=spread, sq=sq, offset=offset, gap=gap, mu=mu), ik_mm=e, pre_ik_mm=e0, q=q, pre=q0)
    if max(e.values()) < 8:
        try:
            row.update(design.run({}, module='shadow_bench', cube=[cx, cy, size], mass=.1, gap=gap, post=.012, close_s=[6., 4.], mu=mu,
                                  stages=[{k: q0[k] for k in ALL}, {k: q[k] for k in ALL}], release=[[list(ALL), 6.]], dt=1/240.))
        except Exception as exc:
            row['error'] = str(exc)
    out.write(json.dumps(row)+'\n'); out.flush()
