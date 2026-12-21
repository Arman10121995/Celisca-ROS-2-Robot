"""Search 6 (with 400 solver iterations): around 30 mm, cx 0.36, cy 0.03 - light squeeze, block mass, position, release order."""
import itertools, json, os, sys
import numpy as np
import tripod, design
FING = ('FFJ4','FFJ3','FFJ2','FFJ1','MFJ4','MFJ3','MFJ2','MFJ1'); THUMB = ('THJ5','THJ4','THJ3','THJ2','THJ1')
cfgj = design.load('shadow_bench')['cfg']['joints']
RELEASES = dict(fingers_then_thumb=[[list(FING), 4.], [list(THUMB), 4.]],
                thumb_then_fingers=[[list(THUMB), 4.], [list(FING), 4.]],
                fingers_holding_thumb=[[list(FING), 4., list(THUMB)], [list(THUMB), 4.]],
                together=[[list(FING)+list(THUMB), 6.]])
out = open(sys.argv[1], 'a')
cache = {}
for sq, mass, cx, cy, gap, release in itertools.product((.001, .002, .003), (.05, .1), (.355, .36, .365), (.025, .03, .035),
                                                         (.03, .04), ('fingers_then_thumb', 'fingers_holding_thumb')):
    size = .03
    key = (sq, cx, cy, gap)
    if key not in cache:
        q, err = tripod.design_pose(cx, size-2*sq, cy=cy, gap=gap+sq, dz_f=0.)
        cache[key] = ({k: min(max(round(float(v), 3), cfgj[k]['lower']), cfgj[k]['upper']) for k, v in q.items()},
                      {k: round(float(np.linalg.norm(v[:3])), 1) for k, v in err.items()})
    q, e = cache[key]
    row = dict(kw=dict(size=size, gap=gap, cx=cx, cy=cy, sq=sq, mass=mass, release=release), ik_mm=e, q=q)
    if max(e.values()) < 8:
        try:
            row.update(design.run({}, module='shadow_bench', cube=[cx, cy, size], mass=mass, gap=gap, post=.012, close_s=[6., 6.],
                                  stages=[{k: q[k] for k in FING}, {k: q[k] for k in THUMB}], release=RELEASES[release], dt=1/240.))
        except Exception as exc:
            row['error'] = str(exc)
    out.write(json.dumps(row)+'\n'); out.flush()
