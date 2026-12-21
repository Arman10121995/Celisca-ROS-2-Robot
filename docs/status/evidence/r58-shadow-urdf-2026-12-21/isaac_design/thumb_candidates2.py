"""Isaac candidates 3: between the thumb that missed (4 mm) and the one that knocked the block off (10 mm), with the
fingers' squeeze 1 or 3 mm. usage: thumb_candidates2.py <out.jsonl> (from ../design)"""
import json, sys
import tripod2, design
from robot_lab_utils.shadow_bench import GRASP_STAGES, GRASP_SECONDS
cfgj = design.load('shadow_bench')['cfg']['joints']
clip = lambda q: {k: min(max(round(float(v), 3), cfgj[k]['lower']+.1), cfgj[k]['upper']-.1) for k, v in q.items()}
size, cx, cy, spread, gap = .03, .36, .02, .016, .04
out = open(sys.argv[1], 'w')
for th, sq in ((.006, .001), (.008, .001), (.008, .003), (.01, .003)):
    fingers = clip(tripod2.design_pose(cx, size-2*sq, cy, gap+sq, spread)[0])
    thumb = clip(tripod2.design_pose(cx, size-2*th, cy, gap+th, spread)[0])
    final = dict({k: v for k, v in fingers.items() if not k.startswith('TH')}, **{k: v for k, v in thumb.items() if k.startswith('TH')})
    out.write(json.dumps(dict(tag='th%d-f%d' % (round(th*1000), round(sq*1000)), stages=[dict(GRASP_STAGES[0]), final],
                              seconds=list(GRASP_SECONDS)))+'\n')
