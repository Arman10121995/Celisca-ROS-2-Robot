"""Isaac candidates 2: the bench grasp with only the thumb driven deeper (10 and 15 mm inside the -x face), after the
traces showed the Isaac thumb never deflecting against the block. usage: thumb_candidates.py <out.jsonl> (from ../design)"""
import json, sys
import tripod2, design
from robot_lab_utils.shadow_bench import GRASP_STAGES, GRASP_SECONDS
cfgj = design.load('shadow_bench')['cfg']['joints']
clip = lambda q: {k: min(max(round(float(v), 3), cfgj[k]['lower']+.1), cfgj[k]['upper']-.1) for k, v in q.items()}
size, cx, cy, spread, gap = .03, .36, .02, .016, .04
out = open(sys.argv[1], 'w')
for sq in (.01, .015):
    q, err = tripod2.design_pose(cx, size-2*sq, cy, gap+sq, spread)
    final = dict(GRASP_STAGES[1], **{k: v for k, v in clip(q).items() if k.startswith('TH')})
    out.write(json.dumps(dict(tag='th%d' % round(sq*1000), ik_mm={k: [round(x, 1) for x in v[:3]] for k, v in err.items()},
                              stages=[dict(GRASP_STAGES[0]), final], seconds=list(GRASP_SECONDS)))+'\n')
