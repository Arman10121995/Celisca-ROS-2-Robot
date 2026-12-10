#!/usr/bin/env python3
"""V10 bisect: per-step paired cross-track change against October with standard errors, the boundary step tested
directly, per-controller means and the pooled early/late split. Reads <run>/<rev>/compare.json; prints JSON.
usage: analyze.py [run-dir]"""
import json, math, statistics as st, subprocess, sys
from pathlib import Path

run = Path(sys.argv[1] if len(sys.argv) > 1 else '/workspace/molar/robot_lab_runtime/v10-bisect-20261209')
state = json.loads((run/'bisect.json').read_text())
def date(rev):
    return int(subprocess.run(['git', 'log', '-1', '--format=%ct', rev], capture_output=True, text=True, check=True).stdout)
steps = sorted(state['steps'], key=lambda s: date(s['full']))
deltas = {}
for s in steps:
    trials = json.loads((run/s['full'][:8]/'compare.json').read_text())['trials']
    deltas[s['full'][:8]] = {k: v['november']['crosstrack_rms_cm']-v['october']['crosstrack_rms_cm'] for k, v in trials.items()
                             if v['november'].get('crosstrack_rms_cm') is not None and v['october'].get('crosstrack_rms_cm') is not None}
def summary(values):
    return dict(n=len(values), mean_cm=round(st.mean(values), 3), se_cm=round(st.stdev(values)/math.sqrt(len(values)), 3))
out = dict(steps=[dict(revision=r, bad=s['bad'], **summary(list(deltas[r].values()))) for s in steps for r in [s['full'][:8]]])
first = state['first_bad'][:8]; order = [s['full'][:8] for s in steps]; before = order[order.index(first)-1]
paired = [deltas[first][k]-deltas[before][k] for k in deltas[before] if k in deltas[first]]
out['boundary'] = dict(good=before, bad=first, paired_mean_cm=round(st.mean(paired), 3),
                       se_cm=round(st.stdev(paired)/math.sqrt(len(paired)), 3),
                       t=round(st.mean(paired)/(st.stdev(paired)/math.sqrt(len(paired))), 2))
split = order.index(first)
early = [v for r in order[:split] for v in deltas[r].values()]; late = [v for r in order[split:] for v in deltas[r].values()]
out['pooled'] = dict(early=summary(early), late=summary(late),
                     t=round((st.mean(late)-st.mean(early))/math.sqrt(st.variance(early)/len(early)+st.variance(late)/len(late)), 2))
controllers = sorted({k.rsplit('_seed', 1)[0] for k in deltas[order[0]]})
out['per_controller_mean_cm'] = {c: [round(st.mean([v for k, v in deltas[r].items() if k.startswith(c+'_seed')]), 2) for r in order]
                                 for c in controllers}
out['order'] = order
print(json.dumps(out, indent=1))
