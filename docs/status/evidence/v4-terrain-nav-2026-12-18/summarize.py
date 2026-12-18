"""Summarize a V4 terrain navigation round: per cell, steps, truth/estimate errors and the closest approach.

usage: summarize.py RUN_DIR [OUT.json]
The closest approach is the smallest truth distance to the goal over the trace after the goal was sent;
against the final error it separates stopping short from drifting after arrival.
"""
import json
import math
import re
import sys
from pathlib import Path

run = Path(sys.argv[1])
rows = {}
for report in sorted(run.glob('*_seed*.json')):
    if report.name.endswith('.trace.json'):
        continue
    try:
        r = json.loads(report.read_text())
    except ValueError:
        continue                                   # a cell still running
    row = dict(passed=bool(r.get('passed')), error=r.get('error'), goal_a=r.get('goal_a'), goal_b=r.get('goal_b'),
               steps={})
    trace_path = Path(str(report) + '.trace.json')
    samples = json.loads(trace_path.read_text())['samples'] if trace_path.exists() else []
    for name, step in (r.get('steps') or {}).items():
        row['steps'][name] = {k: step.get(k) for k in ('outcome', 'passed', 'final_error_truth_m',
                                                       'final_error_estimate_m', 'wall_s')}
    for name, goal in (('resume_a', r.get('goal_a')), ('near_obstacle_b', r.get('goal_b'))):
        if goal and samples and name in row['steps']:
            row['steps'][name]['closest_truth_m'] = round(min(math.hypot(s['x'] - goal['x'], s['y'] - goal['y'])
                                                              for s in samples), 3)
    log = Path(str(report) + '.launch.log')
    if log.exists():
        text = re.sub(r'\x1b\[[0-9;]*m', '', log.read_text(errors='replace'))
        lines = re.findall(r'terrain localization: (\d+) scans \((\d+) unfiltered\), (\d+) matched, (\d+) on odometry, '
                           r'(\d+) of (\d+) returns dropped', text)
        if lines:
            scans, unfiltered, matched, odometry, dropped, total = map(int, lines[-1])
            row['terrain_localization'] = dict(scans=scans, matched=matched, on_odometry=odometry,
                                               dropped=dropped, valid=total)
        row['planner_failures'] = sorted(set(re.findall(r'GridBased: failed to create plan, ([^\n.]+)', text)))
        if "launch configuration 'spawn_robot' does not exist" in text:
            row['launch_error'] = "launch configuration 'spawn_robot' does not exist"
    rows[report.stem] = row
out = sys.argv[2] if len(sys.argv) > 2 else None
if out:
    Path(out).write_text(json.dumps(rows, indent=1, sort_keys=True) + '\n')
for name, row in rows.items():
    parts = []
    for step in ('resume_a', 'near_obstacle_b'):
        s = row['steps'].get(step) or {}
        parts.append('%s %s %s/%s closest %s' % (step[:6], s.get('outcome'), s.get('final_error_truth_m'),
                                                 s.get('final_error_estimate_m'), s.get('closest_truth_m')))
    print('%-55s %-5s %s %s %s' % (name, row['passed'], ' | '.join(parts), row.get('planner_failures') or '',
                                   row.get('launch_error') or row.get('error') or ''))
