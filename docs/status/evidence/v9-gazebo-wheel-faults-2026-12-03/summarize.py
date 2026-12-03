#!/usr/bin/env python3
"""One line per mission report: outcome, truth error and health score of each goal."""
import glob
import json
import os
import sys

for path in sorted(glob.glob(os.path.join(sys.argv[1] if len(sys.argv) > 1 else '.', '*_seed[0-9].json'))):
    if not os.path.getsize(path):
        continue
    report, cells = json.load(open(path)), []
    for name in ('resume_a', 'near_obstacle_b'):
        step = (report.get('steps') or {}).get(name) or {}
        health = step.get('localization_health_at_result') or {}
        cells.append('%s %s %s m %s deg %ss health %s' % (
            name, step.get('outcome'), step.get('final_error_truth_m'), step.get('final_yaw_error_truth_deg'),
            step.get('wall_s'), health.get('score')))
    print(os.path.basename(path), 'passed=%s' % report.get('passed'), '|', ' | '.join(cells))
