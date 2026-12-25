#!/usr/bin/env python3
"""One line per run: outcome, transit legs, largest base tilt, block motion in the jaws and place error."""
import json
import math
from pathlib import Path

for path in sorted((Path(__file__).parent / 'results').glob('*/*/*.json')):
    if path.stem.endswith('-receipt'):
        continue
    report = json.loads(path.read_text() or '{}')
    result = report.get('result') or {}
    stages = result.get('stages') or []
    legs = ['%s %.0f s, off by %.0f mm, AMCL %.0f mm' % (
        s['phase'], s['seconds'], 1000 * s['goal_error_m'], 1000 * s.get('localization_error_m', float('nan')))
        for s in stages if 'goal_error_m' in s]
    drift = [s['max_carry_drift_m'] for s in stages if s.get('max_carry_drift_m') is not None]
    phases = {s['phase']: s for s in stages if 'phase' in s}
    place, final = (result.get('plan') or {}).get('place_xy'), phases.get('clear_arrived', {}).get('object_final_pose')
    off = round(1000 * math.dist(place, final[:2]), 1) if place and final else '-'
    tilt = max((t.get('base_tilt_deg', 0.) for t in result.get('trace') or []), default=0.)
    print('/'.join(path.parts[-3:-1]), path.stem, 'passed' if report.get('passed') else 'FAILED',
          result.get('message') or result.get('error') or report.get('error'), '; '.join(legs), 'tilt %.1f deg' % tilt,
          'drift %s mm' % (round(1000 * max(drift), 1) if drift else '-'),
          'placed %s mm from the plan, %s s' % (off, result.get('seconds')))
