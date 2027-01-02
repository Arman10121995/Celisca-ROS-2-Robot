#!/usr/bin/env python3
"""Distance of both laws' speeds from the MuJoCo reference.  compare.py RESULTS_DIR

Per policy and physics rate, over 28 cases (seven commands on four slopes): the mean and largest distance of the
body-frame speed from MuJoCo's (forward and sideways in m/s, turning in rad/s), falls, and the mean lowest body height.
Lowest body height is not in the reference.
"""
import json
import sys
from pathlib import Path

import numpy as np

root = Path(sys.argv[1])
print('%-26s %5s %-9s %5s  %-22s %-22s %s' % ('policy', 'Hz', 'law', 'falls', 'mean distance x y turn', 'largest x y turn', 'height m'))
for path in sorted(root.glob('mujoco-*.json')):
    policy = path.stem[len('mujoco-'):]
    reference = {(r['slope_deg'], *r['command']): r['mean'] for r in json.loads(path.read_text())}
    tests = {law: json.loads((root/f'{law}-{policy}.json').read_text()) for law in ('softened', 'exact')}
    for rate in sorted({r['rate_hz'] for r in tests['exact']}):
        for law, rows in tests.items():
            rows = [r for r in rows if r['rate_hz'] == rate]
            assert len(rows) == len(reference) == 28
            off = np.abs([np.subtract(r['mean'], reference[(r['slope_deg'], *r['command'])]) for r in rows])
            print('%-26s %5d %-9s %5d  %-22s %-22s %.3f' % (
                policy, rate, law, sum(r['fell_s'] is not None for r in rows), ' '.join('%.3f' % x for x in off.mean(axis=0)),
                ' '.join('%.3f' % x for x in off.max(axis=0)), np.mean([r['lowest_m'] for r in rows])))
