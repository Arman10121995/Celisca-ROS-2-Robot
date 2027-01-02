#!/usr/bin/env python3
"""Compare `legged_train evaluate` reports with the limits in README.md: compare_checkpoints.py REPORT.json..."""
import json
import sys

LIMITS = (0.15, 0.15, 0.2)      # forward m/s, left m/s, turn rad/s

for name in sys.argv[1:]:
    with open(name) as stream:
        phases = json.load(stream)['phases']
    errors = [[abs(c - m) for c, m in zip(p['command'], p['measured'])] for p in phases]
    missed = sum(any(e > limit for e, limit in zip(row, LIMITS)) for row in errors)
    print('%s missed %d of %d, falls %d, sum of errors %.2f' % (
        name.split('/')[-1], missed, len(phases), sum(bool(p['fallen']) for p in phases), sum(map(sum, errors))))
