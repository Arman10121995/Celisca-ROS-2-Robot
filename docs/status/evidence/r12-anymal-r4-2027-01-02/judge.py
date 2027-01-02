#!/usr/bin/env python3
"""The rules of README.md, read from the measurements in this folder. Exit 0 if r4 replaces r2."""
from pathlib import Path
import json, re, statistics, sys

here = Path(__file__).resolve().parent


def load(path):
    return {(r['slope_deg'], tuple(row['command'])): row for r in json.loads((here / path).read_text()) for row in r['rows']}


new, height = load('r4-tracking.json'), load('r4-height.json')
old = load('../r12-anymal-r3-2026-12-27/results/r2.json')
low = min((min(row['walking'][1], row['stopped'][1]), key) for key, row in height.items())
falls = {s: sum(r['falls'] for (slope, _), r in new.items() if slope == s) for s in (0.0, 15.0, 25.0)}
off = [abs(1 - t[0.0, (0.4, 0, 0)]['share'][1]) for t in (new, old)]
landing = -float(re.search(r'10/1 %: \[\s*\S+\s+(-?[\d.]+)\s*\]', (here / 'landing_speed.txt').read_text())[1])
runs = re.findall(r'^(drive_\S+) exit=(\d+)', (here / 'progress.txt').read_text(), re.M)
passed = [name for name, code in runs if code == '0']
slopes = {(r['slope_deg'], d, r['command']): statistics.median(0.0 if v is None else v for v in r[d])
          for r in json.loads((here / 'r4-uphill.json').read_text())['rows'] if r['slope_deg'] in (7, 15)
          for d in ('up', 'across', 'down')}
fell = sum(r['falls'] for r in json.loads((here / 'r4-uphill.json').read_text())['rows'])
wrong = {k: v for k, v in slopes.items() if not 0.5 * k[2] <= v <= 1.5 * k[2]}
checks = [(len(passed) == len(runs) == 4, f'drive checks passed: {len(passed)} of {len(runs)}'),
          (falls[0.0] == 0, f'falls on level ground {falls[0.0]} (15 deg {falls[15.0]}, 25 deg {falls[25.0]}; 216 starts each)'),
          (off[0] <= off[1], f'distance from 0.4 m/s forward: r4 {off[0]:.3f}, r2 {off[1]:.3f}'),
          (low[0] >= 0.85, f'lowest median height {low[0]:.3f} at {low[1]}'),
          (landing <= 1.5, f'fastest 1 % of landings {landing:.2f} m/s'),
          (not wrong and not fell and max(falls[15.0], falls[25.0]) <= 2, f'hills: {fell} falls, outside 0.5 to 1.5 times the command: {wrong}')]
for number, (good, text) in enumerate(checks, 1):
    print(number, 'holds' if good else 'FAILS', text)
sys.exit(not all(good for good, _ in checks[:5]))
