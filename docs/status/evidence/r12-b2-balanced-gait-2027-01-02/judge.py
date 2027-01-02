#!/usr/bin/env python3
"""Rule 6 of README.md: median speed of the four robots up, across and down a slope, from uphill.py's output.

    judge.py UPHILL.json    exit 0 if every direction keeps half the command and nothing falls
"""
import json, statistics, sys

rows = [r for r in json.load(open(sys.argv[1]))['rows'] if r['case'] == 'field 2 ms mpr' and r['delay_ms'] == 4
        and r['slope_deg'] in (7, 15) and r['command'] in (0.4, 0.6)]
if len(rows) != 4:
    sys.exit(f'{len(rows)} of 4 rows measured')
bad = 0
for r in rows:
    speed = {d: statistics.median(0.0 if v is None else v for v in r[d]) for d in ('up', 'across', 'down')}
    short = [d for d, v in speed.items() if v < r['command'] / 2]
    bad += bool(short or r['falls'])
    print(f"{r['slope_deg']:g} deg, {r['command']} m/s: " + ', '.join(f'{d} {v:.2f}' for d, v in speed.items())
          + f", falls {r['falls']}" + (f"  FAILS {' '.join(short)}" if short or r['falls'] else ''))
sys.exit(bool(bad))
