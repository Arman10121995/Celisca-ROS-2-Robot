"""Rules 1 to 4 of r12-b2-gait-reward-2027-01-01/README.md, read from the trainer's measurements.

usage: judge.py FOLDER [NAME]     exit 0 if NAME (default r4) may drive missions
"""
import json
from pathlib import Path
import sys

folder, name = Path(sys.argv[1]), sys.argv[2] if len(sys.argv) > 2 else 'r4'


def load(which, kind):
    return {(r['slope_deg'], tuple(row['command'])): row
            for r in json.loads((folder / f'{which}-{kind}.json').read_text()) for row in r['rows']}


new, old, height = load(name, 'tracking'), load('deployed', 'tracking'), load(name, 'height')
low = min((min(row['walking'][1], row['stopped'][1]), key) for key, row in height.items())
falls = {slope: (sum(r['falls'] for (s, _), r in new.items() if s == slope),
                 sum(r['starts'] for (s, _), r in new.items() if s == slope)) for slope in (0.0, 15.0, 25.0)}
slow = {slope: new[slope, (0.2, 0, 0)]['share'][1] for slope in (0.0, 15.0)}
off = {c: tuple(abs(1-t[0.0, c]['share'][1]) for t in (new, old)) for c in ((0.4, 0, 0), (0, 0, 0.8), (0.4, 0, 0.4))}
closer = sum(n < o for n, o in off.values())
checks = [(low[0] >= 0.85, f'lowest median height {low[0]:.3f} at {low[1]}'),
          (falls[0.0][0] == 0 and max(falls[15.0][0], falls[25.0][0]) <= 2,
           'falls ' + ', '.join(f'{k:.0f} deg {a}/{b}' for k, (a, b) in falls.items())),
          (min(slow.values()) >= 0.5, f'share of 0.2 m/s: level {slow[0.0]:.2f}, 15 deg {slow[15.0]:.2f}'),
          (closer >= 2 and all(n-o <= 0.1 for n, o in off.values()),
           'distance from the command, new/deployed: ' + ', '.join(f'{c} {n:.2f}/{o:.2f}' for c, (n, o) in off.items()))]
for number, (good, text) in enumerate(checks, 1):
    print(number, 'holds' if good else 'FAILS', text)
sys.exit(not all(good for good, _ in checks))
