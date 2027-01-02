#!/usr/bin/env python3
"""The seven rules of README.md, read from a run's measurements.

    judge.py [RUN FOLDER]    exit 0 if RUN (default r7, measured in this folder) may drive missions

Rules 1 to 4 are checked by the r4 round's judge.py, rule 6 by r6's.
"""
from pathlib import Path
import json, re, shutil, statistics, subprocess, sys, tempfile

here = Path(__file__).resolve().parent
evidence = here.parent
run, training = (sys.argv[1], Path(sys.argv[2])) if len(sys.argv) > 2 else ('r7', here)
with tempfile.TemporaryDirectory() as folder:
    shutil.copy(evidence / 'r12-heightfield-feet-2027-01-01/rejudge/b2_r4_rules/deployed-tracking.json', folder)
    for kind in ('tracking', 'height'):
        shutil.copy(training / f'{run}-{kind}.json', folder)
    first = subprocess.run([sys.executable, evidence / 'r12-b2-gait-missions-2027-01-01/judge.py', folder, run]).returncode
line = (training / 'landing_speed.txt').read_text().splitlines()[-1]
landing = -float(re.search(r'10/1 %: \[\s*\S+\s+(-?[\d.]+)\s*\]', line)[1])
print(5, 'holds' if landing <= 1.5 else 'FAILS', f'fastest 1 % of landings {landing:.2f} m/s')
print(6, flush=True)
uphill = training / f'{run}-uphill.json'
slopes = subprocess.run([sys.executable, evidence / 'r12-b2-balanced-gait-2027-01-02/judge.py', uphill]).returncode
fast = []
for r in json.load(open(uphill))['rows']:
    if r['case'] == 'field 2 ms mpr' and r['delay_ms'] == 4 and r['slope_deg'] in (7, 15) and r['command'] in (.4, .6):
        speed = {d: statistics.median(0.0 if v is None else v for v in r[d]) for d in ('up', 'across', 'down')}
        fast += [f"{r['slope_deg']:g} deg {d} {v:.2f} at {r['command']}" for d, v in speed.items() if v > 1.5 * r['command']]
print(7, 'FAILS ' + ', '.join(fast) if fast else 'holds')
sys.exit(bool(first or landing > 1.5 or slopes or fast))
