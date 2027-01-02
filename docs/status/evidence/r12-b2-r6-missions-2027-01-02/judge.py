#!/usr/bin/env python3
"""The six rules of r12-b2-balanced-gait-2027-01-02/README.md, read from r6's measurements.

Rules 1 to 4 are checked by the r4 round's judge.py, rule 6 by the training folder's.
Exit 0 if r6 may drive missions.
"""
from pathlib import Path
import re, shutil, subprocess, sys, tempfile

evidence = Path(__file__).resolve().parents[1]
training = evidence / 'r12-b2-balanced-gait-2027-01-02'
with tempfile.TemporaryDirectory() as folder:
    shutil.copy(evidence / 'r12-heightfield-feet-2027-01-01/rejudge/b2_r4_rules/deployed-tracking.json', folder)
    for kind in ('tracking', 'height'):
        shutil.copy(training / f'r6-{kind}.json', folder)
    first = subprocess.run([sys.executable, evidence / 'r12-b2-gait-missions-2027-01-01/judge.py', folder, 'r6']).returncode
line = (training / 'landing_speed.txt').read_text().splitlines()[-1]
landing = -float(re.search(r'10/1 %: \[\s*\S+\s+(-?[\d.]+)\s*\]', line)[1])
print(5, 'holds' if landing <= 1.5 else 'FAILS', f'fastest 1 % of landings {landing:.2f} m/s')
print(6, flush=True)
slopes = subprocess.run([sys.executable, training / 'judge.py', training / 'r6-uphill.json']).returncode
sys.exit(bool(first or landing > 1.5 or slopes))
