"""Summarise get-up screens: table.py <results dir>"""
import json
import sys
from pathlib import Path

for path in sorted(Path(sys.argv[1]).glob('*.json')):
    try:
        r = json.loads(path.read_text())
    except ValueError:
        print(f'{path.stem:18} no result')
        continue
    retries = sum(s['to'] == 'retry' for s in (r.get('controller') or {}).get('switches') or [])
    print(f"{path.stem:18} passed={r.get('passed')} fell={r.get('fell')} up_after={r.get('time_to_get_up_s')} "
          f"retries={retries} walked={r.get('walked_m')} upright_at_end={r.get('upright_at_end')} "
          f"min_height={r.get('min_height_m')}")
