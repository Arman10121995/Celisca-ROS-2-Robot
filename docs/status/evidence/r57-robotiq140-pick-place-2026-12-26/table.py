#!/usr/bin/env python3
"""Print the README figures from results/*.json."""
import json
from pathlib import Path

for path in sorted((Path(__file__).parent / 'results').glob('*.json')):
    try:
        run = json.loads(path.read_text())
    except ValueError:
        print(path.stem, 'no receipt')
        continue
    print(path.stem, 'passed' if run['passed'] else 'FAILED', '%s of 10' % run.get('completed'))
    for cycle in run['cycles']:
        print('  ', cycle['support'], cycle['place_offset'], cycle['place_turn'], 'pass' if cycle['passed'] else 'FAIL',
              cycle['error_m'], cycle['heading_error_deg'], cycle['message'])
