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
    result = run.get('result') or {}
    print(path.stem, 'passed' if run.get('passed') else 'FAILED', run.get('final_message'), result.get('seconds'))
    for stage in result.get('stages') or []:
        print('  ', {k: v for k, v in stage.items() if v not in ('', None)})
