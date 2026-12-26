"""Print one line per round: completed moves and the worst placement."""
import json
from pathlib import Path

for path in sorted((Path(__file__).parent / 'results').glob('*.json')):
    report = json.loads(path.read_text() or '{}')
    cycles = report.get('cycles', [])
    worst = lambda key: max((abs(c[key]) for c in cycles if c.get(key) is not None), default=float('nan'))
    print('%-32s %s/10, worst %.1f mm, %.1f deg%s' % (
        path.stem, report.get('completed'), 1000 * worst('error_m'), worst('heading_error_deg'),
        '' if report.get('passed') else '  FAILED: %s' % (cycles[-1].get('message') if cycles else report.get('error'))))
