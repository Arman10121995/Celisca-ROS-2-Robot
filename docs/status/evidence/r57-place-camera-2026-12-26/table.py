"""Print one line per round: completed moves, worst placement and camera error."""
import json
from pathlib import Path

for path in sorted((Path(__file__).parent / 'results').glob('*.json')):
    report = json.loads(path.read_text() or '{}')
    moves = report.get('moves', [])
    worst = lambda key: max((1000 * m[key] for m in moves if m.get(key) is not None), default=float('nan'))
    print('%-30s %s/20, worst placement %.1f mm, worst camera error %.1f mm%s' % (
        path.stem, report.get('completed_rgbd'), worst('error_m'), worst('camera_error_m'),
        '' if report.get('passed') else '  FAILED: %s' % (moves[-1].get('message') if moves else report.get('error'))))
