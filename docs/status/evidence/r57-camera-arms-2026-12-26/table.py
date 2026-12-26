"""Print one line per round: completed moves, worst placement and camera error."""
import json
from pathlib import Path

for path in sorted((Path(__file__).parent / 'results').glob('*.json')):
    report = json.loads(path.read_text() or '{}')
    moves = report.get('moves', [])
    camera = [m for m in moves if m['pose_source'] == 'rgbd']
    worst = lambda rows, key: max((1000 * m[key] for m in rows if m.get(key) is not None), default=float('nan'))
    print('%-30s camera %s/10, back %s/10, worst placement %.1f mm, worst camera error %.1f mm%s' % (
        path.stem, report.get('completed_rgbd'), report.get('completed_truth'), worst(moves, 'error_m'),
        worst(camera, 'camera_error_m'), '' if report.get('passed') else '  FAILED: %s' % (moves[-1].get('message') if moves else report.get('error'))))
