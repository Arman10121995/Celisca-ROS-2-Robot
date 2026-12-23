#!/usr/bin/env python3
"""Screen rows of every round: forward / left / heading change."""
import json
import math
from pathlib import Path

for path in sorted((Path(__file__).parent / 'results').glob('screen-*.json')):
    run = json.loads(path.read_text())
    # Menagerie's ANYmals spawn facing -x (first root_pose_truth of the raw logs), Spot faces +x.
    heading, cells = math.pi if 'anymal' in path.stem else 0., []
    for phase in run['phases']:
        dx, dy, _ = phase['displacement_world_m']
        cells.append('%s %+.2f / %+.2f / %+.2f' % (
            phase['name'], math.cos(heading)*dx + math.sin(heading)*dy,
            -math.sin(heading)*dx + math.cos(heading)*dy, phase['heading_change_rad']))
        heading += phase['heading_change_rad']
    print('|', path.stem[7:], '|', ' | '.join(cells), '|', run['error'] or 'no fault', '|')
