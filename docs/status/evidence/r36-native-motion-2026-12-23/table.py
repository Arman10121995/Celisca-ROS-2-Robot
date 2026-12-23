#!/usr/bin/env python3
"""Screen rows of every round. Drives: forward / left / heading change. Flights: settled speeds and drift."""
import json
import math
from pathlib import Path

for path in sorted((Path(__file__).parent / 'results').glob('screen-*.json')):
    run = json.loads(path.read_text())
    heading, cells = 0., []     # the screens spawn at heading 0
    for phase in run['phases']:
        if 'settled_speed' in phase:
            cells.append('%s v %+.3f %+.3f %+.3f w %+.3f z %.3f' % (
                phase['name'], *phase['settled_speed'], phase['height_m']))
            continue
        dx, dy, _ = phase['displacement_world_m']
        cells.append('%s %+.2f / %+.2f / %+.2f' % (
            phase['name'], math.cos(heading)*dx + math.sin(heading)*dy,
            -math.sin(heading)*dx + math.cos(heading)*dy, phase['heading_change_rad']))
        heading += phase['heading_change_rad']
    print('|', path.stem[7:], '|', ' | '.join(cells), '|', run['error'] or 'no fault', run.get('passed', ''), '|')
