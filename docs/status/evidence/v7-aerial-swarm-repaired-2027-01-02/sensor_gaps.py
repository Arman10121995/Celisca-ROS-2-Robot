"""Late inertial data in PX4 logs: sensor_gaps.py SESSION_FOLDER...

For each flight: the drones' logged time together, the gaps of more than 20 ms
between two inertial samples (4 ms apart normally), the longest gap, and PX4's
own "Accel #0 fail: TIMEOUT!" messages. Needs pyulog.
"""
from pathlib import Path
import sys

import numpy as np
from pyulog import ULog

for folder in sys.argv[1:]:
    minutes = gaps = timeouts = 0
    longest = 0.
    logs = sorted(Path(folder).glob('fcu-air*/log/*/*.ulg'))
    for path in logs:
        log = ULog(str(path), ['sensor_combined'])
        stamps = log.get_dataset('sensor_combined').data['timestamp']*1e-6
        steps = np.diff(stamps)
        minutes += (stamps[-1]-stamps[0])/60
        gaps += int((steps > .02).sum())
        longest = max(longest, steps.max())
        timeouts += sum('Accel' in m.message and 'TIMEOUT' in m.message for m in log.logged_messages)
    print(f'{Path(folder).name}: {len(logs)} drones, {minutes:.1f} drone-minutes, '
          f'{gaps/minutes:.1f} gaps/min, longest {1000*longest:.0f} ms, {timeouts/minutes:.2f} timeouts/min')
