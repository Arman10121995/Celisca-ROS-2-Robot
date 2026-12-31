"""Summarise the three 5 ms Gazebo trials from completed SSD reports."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path


def source(path):
    return {'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


def collect(folder, run):
    name = f'gazebo_celisca_rooms_run{run}'
    progress = folder / 'progress.txt'
    if not progress.exists() or not any(
            row.startswith(name + ' exit=') for row in progress.read_text().splitlines()):
        return None
    path = folder / (name + '.json')
    job = json.loads(path.read_text())
    row = dict(run=run, raw=source(path), launch=source(folder / (name + '.json.launch.log')),
               revision=(folder / 'revision.txt').read_text().splitlines(),
               simulator='gazebo', result=job['result'])
    if job['result'] == 'no report':
        return dict(row, error=job['error'])
    row.update({key: value for key, value in job.items()
                if key not in ('rooms', 'layout', 'trail', 'events_log')})
    row['trail_samples'] = len(job['trail'])
    if job.get('dock') and job.get('final_truth'):
        target, actual = job['dock'], job['final_truth']
        row['dock_error_m'] = math.dist(target[:2], actual[:2])
        row['dock_yaw_error_deg'] = math.degrees(math.remainder(actual[2] - target[2], math.tau))
    return row


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stall-local', action='store_true',
                        help='collect the bounded stall recovery round separately')
    args = parser.parse_args()
    root = Path(os.environ['ROBOT_LAB_RUNTIME_ROOT']) / 'dec30'
    if args.stall_local:
        rows = [collect(root / 'stall-local', run) for run in (1, 2, 3)]
        filename = 'rooms-stall-local-dec31.json'
    else:
        rows = [collect(root / ('step5' if run == 1 else 'rooms-repeat'), run) for run in (1, 2, 3)]
        filename = 'rooms-dec31.json'
    result = {'planned_runs': 3, 'completed_reports': [row for row in rows if row]}
    output = Path(__file__).with_name(filename)
    if not rows[0]:
        raise SystemExit('Missing the first recorded run')
    output.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
