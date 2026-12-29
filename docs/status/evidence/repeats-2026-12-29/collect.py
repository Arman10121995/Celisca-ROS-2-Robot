"""Reconcile the December 27–28 SSD reports without updating support labels."""
from collections import Counter
import hashlib
import json
import os
from pathlib import Path


def raw(f):
    return {'path': str(f), 'sha256': hashlib.sha256(f.read_bytes()).hexdigest()}


def origin(folder):
    f = folder / 'revision.txt'
    return dict(raw(f), revision=f.read_text().splitlines()[0],
                hashes=[line for line in f.read_text().splitlines()[1:] if len(line.split(' ')[0]) == 64])


def store(name, data):
    Path(__file__).with_name(name + '.json').write_text(json.dumps(data, indent=2, allow_nan=False) + '\n')


def nav(folder, case):
    rows = []
    for f in sorted(folder.glob('*.json')):
        if f.name.endswith('.trace.json'):
            continue
        d = json.loads(f.read_text())
        steps = {k: {key: v[key] for key in ('outcome', 'passed', 'stopped', 'settled_sim_second',
                 'final_error_truth_m', 'final_yaw_error_truth_deg') if key in v} for k, v in d['steps'].items()}
        if d['passed'] and (not steps or not all(s.get('passed') for s in steps.values())):
            raise ValueError(f)
        rows.append(dict(raw(f), run=f.stem, seed=d['seed'], passed=d['passed'], steps=steps))
    print(case, len(rows), sum(row['passed'] for row in rows))
    return rows


def main():
    root = Path(os.environ['ROBOT_LAB_RUNTIME_ROOT'])
    office = root / 'v13-failing-cells-20261226/office_panels'
    store('office', dict(origin=origin(office), runs=nav(office, 'office')))
    hills = root / 'v4-footprint-clearing-20261227'
    store('hills', dict(origin=origin(hills), on=nav(hills/'on', 'on'), off=nav(hills/'off', 'off')))
    rooms = root / 'v13-failing-cells-20261226/vacuum_walls'
    runs = []
    for f in sorted(rooms.glob('gazebo_celisca_rooms_run*.json')):
        d = json.loads(f.read_text())
        runs.append(dict(raw(f), robot='oomwoo', simulator='gazebo', **{k: d[k] for k in (
            'id', 'mode', 'map', 'coverage_pct', 'final_state', 'result', 'final_pose', 'final_truth',
            'events_log', 'duration_s')}))
    store('vacuum', dict(origin=origin(rooms), runs=runs))
    runs = []
    counts = Counter()
    for f in sorted(root.glob('r106-gait-terrain-nav-20261227-r3*/*/report.json')):
        for row in json.loads(f.read_text()):
            for phase in ('acquisition', 'navigation'):
                if not row.get(phase):
                    continue
                leg = row[phase]
                receipt = Path(leg['run'])/'extension-mission-result.json'
                result = json.loads(receipt.read_text())
                if leg['success'] != result['success'] or result['run_id'] != receipt.parent.name:
                    raise ValueError(receipt)
                counts[(phase, result['success'])] += 1
                leg.update(raw(receipt), truth_samples=result['truth_samples'],
                           released=result['control_released'], trace_sha256=result['trace_sha256'])
            runs.append(dict(raw(f), revision=origin(f.parents[1])['revision'], **row))
    print(counts)
    store('terrain', runs)


if __name__ == '__main__':
    main()
