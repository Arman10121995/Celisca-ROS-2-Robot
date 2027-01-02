#!/usr/bin/env python3
"""Judge the walk starts: judge.py RUN_FOLDER. Exit code 0 if the new start gains stay (the rules are in README.md)."""
import json
import statistics
import sys
from pathlib import Path

SWAY = 0.15


def starts(folder):
    """Tilt in the second before the command, peak tilt, distance and whether the robot stayed up, per start."""
    rows = []
    summary = json.loads((folder / 'summary.json').read_text())['cases']
    for case, result in summary.items():
        if 'forward_m' not in result:
            rows.append(dict(case='%s/%s' % (folder.name, case), error=result.get('error')))
            continue
        records = json.loads((folder / (case + '.json')).read_text())['records']
        rows.append(dict(case='%s/%s' % (folder.name, case), sway=max(r[3] for r in records if 2.0 <= r[0] < 3.0),
                         peak=result['peak_tilt_rad'], forward=result['forward_m'], late=result['late_yaw_rate_rad_s'],
                         up=result['upright'] and result['peak_tilt_rad'] < 0.7))
    return rows


def main():
    run = Path(sys.argv[1])
    sides = {side: [r for block in range(1, 5) for r in starts(run / ('%s%d' % (side, block)))]
             for side in ('before', 'after')}
    turns = starts(run / 'after-turns')
    for row in sides['before'] + sides['after'] + turns:
        print(row)
    complete = (all(len(rows) == 20 for rows in sides.values()) and len(turns) == 6
                and not any('error' in r for r in sides['before'] + sides['after'] + turns))
    if not complete:
        print('incomplete: no judgement')
        return 2
    for side, rows in sides.items():
        print('%s: %d of 20 fell, %d swayed more than %.2f rad, median distance %.2f m'
              % (side, sum(not r['up'] for r in rows), sum(r['sway'] > SWAY for r in rows), SWAY,
                 statistics.median(r['forward'] for r in rows)))
    before, after = sides['before'], sides['after']
    rules = {
        '1 no fall': all(r['up'] for r in after + turns),
        '2 fewer swaying starts': sum(r['sway'] > SWAY for r in after) < sum(r['sway'] > SWAY for r in before),
        '3 distance': statistics.median(r['forward'] for r in after)
        >= 0.95 * statistics.median(r['forward'] for r in before),
        '4 turns': all(0.25 <= abs(r['late']) <= 0.40 and (r['late'] > 0) == ('left' in r['case']) for r in turns)}
    for name, held in rules.items():
        print('rule %s: %s' % (name, 'holds' if held else 'FAILS'))
    return 0 if all(rules.values()) else 1


if __name__ == '__main__':
    sys.exit(main())
