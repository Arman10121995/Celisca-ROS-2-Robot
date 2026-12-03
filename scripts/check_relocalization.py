#!/usr/bin/env python3
"""Check the health monitor's relocalization search on recorded scans (V9).

For one replayed scan per second of each bag, the search starts from the
simulator's truth pose and from that pose with known errors (translations of
0.3-1.0 m, rotations of 20-90 deg, in seeded random directions). From truth
it must not move; from a wrong pose an accepted result must land near truth.

  python3 scripts/check_relocalization.py --map nav_maze --out <dir> <run.bag> ...
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from r7_3_live_scan_replay import read_bag, read_map, sensor_offset, stamp_of  # noqa: E402

from robot_lab_algorithms.localization_health import relocalize  # noqa: E402
from robot_lab_algorithms.scan_matching import scan_points  # noqa: E402

ERRORS = [('truth', 0., 0.)] + [('%.1f m' % d, d, 0.) for d in (.3, .6, 1.)] + \
         [('%d deg' % a, 0., math.radians(a)) for a in (20, 45, 90)] + [('0.5 m 45 deg', .5, math.radians(45))]
# A recovered pose counts as correct within these of truth.
CORRECT_M, CORRECT_RAD = .15, math.radians(5.)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('bags', nargs='+')
    parser.add_argument('--map', default='nav_maze')
    parser.add_argument('--base', default='base_footprint')
    parser.add_argument('--rate', type=float, default=1.)
    parser.add_argument('--out', required=True)
    options = parser.parse_args()
    occupancy = read_map(options.map)
    rng = np.random.default_rng(1)
    rows = {label: dict(n=0, accepted=0, correct=0, wrong=0, seconds=[]) for label, _, _ in ERRORS}
    for path in options.bags:
        _odom, truth, scans, _amcl, static = read_bag(path, options.base)
        offset = sensor_offset(static, scans[0].header.frame_id, options.base)
        last = -1e9
        for msg in scans:
            t = stamp_of(msg.header)
            pose = truth.at(t)
            if t - last < 1. / options.rate or pose is None:
                continue
            last = t
            points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
                                 step=1, sensor_offset=offset)
            for label, shift, turn in ERRORS:
                direction = rng.uniform(-math.pi, math.pi)
                start = pose + [shift * math.cos(direction), shift * math.sin(direction), turn * rng.choice((-1., 1.))]
                began = time.perf_counter()
                found, _report = relocalize(occupancy, start, points)
                row = rows[label]
                row['seconds'].append(time.perf_counter() - began)
                row['n'] += 1
                if found is None:
                    continue
                row['accepted'] += 1
                good = (np.hypot(*(found[:2] - pose[:2])) <= CORRECT_M
                        and abs(math.remainder(found[2] - pose[2], 2 * math.pi)) <= CORRECT_RAD)
                row['correct' if good else 'wrong'] += 1
    table = {label: dict(n=r['n'], accepted=r['accepted'], correct=r['correct'], wrong=r['wrong'],
                         search_s_p50=round(float(np.median(r['seconds'])), 3) if r['seconds'] else None,
                         search_s_max=round(float(np.max(r['seconds'])), 3) if r['seconds'] else None)
             for label, r in rows.items()}
    os.makedirs(options.out, exist_ok=True)
    report = dict(bags=[os.path.basename(p.rstrip('/')) for p in options.bags], map=options.map, rate=options.rate,
                  correct_within=dict(m=CORRECT_M, deg=math.degrees(CORRECT_RAD)), results=table,
                  scope='Recorded scans at known wrong poses; "truth" rows count moves of a correct estimate')
    with open(os.path.join(options.out, 'relocalization.json'), 'w') as stream:
        json.dump(report, stream, indent=1)
    print(json.dumps(table, indent=1))


if __name__ == '__main__':
    main()
