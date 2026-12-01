#!/usr/bin/env python3
"""Calibrate the localization health score on recorded simulator scans (V9).

For every replayed scan of each bag (5 per second), the scan-to-map match
fraction is computed at the simulator's truth pose and at that pose with
known errors added: translations of 0.2-1.0 m and rotations of 10-90 deg,
each in a seeded random direction. A useful threshold separates the
truth-pose scores from the wrong-pose ones.

  python3 scripts/calibrate_localization_health.py --map nav_maze --out <dir> <run.bag> ...
"""
import argparse
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from r7_3_live_scan_replay import read_bag, read_map, sensor_offset, stamp_of  # noqa: E402

from robot_lab_algorithms.localization_health import scan_fraction  # noqa: E402

ERRORS = [('truth', 0., 0.)] + [('%.1f m' % d, d, 0.) for d in (.2, .3, .5, 1.)] + \
         [('%d deg' % a, 0., math.radians(a)) for a in (10, 20, 45, 90)]


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('bags', nargs='+')
    parser.add_argument('--map', default='nav_maze')
    parser.add_argument('--base', default='base_footprint')
    parser.add_argument('--rate', type=float, default=5.)
    parser.add_argument('--out', required=True)
    options = parser.parse_args()
    occupancy = read_map(options.map)
    rng = np.random.default_rng(1)
    scores = {label: [] for label, _, _ in ERRORS}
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
            for label, shift, turn in ERRORS:
                direction = rng.uniform(-math.pi, math.pi)
                wrong = pose + [shift * math.cos(direction), shift * math.sin(direction),
                                turn * rng.choice((-1., 1.))]
                value = scan_fraction(occupancy, wrong, msg, offset)
                if value is not None:
                    scores[label].append(value)
    table = {label: dict(n=len(v), p5=float(np.percentile(v, 5)), p50=float(np.median(v)),
                         p95=float(np.percentile(v, 95)))
             for label, v in scores.items() if v}
    truth = np.array(scores['truth'])
    thresholds = {}
    for threshold in (.3, .4, .5, .6, .7):
        thresholds[str(threshold)] = dict(
            truth_flagged=float(np.mean(truth < threshold)),
            **{label: float(np.mean(np.array(v) < threshold)) for label, v in scores.items() if label != 'truth'})
    os.makedirs(options.out, exist_ok=True)
    report = dict(bags=[os.path.basename(p.rstrip('/')) for p in options.bags], map=options.map,
                  rate=options.rate, scores=table, flagged_fraction_by_threshold=thresholds)
    with open(os.path.join(options.out, 'calibration.json'), 'w') as stream:
        json.dump(report, stream, indent=1)
    print(json.dumps(table, indent=1))
    print(json.dumps(thresholds, indent=1))


if __name__ == '__main__':
    main()
