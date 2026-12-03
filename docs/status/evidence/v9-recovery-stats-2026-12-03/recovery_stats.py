#!/usr/bin/env python3
"""Localization recovery times under the V9 sensor faults, from recorded runs.

For every fault run of the V9 rounds that kept a TF bag and a truth trace,
the map-frame estimate (map->odom composed with odom->base) is compared with
truth over the whole run. The fault window comes from the condition's
scenario file (union of its faults' start_s..end_s). Per run it reports:
- the largest estimate error before the fault, during it, and after it;
- the recovery time: from the end of the fault until the error stays within
  0.15 m and 5 deg for 2 s, or "not recovered" by the end of the recording.

  python3 recovery_stats.py > recovery.json
"""
import glob
import json
import math
import os
import sys
from bisect import bisect_right

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'v9-relocalization-2026-12-03'))
from check_corrections import transforms  # noqa: E402

RUNTIME = '/workspace/molar/robot_lab_runtime'
EVIDENCE = os.path.join(HERE, '..')
GOOD_M, GOOD_DEG, HOLD_S, STEP_S = .15, 5., 2., .1
BACKENDS = ('mujoco', 'pybullet', 'gazebo', 'isaac')
# (runtime folder, default backend, localization mode)
ROUNDS = [
    ('v9-sensor-faults-20261122', 'mujoco', 'amcl'),
    ('v9-harder-faults-20261128', 'mujoco', 'amcl'),
    ('v9-odom-imu-faults-20261201', 'mujoco', 'amcl'),
    ('v9-amcl-recovery-20261201', 'mujoco', 'amcl_recovery'),
    ('v9-pybullet-faults-20261201', 'pybullet', 'amcl'),
    ('v9-localization-health-20261201', 'pybullet', 'amcl'),
    ('v9-gazebo-isaac-faults-20261201', None, 'amcl'),
    ('v9-gazebo-wheel-faults-20261203', 'gazebo', 'amcl'),
    ('v9-relocalization-20261203', None, 'relocalize_0.6'),
    ('v9-relocalization-gazebo-isaac-20261203', None, 'relocalize_0.6'),
    ('v9-relocalization-gazebo-isaac-20261203/lookup-fix', None, 'relocalize_0.6'),
    ('v9-relocalize-trigger-20261203', None, 'relocalize_0.8'),
]
SCENARIOS = {os.path.basename(p)[:-5]: p for p in glob.glob(os.path.join(EVIDENCE, 'v9-*', '*.yaml'))}


def window(condition):
    faults = [f for relay in yaml.safe_load(open(SCENARIOS[condition]))['relays'] for f in relay['faults']]
    return min(f.get('start_s', 0.) for f in faults), max(f.get('end_s', math.inf) for f in faults)


def errors(bag, samples):
    """(t, metres, degrees) at STEP_S intervals of truth time where an estimate exists."""
    map_odom, odom_base = transforms(bag)
    if not map_odom or not odom_base:
        return []
    mo_t, ob_t = [m[0] for m in map_odom], [o[0] for o in odom_base]
    out, last = [], -math.inf
    for s in samples:
        t = s['stamp_s']
        if t - last < STEP_S:
            continue
        i, j = bisect_right(mo_t, t) - 1, bisect_right(ob_t, t) - 1
        if i < 0 or j < 0 or t - ob_t[j] > .5:
            continue
        last = t
        m, o = map_odom[i], odom_base[j]
        c, n = math.cos(m[3]), math.sin(m[3])
        x, y, yaw = m[1] + c * o[1] - n * o[2], m[2] + n * o[1] + c * o[2], m[3] + o[3]
        out.append((t, math.hypot(x - s['x'], y - s['y']),
                    abs(math.degrees(math.remainder(yaw - s['yaw'], 2 * math.pi)))))
    return out


def recovery(series, end):
    good = [(t, d <= GOOD_M and a <= GOOD_DEG) for t, d, a in series if t >= end]
    for k, (t, ok) in enumerate(good):
        if not ok:
            continue
        held = [g for tt, g in good[k:] if tt <= t + HOLD_S]
        if all(held) and good[-1][0] >= t + HOLD_S:
            return round(t - end, 2)
    return None


def main():
    rows = []
    for folder, backend, mode in ROUNDS:
        for report in sorted(glob.glob(os.path.join(RUNTIME, folder, '*_seed[0-9].json'))):
            name = os.path.basename(report)[:-5]
            stem = name.rsplit('_seed', 1)[0]
            first = stem.split('_')[0]
            sim = first if first in BACKENDS else backend
            condition = stem[len(first) + 1:] if first in BACKENDS else stem
            if condition not in SCENARIOS or not os.path.isdir(report + '.tf.bag'):
                continue
            mode_here = mode
            if mode.startswith('relocalize') and condition in ('wheel-bias', 'wheel-dropout'):
                mode_here = 'amcl'           # the Isaac wheel strata ran the monitor only
            start, end = window(condition)
            series = errors(report + '.tf.bag', json.load(open(report + '.trace.json'))['samples'])
            if not series:
                continue
            def peak(a, b):
                part = [(d, g) for t, d, g in series if a <= t < b]
                return (round(max(d for d, _ in part), 3), round(max(g for _, g in part), 1)) if part else None
            passed = json.load(open(report)).get('passed')
            rows.append(dict(round=folder, run=name, backend=sim, mode=mode_here, condition=condition,
                             window_s=[start, end], passed=passed,
                             before=peak(-math.inf, start), during=peak(start, end), after=peak(end, math.inf),
                             recovery_s=recovery(series, end), recorded_until_s=round(series[-1][0], 1)))
            print(json.dumps(rows[-1]), file=sys.stderr, flush=True)
    json.dump(dict(scope='Estimate error against truth from TF bags; recovery = error within %.2f m and %.0f deg '
                         'for %.0f s after the fault window' % (GOOD_M, GOOD_DEG, HOLD_S), runs=rows),
              sys.stdout, indent=1)


if __name__ == '__main__':
    main()
