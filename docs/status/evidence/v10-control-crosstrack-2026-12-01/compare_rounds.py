#!/usr/bin/env python3
"""V10: split the Gazebo control round's cross-track rise (October 13 -> November 22) into its sources.

For every controller x seed bag of both rounds: cross-track RMS to the latest
plan (scripts/path_tracking_error.trial_errors), AMCL-vs-truth position error
at each /amcl_pose, plan turning per metre, /cmd_vel rate per simulated
second and the truth-sample rate.  The plan is in the map frame of AMCL's
estimate while cross-track is measured from truth, so localization error
enters the cross-track figure directly.

  compare_rounds.py <october-dir> <november-dir> --out compare.json
"""
import argparse
import bisect
import glob
import json
import math
import os
import sqlite3
import sys

import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..', '..', 'scripts'))
from path_tracking_error import trial_errors  # noqa: E402


def read(bag):
    db = sqlite3.connect(glob.glob(os.path.join(bag, '*.db3'))[0])
    topics = {i: (n, get_message(t)) for i, n, t in db.execute('select id, name, type from topics')}
    out = {}
    for tid, data in db.execute('select topic_id, data from messages order by timestamp'):
        name, cls = topics[tid]
        if name in ('/odom/ground_truth', '/amcl_pose', '/plan', '/cmd_vel'):
            out.setdefault(name, []).append(deserialize_message(data, cls))
    return out


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def trial(bag):
    m = read(bag)
    truth = [(stamp(o.header), o.pose.pose.position.x, o.pose.pose.position.y) for o in m.get('/odom/ground_truth', [])]
    tt = [t[0] for t in truth]
    loc = []
    for a in m.get('/amcl_pose', []):
        t = stamp(a.header)
        i = bisect.bisect_left(tt, t)
        if 0 < i < len(truth) and truth[i][0] - t < .1:
            loc.append(math.dist((a.pose.pose.position.x, a.pose.pose.position.y), truth[i][1:]))
    turn = []
    for plan in m.get('/plan', []):
        xy = np.array([[p.pose.position.x, p.pose.position.y] for p in plan.poses])
        if len(xy) < 3:
            continue
        seg = np.diff(xy, axis=0)
        length = np.linalg.norm(seg, axis=1).sum()
        heading = np.unwrap(np.arctan2(seg[:, 1], seg[:, 0]))
        if length > .5:
            turn.append(float(np.abs(np.diff(heading)).sum() / length))
    span = (tt[-1] - tt[0]) if len(tt) > 1 else float('nan')
    errors = trial_errors(bag)
    return dict(crosstrack_rms_cm=100 * float(np.sqrt(np.mean(np.square(errors)))) if len(errors) else None,
                amcl_error_rms_cm=100 * float(np.sqrt(np.mean(np.square(loc)))) if loc else None,
                plan_turn_rad_per_m=float(np.median(turn)) if turn else None,
                cmd_per_sim_s=len(m.get('/cmd_vel', [])) / span, truth_per_sim_s=len(truth) / span,
                plans=len(m.get('/plan', [])))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('october')
    parser.add_argument('november')
    parser.add_argument('--out', required=True)
    options = parser.parse_args()
    rows = {}
    for bag in sorted(glob.glob(os.path.join(options.november, '*_seed*.bag'))):
        name = os.path.basename(bag)[:-4]
        old = os.path.join(options.october, name + '.bag')
        if os.path.isdir(old):
            rows[name] = dict(october=trial(old), november=trial(bag))
    summary = {}
    for controller in sorted({n.rsplit('_seed', 1)[0] for n in rows}):
        part = [r for n, r in rows.items() if n.rsplit('_seed', 1)[0] == controller]
        summary[controller] = {round_: {k: float(np.median([p[round_][k] for p in part if p[round_][k] is not None]))
                                        for k in part[0][round_]} for round_ in ('october', 'november')}
    json.dump(dict(trials=rows, medians=summary), open(options.out, 'w'), indent=1)
    for controller, s in summary.items():
        o, n = s['october'], s['november']
        print('%-24s xtrack %.2f->%.2f cm | amcl err %.2f->%.2f cm | plan turn %.3f->%.3f rad/m | cmd %.1f->%.1f Hz | truth %.1f->%.1f Hz' % (
            controller, o['crosstrack_rms_cm'], n['crosstrack_rms_cm'], o['amcl_error_rms_cm'], n['amcl_error_rms_cm'],
            o['plan_turn_rad_per_m'], n['plan_turn_rad_per_m'], o['cmd_per_sim_s'], n['cmd_per_sim_s'],
            o['truth_per_sim_s'], n['truth_per_sim_s']))


if __name__ == '__main__':
    main()
