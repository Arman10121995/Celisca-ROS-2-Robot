#!/usr/bin/env python3
"""The README's rule 3 for the two laws' missions. Exit 0 if the exact law is adopted.  judge.py MISSIONS_DIR"""
import glob
import json
import math
import sqlite3
import sys
from pathlib import Path

from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

ROBOTS = ('unitree_go2', 'unitree_a1', 'unitree_b2', 'unitree_g1_29dof')
root, here = Path(sys.argv[1]), Path(__file__).resolve().parent


def strict(path):
    try:
        report = json.loads(path.read_text())
    except (OSError, ValueError):
        return False
    steps = report.get('steps', {})
    value = [(steps.get(step) or {}).get(key) for step, key in (
        ('resume_a', 'final_error_truth_m'), ('near_obstacle_b', 'final_error_truth_m'), ('cancel_a', 'stop_sim_s'))]
    return bool(report.get('passed')) and None not in value and value[0] <= .25 and value[1] <= .25 and value[2] < 1.


def fell(path):
    """The trunk tipped past 60 degrees."""
    for bag in glob.glob(f'{path}.tf.bag/*.db3'):
        rows = sqlite3.connect(bag).execute('select data from messages where topic_id in '
                                            '(select id from topics where name="/odom/ground_truth")')
        for (data,) in rows:
            q = deserialize_message(data, Odometry).pose.pose.orientation
            if 1-2*(q.x*q.x+q.y*q.y) < math.cos(math.radians(60)):
                return True
    return False


counts = {law: {robot: [0, 0] for robot in ROBOTS} for law in ('softened', 'exact')}
for line in (here/'cells.txt').read_text().split('\n'):
    if not line.strip():
        continue
    robot, world, seed = line.split()[:3]
    for law, per in counts.items():
        path = root/law/f'{robot}_pybullet_{world}_seed{seed}.json'
        passed, tipped = strict(path), fell(path)
        per[robot][0] += passed
        per[robot][1] += tipped
        print('%-9s %-58s %s%s' % (law, path.stem, 'pass' if passed else 'FAIL', ', fell' if tipped else ''))
total = {law: [sum(v[i] for v in per.values()) for i in (0, 1)] for law, per in counts.items()}
for robot in ROBOTS:
    print('%-18s passed %d -> %d, fell %d -> %d' % (robot, counts['softened'][robot][0], counts['exact'][robot][0],
                                                    counts['softened'][robot][1], counts['exact'][robot][1]))
print('all                passed %d -> %d, fell %d -> %d' % (total['softened'][0], total['exact'][0],
                                                            total['softened'][1], total['exact'][1]))
missing = sum(not (root/law/f'{robot}_pybullet_{world}_seed{seed}.json').is_file() for law in counts
              for robot, world, seed in (line.split()[:3] for line in (here/'cells.txt').read_text().splitlines()))
if missing:
    sys.exit(f'{missing} reports are missing: no verdict, softened law kept')
adopted = total['exact'][0] >= total['softened'][0] and all(
    counts['exact'][robot][0] >= counts['softened'][robot][0]-1
    and counts['exact'][robot][1] <= counts['softened'][robot][1] for robot in ROBOTS)
print('exact law adopted' if adopted else 'softened law kept')
sys.exit(not adopted)
