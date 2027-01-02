#!/usr/bin/env python3
"""judge.py RUN_FOLDER: count strict passes per stage and measure the room between the robot's outline and the blocks.

A mission passes if it reaches both goals within 0.25 m of the true position
and stops within 1 s after the cancelled goal.  The room is measured on the
map at the robot's true poses; 0 means that the outline touches a map cell.
"""
import glob
import json
import math
import os
import sqlite3
import sys

import cv2
import numpy as np
import yaml
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message

MAP = 'src/robot_lab_maps/maps/nav_obstacle/maps/map.yaml'
CELLS = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'cells.txt')
with open('src/robot_lab_navigation/config/robots/unitree_go2.yaml') as stream:
    FOOTPRINT = yaml.safe_load(yaml.safe_load(stream)['local_costmap']['local_costmap']['ros__parameters']['footprint'])
FRONT, SIDE = FOOTPRINT[0]
REAR = FOOTPRINT[2][0]


def blocks():
    with open(MAP) as stream:
        info = yaml.safe_load(stream)
    image = cv2.imread(MAP.replace('map.yaml', info['image']), cv2.IMREAD_GRAYSCALE)
    rows, columns = np.nonzero(image < 90)
    step, (left, bottom) = info['resolution'], info['origin'][:2]
    return np.c_[left + (columns + .5) * step, bottom + (image.shape[0] - rows - .5) * step], step


def room(report, occupied, step):
    """Return the least distance from the outline to a map cell, or NaN without a recording."""
    least = math.nan
    for path in glob.glob(report + '.tf.bag/*.db3'):
        rows = sqlite3.connect(path).execute(
            "select data from messages where topic_id in (select id from topics where name = '/odom/ground_truth') "
            'order by timestamp').fetchall()
        for (raw,) in rows[::5]:
            pose = deserialize_message(raw, Odometry).pose.pose
            q = pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
            d = occupied - [pose.position.x, pose.position.y]
            d = d[np.hypot(*d.T) < 1.5]
            if not len(d):
                continue
            along = d @ [math.cos(yaw), math.sin(yaw)]
            across = d @ [-math.sin(yaw), math.cos(yaw)]
            gap = np.hypot(np.maximum(0, np.maximum(along - FRONT, REAR - along)), np.maximum(0, abs(across) - SIDE))
            least = np.nanmin([least, max(0., gap.min() - step / 2)])
    return least


def main():
    folder = sys.argv[1]
    occupied, step = blocks()
    counts = {}
    with open(CELLS) as stream:
        cells = [line.split() for line in stream]
    for stage in ('before', 'after'):
        for kind, robot, simulator, seed, *_ in cells:
            if (stage, kind) == ('before', 'ordinary'):
                continue
            name = f'{robot}_{simulator}_nav_obstacle_seed{seed}'
            report = f'{folder}/{stage}/{name}.json'
            count = counts.setdefault((kind, robot, simulator, stage), [0, 0])
            count[1] += 1
            try:
                with open(report) as stream:
                    data = json.load(stream)
                steps = data['steps']
                stop = steps['cancel_a']['stop_sim_s']
            except (OSError, ValueError, KeyError) as error:
                print(f'{stage:6} {name:45} NO RESULT {error!r}')
                continue
            goals = [steps.get(key) or {} for key in ('resume_a', 'near_obstacle_b')]
            errors = [goal.get('final_error_truth_m', math.inf) for goal in goals]
            passed = bool(data['passed'] and stop is not None and stop < 1. and max(errors) <= .25)
            count[0] += passed
            with open(report + '.launch.log', errors='replace') as stream:
                turns = stream.read().count('Goal beside an obstacle')
            print(f'{stage:6} {name:45} {"pass" if passed else "FAIL"}  errors {errors[0]:.3f} {errors[1]:.3f} m, '
                  f'B {goals[1].get("outcome")}, turns {turns}, room {room(report, occupied, step):.3f} m')
    for key, (passed, total) in sorted(counts.items()):
        print(*key, f'{passed} of {total}')


if __name__ == '__main__':
    main()
