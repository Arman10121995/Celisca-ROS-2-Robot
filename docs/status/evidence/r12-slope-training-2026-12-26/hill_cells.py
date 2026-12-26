#!/usr/bin/env python3
"""Print "sim map seed ax ay bx by" for the goal pairs of earlier hill rounds, so two policies meet the same goals.

usage: hill_cells.py b2|go2|a1
"""
import json
from pathlib import Path
import sys

RESULTS = Path(__file__).resolve().parents[1] / 'v4-terrain-nav-moe-2026-12-25' / 'results'
# robot: (round the goals come from, simulator they were drawn in, map, simulators to run)
ROUNDS = {
    'b2': [('round33', 'mujoco', 'generated_hills_legged', ('mujoco', 'isaac'))],
    'go2': [('round30a', 'mujoco', 'generated_hills_legged', ('mujoco', 'gazebo'))],
    'a1': [('round17', 'mujoco', 'generated_hills_legged', ('mujoco', 'isaac')),
           ('round33', 'mujoco', 'generated_hills', ('mujoco',))]}


def main():
    robot = sys.argv[1]
    for folder, drawn, map_name, simulators in ROUNDS[robot]:
        for path in sorted((RESULTS / folder).glob(f'unitree_{robot}_{drawn}_{map_name}_seed*.json')):
            report = json.loads(path.read_text())
            goals = [f'{value:.3f}' for key in ('goal_a', 'goal_b') for value in
                     (report[key]['x'], report[key]['y'])] if isinstance(report['goal_a'], dict) else \
                    [f'{value:.3f}' for key in ('goal_a', 'goal_b') for value in report[key][:2]]
            for simulator in simulators:
                print(simulator, map_name, path.stem.rsplit('seed', 1)[1], *goals)


if __name__ == '__main__':
    main()
