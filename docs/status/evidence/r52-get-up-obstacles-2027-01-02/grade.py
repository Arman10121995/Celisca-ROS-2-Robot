#!/usr/bin/env python3
"""Get-up success against the grade where the robot ended: grade.py OFFLINE_FILE..."""
import re
import sys

import mujoco
import numpy as np

WORLD = '/workspace/molar/robot_lab_runtime/terrain/generated_hills_legged/mjcf/generated_hills_legged.xml'
REACH_M = 0.4                                           # half the width the grade is measured over
BINS = (0, 4, 7, 9, 11, 13, 16, 90)


def main():
    m = mujoco.MjModel.from_xml_path(WORLD)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)

    def ground(x, y):
        return 5 - mujoco.mj_ray(m, d, np.array([x, y, 5.]), np.array([0, 0, -1.]), None, 1, -1,
                                 np.zeros(1, np.int32))

    falls = []
    for path in sys.argv[1:]:
        for line in open(path):
            found = re.match(r'slope +\d+ (\S+) .*end \((\S+), (\S+)\)', line)
            if found:
                x, y = float(found[2]), float(found[3])
                rise = np.hypot(ground(x + REACH_M, y) - ground(x - REACH_M, y),
                                ground(x, y + REACH_M) - ground(x, y - REACH_M))
                falls.append((np.degrees(np.arctan(rise / 2 / REACH_M)), found[1] == 'up'))
    falls = np.array(falls)
    for low, high in zip(BINS, BINS[1:]):
        inside = falls[(falls[:, 0] >= low) & (falls[:, 0] < high)]
        print(f'{low:2d} to {high:2d} deg: up {int(inside[:, 1].sum())} of {len(inside)}')


if __name__ == '__main__':
    main()
