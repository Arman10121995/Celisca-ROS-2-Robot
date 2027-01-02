#!/usr/bin/env python3
"""Pick goals 0.3 m beside an obstacle that the robot reaches while facing it.

Goal A lies 2 m straight out from the obstacle, so the route to goal B runs
at a right angle to its edge.  Prints the lines of cells.txt.
"""
import argparse
import math

import cv2
import numpy as np
import yaml

MAP = 'src/robot_lab_maps/maps/nav_obstacle/maps/map.yaml'
FRONT, REAR, SIDE = .36, -.33, .18  # the Go2's footprint
START = -7., -7.  # where the mission starts on this map


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goals', type=int, default=6)
    parser.add_argument('--seed', type=int, default=102)
    parser.add_argument('--spacing', type=float, default=2.5, help='least distance between two goals B (m)')
    args = parser.parse_args()
    with open(MAP) as stream:
        info = yaml.safe_load(stream)
    image = cv2.imread(MAP.replace('map.yaml', info['image']), cv2.IMREAD_GRAYSCALE)
    step, (left, bottom) = info['resolution'], info['origin'][:2]
    clearance = cv2.distanceTransform((image > 250).astype(np.uint8), cv2.DIST_L2, 5) * step
    rows, columns = np.nonzero(image < 90)
    occupied = np.c_[left + (columns + .5) * step, bottom + (image.shape[0] - rows - .5) * step]
    # Places the robot reaches from its start.
    _, parts = cv2.connectedComponents((clearance > .4).astype(np.uint8))

    def cell(x, y):
        return int(image.shape[0] - (y - bottom) / step), int((x - left) / step)

    def inside(x, y):
        row, column = cell(x, y)
        return 0 <= row < image.shape[0] and 0 <= column < image.shape[1]

    def fits(x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        d = occupied - [x, y]
        along, across = d @ [c, s], d @ [-s, c]
        return not np.any((along < FRONT) & (along > REAR) & (abs(across) < SIDE))

    start = parts[cell(*START)]
    found = []
    candidates = np.argwhere(abs(clearance - .30) < .026)
    for row, column in np.random.default_rng(args.seed).permutation(candidates):
        x, y = left + (column + .5) * step, bottom + (image.shape[0] - row - .5) * step
        near = occupied[np.argmin(np.hypot(*(occupied - [x, y]).T))]
        out = math.atan2(y - near[1], x - near[0])
        if abs(math.remainder(out, math.pi / 2)) > .02:
            continue  # only straight edges
        ax, ay = x + 2. * math.cos(out), y + 2. * math.sin(out)
        if not inside(ax, ay) or parts[cell(ax, ay)] != start or start == 0:
            continue
        line = [(x + t * math.cos(out), y + t * math.sin(out)) for t in np.arange(.5, 2.01, .1)]
        if min(clearance[cell(*p)] for p in line) < .5 or math.hypot(ax - START[0], ay - START[1]) < 1.:
            continue
        if fits(x, y, out + math.pi) or not fits(x, y, out + math.pi / 2):
            continue
        if any(math.hypot(x - b[2], y - b[3]) < args.spacing for b in found):
            continue
        found.append((ax, ay, x, y))
        if len(found) == args.goals:
            break
    for number, goals in enumerate(found, 1):
        print(number, *(f'{value:.3f}' for value in goals))


if __name__ == '__main__':
    main()
