"""Heading error of the camera estimate in the receipts of arm_camera_pick_place_repeat.py.

For each move planned from the camera, compares the estimated heading of the cube with simulator
truth at the start of the move, modulo a quarter turn. Usage: camera_heading.py RECEIPT.json...
"""
import json
import math
import sys


def yaw(w, x, y, z):
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def quarter(angle):
    return (angle + 45) % 90 - 45


for path in sys.argv[1:]:
    receipt = json.load(open(path))
    errors, placed = [], []
    for move in receipt['moves']:
        result = move.get('result') or {}
        seen = result.get('perceived')
        if move.get('pose_source') != 'rgbd' or not seen or not result.get('trace'):
            continue
        truth = next(sample['object'] for sample in result['trace'] if sample.get('object'))
        errors.append(quarter(yaw(*seen['orientation_wxyz']) - yaw(*truth[3:])))
        placed.append(move.get('heading_error_deg') or 0.)
    if not errors:
        print(path, 'no camera moves')
        continue
    size = [abs(e) for e in errors]
    print(f"{path.split('/')[-1]:34s} passed {receipt.get('passed')} moves {len(size):2d} "
          f'camera heading error mean {sum(size) / len(size):.2f} max {max(size):.2f} deg, '
          f'placed heading error max {max(map(abs, placed)):.2f} deg')
