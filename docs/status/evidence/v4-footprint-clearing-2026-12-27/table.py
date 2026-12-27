#!/usr/bin/env python3
"""Compare the missions without (off) and with (on) the footprint layer.

usage: table.py ROUND_DIR [set set]   (sets are subfolders, default off on)
"""
import json
import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt, map_coordinates
import yaml

TERRAIN = Path('/workspace/molar/robot_lab_runtime/terrain')
# length and width of the body that has to stay clear of obstacles
BODY = {'unitree_b2': (1.10, 0.50), 'unitree_go2': (0.80, 0.40), 'unitree_a1': (0.60, 0.40), 'unitree_g1_29dof': (0.60, 0.60)}
FINER = 4
_worlds = {}


def world(name):
    """Return room(x, y, yaw, body) and ground(x, y) of a generated terrain."""
    if name in _worlds:
        return _worlds[name]
    folder = TERRAIN / name
    info = yaml.safe_load((folder / 'maps' / 'map.yaml').read_text())
    grey = np.array(Image.open(folder / 'maps' / info['image']).convert('L'), float)[::-1]
    blocked = np.kron((255 - grey) / 255 > info['occupied_thresh'], np.ones((FINER, FINER), bool))
    cell = info['resolution'] / FINER
    signed = (distance_transform_edt(~blocked) - distance_transform_edt(blocked)) * cell
    elevation = json.loads((folder / 'manifest.json').read_text())
    raster = np.array(Image.open(folder / 'worlds' / f'{name}.png')).astype(float)[::-1]
    raster *= elevation['elevation']['max_m'] / raster.max()
    polygon = np.array(elevation['datum']['polygon_m'])
    low, size = polygon.min(0), np.ptp(polygon, 0)

    def room(x, y, yaw, body):
        u, v = np.meshgrid(np.linspace(-body[0] / 2, body[0] / 2, 23), np.linspace(-body[1] / 2, body[1] / 2, 11))
        px = x + u * math.cos(yaw) - v * math.sin(yaw)
        py = y + u * math.sin(yaw) + v * math.cos(yaw)
        row = ((py - info['origin'][1]) / cell).astype(int).clip(0, signed.shape[0] - 1)
        column = ((px - info['origin'][0]) / cell).astype(int).clip(0, signed.shape[1] - 1)
        return signed[row, column].min()

    def ground(x, y):
        row = (y - low[1]) / size[1] * raster.shape[0] - .5
        column = (x - low[0]) / size[0] * raster.shape[1] - .5
        return map_coordinates(raster, [row, column], order=1, mode='nearest')

    _worlds[name] = room, ground
    return _worlds[name]


def mission(path):
    """Return one mission's result, smallest true room to blocked cells and lowest body height."""
    report = json.loads(path.read_text())
    steps = {k: v for k, v in (report.get('steps') or {}).items() if isinstance(v, dict)}
    result = {'passed': bool(report.get('passed')), 'aborted': sum(v.get('outcome') == 'aborted' for v in steps.values()),
              'errors': [steps.get(k, {}).get('final_error_truth_m') for k in ('resume_a', 'near_obstacle_b')],
              'stop': steps.get('cancel_a', {}).get('stop_sim_s'), 'room': None, 'height': None, 'fell': None}
    trace = path.with_name(path.name + '.trace.json')
    if trace.is_file() and trace.stat().st_size:
        samples = json.loads(trace.read_text())['samples']
        robot = next(name for name in BODY if path.name.startswith(name))
        map_name = 'generated_hills_legged' if 'generated_hills_legged' in path.name else 'generated_hills'
        room, ground = world(map_name)
        p = np.array([(s['x'], s['y'], s['z'], s['yaw']) for s in samples])
        height = p[:, 2] - ground(p[:, 0], p[:, 1])
        result['room'] = min(room(x, y, yaw, BODY[robot]) for x, y, _, yaw in p[::5])
        result['height'] = float(height.min())
        result['fell'] = bool(height.min() < .5 * np.median(height))
    return result


def main():
    folder = Path(sys.argv[1])
    sets = sys.argv[2:] or ['off', 'on']
    print('| Mission | Set | Passed | Aborted goals | Error A / B (m) | Stop (s) | Least room (m) | Lowest body (m) |')
    print('|---|---|---|---|---|---|---|---|')
    total = {name: [] for name in sets}
    paths = sorted({p.name for name in sets for p in (folder / name).glob('*_generated_*.json')
                    if not p.name.endswith('.trace.json')})
    text = lambda value: '-' if value is None else f'{value:.2f}'
    for name in paths:
        for group in sets:
            path = folder / group / name
            if not path.is_file() or not path.stat().st_size:
                print(f'| {path.stem} | {group} | no report | | | | | |')
                continue
            r = mission(path)
            total[group].append(r)
            print(f"| {path.stem} | {group} | {'yes' if r['passed'] else 'no'} | {r['aborted']} | "
                  f"{' / '.join(text(e) for e in r['errors'])} | {text(r['stop'])} | {text(r['room'])} | "
                  f"{text(r['height'])}{' fell' if r['fell'] else ''} |")
    print()
    for group, runs in total.items():
        rooms = [r['room'] for r in runs if r['room'] is not None]
        print(f"{group}: {sum(r['passed'] for r in runs)} of {len(runs)} passed, {sum(r['aborted'] for r in runs)} aborted goals, "
              f"{sum(bool(r['fell']) for r in runs)} falls, least room median {text(float(np.median(rooms)) if rooms else None)}")


if __name__ == '__main__':
    main()
