#!/usr/bin/env python3
"""Where generated_hills unloads a diamond stance (drive wheels left/right, casters front/back).

The stance rests on four points. When the casters' midpoint is higher than the
drive wheels' midpoint by more than the caster clearance, the casters carry the
robot and the drive wheels lose their load. This prints, per robot and heading,
the stretches of the straight line where that happens on the generated surface
(bilinear, and both triangle splits of each cell), next to where each simulator
stopped (``along_line_m`` in the reports).
"""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[3]
sys.path.insert(0, str(WORKSPACE / 'scripts'))
sys.path.insert(0, str(WORKSPACE / 'src' / 'robot_lab_utils'))
from terrain_support_probe import expected_height  # noqa: E402
from robot_lab_utils.terrain_generator import build, terrain_root  # noqa: E402

# caster offset along x, drive-wheel offset along y, caster clearance above the wheel contact plane (m)
STANCES = dict(bumperbot=(.0475, .0701, .0005), labbot=(.12, .15, 0.))


def zones(points, step):
    out, start = [], None
    for i, (s, hit) in enumerate(points):
        if hit and start is None:
            start = s
        if start is not None and (not hit or i == len(points) - 1):
            out.append((round(start, 2), round(s if hit else points[i - 1][0], 2)))
            start = None
    return out


def main():
    folder = terrain_root() / 'generated_hills'
    manifest = json.loads((folder / 'manifest.json').read_text())
    _, _, heights = build(manifest['inputs'])
    n, size = manifest['inputs']['samples'], manifest['inputs']['size_m']
    cell = size / n

    def triangle(x, y, split):
        col, row = (x + size / 2) / cell - .5, (size / 2 - y) / cell - .5
        c0, r0 = int(math.floor(col)), int(math.floor(row))
        fc, fr = col - c0, row - r0
        a, b, c, d = heights[r0, c0], heights[r0, c0 + 1], heights[r0 + 1, c0], heights[r0 + 1, c0 + 1]
        if split == 0:
            return a + fc * (b - a) + fr * (d - b) if fc >= fr else a + fr * (c - a) + fc * (d - c)
        return a + fc * (b - a) + fr * (c - a) if fc + fr <= 1 else d + (1 - fc) * (c - d) + (1 - fr) * (b - d)

    surfaces = dict(bilinear=lambda x, y: expected_height(manifest, heights, x, y),
                    split_a=lambda x, y: triangle(x, y, 0), split_b=lambda x, y: triangle(x, y, 1))
    step = .05
    for robot, (cx, wy, clearance) in STANCES.items():
        drives = json.loads((HERE / (robot + '.json')).read_text())['drives']
        for heading in (0, 90, 225, 315):
            yaw = math.radians(heading)
            c, s = math.cos(yaw), math.sin(yaw)
            stops = {k.split('/')[0]: drives[k]['along_line_m'] for k in drives
                     if k.endswith('/%d' % heading) and not k.startswith('flat') and 'along_line_m' in drives[k]}
            print('%s %d°  stopped along the line at %s' % (robot, heading, stops))
            for name, h in surfaces.items():
                points = []
                for i in range(int(8 / step) + 1):
                    t = i * step
                    x, y = t * c, t * s
                    casters = h(x + cx * c, y + cx * s) + h(x - cx * c, y - cx * s)
                    wheels = h(x - wy * s, y + wy * c) + h(x + wy * s, y - wy * c)
                    points.append((t, (casters - wheels) / 2 > clearance))
                print('    %-8s drive wheels unloaded over %s' % (name, zones(points, step)))


if __name__ == '__main__':
    main()
