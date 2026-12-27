#!/usr/bin/env python3
"""Measure how many wall faces of a mesh world look away from the free space.

Gazebo's ODE cylinder-mesh and sphere-mesh tests skip a triangle whose normal
points away from the body, so a round robot sinks into a wall that is wound
the wrong way round. This tool slices the collision mesh at bumper height,
looks from free map cells in 16 directions and counts the first faces it sees
by the side they show.

    python3 src/robot_lab_maps/tools/check_wall_faces.py celisca_floor_1
"""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import yaml


MAPS = Path(__file__).resolve().parents[1] / 'maps'


def triangles(path):
    """Triangles (n, 3, 3) of a binary or ASCII STL, in the file's winding."""
    raw = path.read_bytes()
    count = int.from_bytes(raw[80:84], 'little')
    if len(raw) == 84 + 50 * count:
        row = np.dtype([('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2')])
        return np.frombuffer(raw, row, count, 84)['vertices'].astype(float)
    return np.array([line.split()[1:] for line in raw.decode('ascii').splitlines()
                     if line.strip().startswith('vertex')], float).reshape(-1, 3, 3)


def outline(faces, height):
    """Segments (n, 2, 2) where the faces cross a height, and their normals (n, 2)."""
    z = faces[:, :, 2] - height
    # A vertex exactly on the plane counts as above it, so each face gives 0 or 2 points.
    above = z >= 0
    crossing = above.any(1) & ~above.all(1)
    faces, z, above = faces[crossing], z[crossing], above[crossing]
    points = np.zeros((len(faces), 2, 2))
    found = np.zeros(len(faces), int)
    for a, b in ((0, 1), (1, 2), (2, 0)):
        rows = np.flatnonzero(above[:, a] != above[:, b])
        share = z[rows, a] / (z[rows, a] - z[rows, b])
        points[rows, found[rows]] = (faces[rows, a] + share[:, None] * (faces[rows, b] - faces[rows, a]))[:, :2]
        found[rows] += 1
    normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])[:, :2]
    return points, normals


def first_faces(origins, directions, points, normals, reach):
    """For each ray: +1 first face shows its front, -1 its back, 0 nothing in reach."""
    start, edge = points[:, 0], points[:, 1] - points[:, 0]
    seen = np.zeros(len(origins), int)
    for index, (origin, ray) in enumerate(zip(origins, directions)):
        across = ray[0] * edge[:, 1] - ray[1] * edge[:, 0]
        offset = start - origin
        with np.errstate(divide='ignore', invalid='ignore'):
            distance = (offset[:, 0] * edge[:, 1] - offset[:, 1] * edge[:, 0]) / across
            along = (offset[:, 0] * ray[1] - offset[:, 1] * ray[0]) / across
        hit = np.flatnonzero((distance > 1e-6) & (distance < reach) & (along >= 0) & (along <= 1))
        if not len(hit):
            continue
        # Doubled faces lie at one distance: a front among them stops the robot.
        near = hit[distance[hit] < distance[hit].min() + 1e-4]
        seen[index] = 1 if (normals[near] @ ray < 0).any() else -1
    return seen


def mesh_collisions(world):
    for collision in ET.parse(world).getroot().iter('collision'):
        mesh = collision.find('geometry/mesh')
        if mesh is not None:
            uri = mesh.findtext('uri').strip()
            prefix = 'package://robot_lab_maps/maps/'
            path = MAPS / uri[len(prefix):] if uri.startswith(prefix) else Path(uri.removeprefix('file://'))
            yield path, np.array((mesh.findtext('scale') or '1 1 1').split(), float)


def check(name, world=None, heights=(.03, .06, .15), cells=400, reach=1.0, seed=1):
    directory = MAPS / name
    from PIL import Image
    grid = yaml.safe_load((directory / 'maps/map.yaml').read_text())
    pixels = np.flipud(np.asarray(Image.open(directory / 'maps' / grid['image']).convert('L')))
    resolution, origin = grid['resolution'], np.array(grid['origin'][:2])
    # Look only from cells near something drawn; the middle of a room sees nothing in reach.
    rows, columns = np.nonzero(pixels > 250)
    pick = np.random.default_rng(seed).choice(len(rows), min(len(rows), 6 * cells), replace=False)
    places = origin + (np.column_stack((columns, rows))[pick] + .5) * resolution
    angles = np.arange(16) * np.pi / 8
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    faces = np.concatenate([triangles(path) * scale for path, scale in
                            mesh_collisions(world or directory / f'worlds/{name}.world')])
    report = dict(world=name, triangles=len(faces), heights=[])
    for height in heights:
        points, normals = outline(faces, height)
        front = back = 0
        used = 0
        for place in places:
            close = np.abs(points - place).min(1).max(1) < reach
            if not close.any():
                continue
            seen = first_faces(np.repeat(place[None], 16, 0), rays, points[close], normals[close], reach)
            front += int((seen > 0).sum())
            back += int((seen < 0).sum())
            used += 1
            if used == cells:
                break
        report['heights'].append(dict(height_m=height, front=front, back=back,
                                      back_share=round(back / max(1, front + back), 4)))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('maps', nargs='+')
    parser.add_argument('--world', type=Path, help='World file to measure instead of the map\'s own')
    parser.add_argument('--cells', type=int, default=400)
    options = parser.parse_args()
    for name in options.maps:
        print(json.dumps(check(name, options.world, cells=options.cells)))


if __name__ == '__main__':
    main()
