"""A generated arena's map draws each obstacle where its world puts it."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))

from box_occupancy import build_occupancy, cell_span  # noqa: E402

ARENAS = ('aerial_course', 'aerial_indoor', 'gait_low_relief_room', 'gait_rough_relief_room', 'nav_dynamic',
          'nav_empty', 'nav_maze', 'nav_narrow_passage', 'nav_obstacle', 'nav_sensor_degraded', 'nav_warehouse',
          'terrain_rough', 'terrain_stairs', 'terrain_stairs_low', 'terrain_stepping_stones')


def test_cell_span_covers_the_cells_whose_centre_is_inside():
    assert cell_span(1., 1.5, 0., .05, 100) == (20, 29)
    assert cell_span(1.02, 1.48, 0., .05, 100) == (20, 29)
    assert cell_span(1.03, 1.47, 0., .05, 100) == (21, 28)
    assert cell_span(1.03, 1.035, 0., .05, 100) == (20, 20)  # a thin box stays on the map
    assert cell_span(-9., 9., 0., .05, 100) == (0, 99)


def boxes_of(world):
    for model in world.iter('model'):
        link = model.find('link')
        for collision in model.iter('collision'):
            size = collision.findtext('geometry/box/size')
            if not size:
                continue
            poses = [[float(v) for v in (text or '0 0 0 0 0 0').split()]
                     for text in (model.findtext('pose'), link.findtext('pose'), collision.findtext('pose'))]
            if any(abs(a) > 1e-6 for pose in poses for a in pose[3:]):
                continue
            yield [sum(pose[i] for pose in poses) for i in range(3)], [float(v) for v in size.split()]


@pytest.mark.parametrize('name', ARENAS)
def test_map_faces_match_world_faces(name):
    meta = yaml.safe_load((ROOT/f'maps/{name}/maps/map.yaml').read_text())
    grid = np.asarray(Image.open(ROOT/f'maps/{name}/maps'/meta['image']))[::-1] < 100
    scale, (left, bottom) = meta['resolution'], meta['origin'][:2]
    xs = left+(np.arange(grid.shape[1])+.5)*scale
    ys = bottom+(np.arange(grid.shape[0])+.5)*scale
    inside = np.zeros_like(grid)
    near = np.zeros_like(grid)
    count = 0
    world = ET.parse(ROOT/f'maps/{name}/worlds/{name}.world').getroot()
    for (x, y, z), (sx, sy, sz) in boxes_of(world):
        if z+sz/2 < .01:
            continue  # the floor
        count += 1
        dx, dy = abs(xs-x)-sx/2, abs(ys-y)-sy/2
        inside |= (dy < -1e-6)[:, None] & (dx < -1e-6)[None]
        near |= (dy < scale/2-1e-6)[:, None] & (dx < scale/2-1e-6)[None]
    assert count >= 4
    assert not (inside & ~grid).any(), 'obstacle missing from the map'
    assert not (grid & ~near).any(), 'map obstacle outside its box'


def test_generators_share_the_rasterizer():
    class Box:
        cx, cy, hx, hy = 1., -.5, .25, .1
    pgm, text = build_occupancy((-2., -1.), (3., 2.), [Box], .05)
    meta = yaml.safe_load(text)
    assert meta['origin'][:2] == [-3., -2.] and pgm.startswith(b'P5\n140 100\n255\n')
    grid = np.frombuffer(pgm[-14000:], np.uint8).reshape(100, 140)[::-1] == 0
    rows, cols = np.nonzero(grid)
    assert (cols.min(), cols.max(), rows.min(), rows.max()) == (75, 84, 28, 31)
