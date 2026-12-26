"""The walled relief worlds keep the surface of the open ones and give the lidar something to map."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT.parent


@pytest.mark.parametrize('name,relief', [('gait_low_relief_room', .008), ('gait_rough_relief_room', .040)])
def test_room_world_model_and_map_agree(name, relief):
    mujoco = pytest.importorskip('mujoco')
    world = ET.parse(ROOT/f'maps/{name}/worlds/{name}.world').getroot().find('world')
    assert world.get('name') == name
    model = mujoco.MjModel.from_xml_path(str(ROOT/f'mjcf/{name}.xml'))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    meta = yaml.safe_load((ROOT/f'maps/{name}/maps/map.yaml').read_text())
    grid = np.asarray(Image.open(ROOT/f'maps/{name}/maps'/meta['image']))
    scale, (left, bottom) = meta['resolution'], meta['origin'][:2]

    def occupied(x, y):
        return grid[grid.shape[0]-1-int((y-bottom)/scale), int((x-left)/scale)] < 100

    def hit(x, y, angle):
        # Level ray at the lidar height, well above the relief.
        geom = np.zeros(1, np.int32)
        return mujoco.mj_ray(model, data, [x, y, .25], [np.cos(angle), np.sin(angle), 0.], None, 1, -1, geom)

    spawn = yaml.safe_load((SOURCE/'robot_lab_bringup/config/sim_maps.yaml').read_text())
    spawn = spawn.get('maps', spawn)[name]['spawn']
    assert not occupied(spawn['x'], spawn['y'])
    # Free ground for the largest gait footprint and its goal half a metre ahead.
    for x in np.arange(spawn['x']-.7, spawn['x']+1.3, .1):
        for y in np.arange(-.6, .61, .1):
            assert not occupied(x, y), (x, y)
    # Every direction returns, and the map holds the same surface the ray meets.
    ranges = []
    for angle in np.linspace(-np.pi, np.pi, 72, endpoint=False):
        distance = hit(spawn['x'], spawn['y'], angle)
        assert 0. < distance < 8.
        x, y = (spawn['x']+(distance+.02)*np.cos(angle), spawn['y']+(distance+.02)*np.sin(angle))
        assert any(occupied(x+i*scale, y+j*scale) for i in (-1, 0, 1) for j in (-1, 0, 1)), (angle, distance)
        ranges.append(distance)
    assert np.ptp(ranges) > 1.
    down = [mujoco.mj_ray(model, data, [x, y, 1.], [0., 0., -1.], None, 1, -1, np.zeros(1, np.int32))
            for x in np.arange(-1.8, .6, .04) for y in np.arange(-.6, .61, .04)]
    assert .3*relief < np.ptp(down) <= relief+1e-3
