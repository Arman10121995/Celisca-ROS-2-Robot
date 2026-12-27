"""The two-room fetch lab keeps the parent tables and block and maps its doorway (R5.9)."""
import pathlib
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from PIL import Image

MAPS = pathlib.Path(__file__).resolve().parents[1] / 'maps'
PARENT, ROOMS = MAPS / 'mobile_fetch_lab', MAPS / 'mobile_fetch_lab_rooms'
MOVED = {'ground_plane': '0 2 -0.05 0 0 0', 'drop_table': '0 4.6 0.25 0 0 0'}


def _models(folder, poses=None):
    world = ET.parse(folder / 'worlds' / (folder.name + '.world')).getroot().find('world')
    for element in world.iter():       # the generator re-indents the copied models
        element.text = (element.text or '').strip() or None
        element.tail = None
    models = {model.get('name'): model for model in world.findall('model')}
    for name, pose in (poses or {}).items():
        models[name].find('pose').text = pose
    return {name: ET.tostring(model) for name, model in models.items()}


def _grid():
    meta = yaml.safe_load((ROOMS / 'maps/map.yaml').read_text())
    return np.array(Image.open(ROOMS / 'maps' / meta['image'])) == 0, meta


def _cell(meta, grid, x, y):
    ox, oy, _ = meta['origin']
    return grid[grid.shape[0] - 1 - int((y - oy) / meta['resolution']), int((x - ox) / meta['resolution'])]


def test_only_the_floor_and_drop_table_moved():
    parent, rooms = _models(PARENT, MOVED), _models(ROOMS)
    assert {name: rooms[name] for name in parent} == parent
    assert set(rooms) - set(parent) == {
        'wall_south', 'wall_north', 'wall_west', 'wall_east', 'partition_west', 'partition_east', 'pillar', 'cabinet'}


def test_grid_maps_both_rooms_and_leaves_the_fetch_poses_free():
    grid, meta = _grid()
    assert grid.shape == (160, 160) and meta['origin'] == [-4.0, -2.0, 0.0]
    for x, y in ((0.7, -1.85), (0.7, 5.65), (-1.85, 1.9), (3.25, 1.9), (2.6, 4.9), (-1.55, 0.5), (1.6, 0.0), (0.0, 4.6)):
        assert _cell(meta, grid, x, y)
    # Spawn, the Stretch 3 fetch standoffs and TIAGo's turn before the drop table.
    for x, y in ((0.0, 0.0), (0.95, -0.58), (0.95, 0.02), (0.43, 3.95), (1.03, 3.95), (0.45, 3.23)):
        assert not _cell(meta, grid, x, y)


def test_the_doorway_is_the_only_way_between_the_rooms():
    grid, meta = _grid()
    row = [_cell(meta, grid, x, 2.1) for x in np.arange(-1.775, 3.2, 0.05)]
    free = np.arange(-1.775, 3.2, 0.05)[~np.array(row)]
    assert len(free) == 20 and abs(free.min() + 0.875) < 1e-6 and abs(free.max() - 0.075) < 1e-6
    # The straight drive from the pickup to the drop standoff meets the wall.
    x = 0.95 + (0.43 - 0.95) * (2.1 - 0.02) / (3.95 - 0.02)
    assert _cell(meta, grid, x, 2.1)
