"""The walled fetch lab keeps the parent tables and block and maps its walls (R5.9)."""
import pathlib
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from PIL import Image

MAPS = pathlib.Path(__file__).resolve().parents[1] / 'maps'
PARENT, WALLED = MAPS / 'mobile_fetch_lab', MAPS / 'mobile_fetch_lab_walled'


def _models(folder):
    world = ET.parse(folder / 'worlds' / (folder.name + '.world')).getroot().find('world')
    for element in world.iter():       # the generator re-indents the copied models
        element.text = (element.text or '').strip() or None
        element.tail = None
    return {model.get('name'): ET.tostring(model) for model in world.findall('model')}


def _grid(folder):
    meta = yaml.safe_load((folder / 'maps/map.yaml').read_text())
    return np.array(Image.open(folder / 'maps' / meta['image'])) == 0, meta


def _cell(meta, grid, x, y):
    ox, oy, _ = meta['origin']
    return grid[grid.shape[0] - 1 - int((y - oy) / meta['resolution']), int((x - ox) / meta['resolution'])]


def test_parent_models_are_unchanged():
    parent, walled = _models(PARENT), _models(WALLED)
    assert {name: walled[name] for name in parent} == parent
    assert set(walled) - set(parent) == {'wall_south', 'wall_north', 'wall_west', 'wall_east', 'pillar', 'cabinet'}


def test_walled_f100_keeps_short_block_and_identical_landmarks():
    parent = _models(MAPS / 'mobile_fetch_lab_f100')
    walled = _models(MAPS / 'mobile_fetch_lab_f100_walled')
    assert {name: walled[name] for name in parent} == parent
    tall = _models(WALLED)
    assert set(walled) == set(tall)
    assert {name for name in walled if walled[name] != tall[name]} == {'fetch_block'}


def test_grid_keeps_parent_cells_and_maps_the_room():
    parent, meta = _grid(PARENT)
    walled, walled_meta = _grid(WALLED)
    assert walled.shape == parent.shape and walled_meta['origin'] == meta['origin']
    assert (walled >= parent).all()
    for x, y in ((0.7, -1.85), (0.7, 3.65), (-1.85, 0.9), (3.25, 0.9), (2.6, 2.9), (-1.55, 0.5)):
        assert _cell(walled_meta, walled, x, y)
    # Spawn and the Stretch 3 fetch standoffs stay free.
    for x, y in ((0.0, 0.0), (0.95, -0.58), (0.95, 0.02), (0.43, 1.55), (1.01, 1.54)):
        assert not _cell(walled_meta, walled, x, y)
