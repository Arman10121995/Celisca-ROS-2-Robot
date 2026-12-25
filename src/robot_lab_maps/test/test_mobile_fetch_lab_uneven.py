"""The uneven fetch lab changes only the ground between the tables and the drop table's place (R5.9)."""
import pathlib
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image

MAPS = pathlib.Path(__file__).resolve().parents[1] / 'maps'
PARENT, UNEVEN = MAPS / 'mobile_fetch_lab', MAPS / 'mobile_fetch_lab_uneven'


def _models(folder):
    world = ET.parse(folder / 'worlds' / (folder.name + '.world')).getroot().find('world')
    for element in world.iter():       # the generator re-indents the copied models
        element.text = (element.text or '').strip() or None
        element.tail = None
    return {model.get('name'): model for model in world.findall('model')}


def _heights():
    pixels = np.array(Image.open(UNEVEN / 'worlds/terrain.png')).astype(float)
    sx, sy, sz = map(float, _models(UNEVEN)['terrain'].find('.//heightmap/size').text.split())
    heights = pixels / pixels.max() * sz
    rows, cols = heights.shape
    y = 2. + sy / 2 - (np.arange(rows) + .5) * sy / rows      # row 0 is +y; the model stands at y = 2
    return heights, y, sx / cols, sy / rows


def test_only_the_ground_and_the_drop_table_differ():
    parent, uneven = _models(PARENT), _models(UNEVEN)
    for name in ('pickup_table', 'fetch_block'):
        assert ET.tostring(parent[name]) == ET.tostring(uneven[name])
    before, after = (list(map(float, m['drop_table'].find('pose').text.split())) for m in (parent, uneven))
    assert np.allclose(np.subtract(after, before), [0., 2., 0., 0., 0., 0.])


def test_ground_is_level_at_both_docks_and_uneven_between():
    heights, y, dx, dy = _heights()
    band = (y > .7) & (y < 2.5)
    assert np.ptp(heights[~band]) < 1e-3
    assert np.isclose(np.ptp(heights), .035, atol=1e-3)
    grade = np.degrees(np.arctan(np.hypot(*np.gradient(heights, dy, dx))))
    assert 3. < grade.max() < 4.
