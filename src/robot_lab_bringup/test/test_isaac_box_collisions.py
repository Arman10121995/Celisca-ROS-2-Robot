from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, str(Path(__file__).parents[2] / 'robot_lab_isaac/python'))
pytest.importorskip('rclpy')


def finger(tmp_path, prefix=''):
    """A finger link whose mesh is one triangle spanning 10 x 20 x 50 mm."""
    mesh = tmp_path / 'finger.stl'
    mesh.write_bytes(bytes(80) + struct.pack('<I12fH', 1, 0, 0, 1, 0, 0, 0, -.01, .02, 0, 0, .01, .05, 0))
    return ('<robot name="r"><link name="left.pad"><visual><geometry><mesh filename="%s"/></geometry></visual><collision>'
            '<origin xyz="0 0 0.1"/><geometry><mesh filename="%s"/></geometry></collision></link></robot>'
            % ((prefix + str(mesh),) * 2))


@pytest.mark.parametrize('prefix', ['', 'file://'])
def test_named_links_collide_as_boxes_and_keep_their_look(tmp_path, prefix):
    from robot_lab_isaac.isaac_spawner import _box_collisions, _usd_names
    text, names = _usd_names(finger(tmp_path, prefix), ['0'])
    link = ET.fromstring(_box_collisions({'isaac_box_collisions': ['left.pad']}, text, names)).find('link')
    assert link.get('name') == 'left_pad' and link.find('visual/geometry/mesh') is not None
    size = [float(v) for v in link.find('collision/geometry/box').get('size').split()]
    centre = [float(v) for v in link.find('collision/origin').get('xyz').split()]
    assert size == pytest.approx([.01, .02, .05]) and centre == pytest.approx([-.005, .01, .125])


def test_without_the_setting_the_description_is_unchanged(tmp_path):
    from robot_lab_isaac.isaac_spawner import _box_collisions
    text = finger(tmp_path)
    assert _box_collisions({}, text, {}) is text


@pytest.mark.parametrize('links', ['left.pad', [1], None])
def test_the_setting_must_list_names(tmp_path, links):
    from robot_lab_isaac.isaac_spawner import _box_collisions
    with pytest.raises(ValueError, match='isaac_box_collisions'):
        _box_collisions({'isaac_box_collisions': links}, finger(tmp_path), {})


def test_an_unknown_link_is_refused(tmp_path):
    from robot_lab_isaac.isaac_spawner import _box_collisions
    with pytest.raises(ValueError, match='no mesh collision'):
        _box_collisions({'isaac_box_collisions': ['thumb']}, finger(tmp_path), {})
