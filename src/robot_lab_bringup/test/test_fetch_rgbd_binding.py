"""mobile_fetch_lab's declared RGB-D box matches its world (R5.9 camera object poses)."""
import colorsys
import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from robot_lab_utils.rgbd_boxes import bindings

MAP = Path(__file__).resolve().parents[2] / 'robot_lab_maps' / 'maps' / 'mobile_fetch_lab'


def _world_boxes():
    root = ET.parse(MAP / 'worlds' / 'mobile_fetch_lab.world').getroot()
    result = {}
    for model in root.iter('model'):
        visual = next(model.iter('visual'))
        size = [float(v) for v in visual.find('geometry/box/size').text.split()]
        colour = [float(v) for v in visual.find('material/diffuse').text.split()[:3]]
        result[model.get('name')] = (size, colour)
    return result


def _opencv_hsv(rgb):
    h, s, v = colorsys.rgb_to_hsv(*rgb)
    return [round(h * 179), round(s * 255), round(v * 255)]


def _inside(hsv, binding):
    return all(lo <= value <= hi for value, lo, hi in zip(hsv, binding['hsv_low'], binding['hsv_high']))


def test_binding_names_a_loose_world_box_of_its_size_and_colour():
    boxes = _world_boxes()
    declared = bindings(yaml.safe_load((MAP / 'rgbd_boxes.yaml').read_text()))
    assert set(declared) == {'fetch_block'}
    size, colour = boxes['fetch_block']
    assert declared['fetch_block']['size_m'] == size
    assert _inside(_opencv_hsv(colour), declared['fetch_block'])
    # Shading darkens the faces; the hue and saturation stay in range.
    assert _inside(_opencv_hsv([0.5 * c for c in colour]), declared['fetch_block'])


@pytest.mark.parametrize('simulator', ['', 'isaac'])
def test_no_other_world_model_falls_in_the_colour_range(simulator):
    declared = bindings(yaml.safe_load((MAP / 'rgbd_boxes.yaml').read_text()),
                        simulator=simulator)['fetch_block']
    for name, (_size, colour) in _world_boxes().items():
        if name != 'fetch_block':
            assert not _inside(_opencv_hsv(colour), declared), name


def test_isaac_bright_lid_appearance_is_scoped_and_preserves_depth_and_geometry():
    doc = yaml.safe_load((MAP / 'rgbd_boxes.yaml').read_text())
    target = bindings(doc, simulator='isaac')['fetch_block']
    original = bindings(doc, simulator='mujoco')['fetch_block']
    assert target['median_rgb'] and 'median_rgb' not in original
    assert _inside([8, 55, 245], target) and not _inside([8, 55, 245], original)
    assert not _inside([0, 0, 200], target)
    assert target['size_m'] == original['size_m']
    doc['boxes'][0]['appearance']['isaac']['size_m'] = [.01] * 3
    with pytest.raises(ValueError, match='HSV bounds'):
        bindings(doc, simulator='isaac')


def test_cylinder_fixture_reuses_static_world_and_declares_the_loose_lid_target():
    directory = MAP.with_name('mobile_fetch_lab_can')
    world = ET.parse(directory / 'worlds' / 'mobile_fetch_lab_can.world').getroot()
    original = ET.parse(MAP / 'worlds' / 'mobile_fetch_lab.world').getroot()
    assert [ET.tostring(m) for m in world.iter('model') if m.findtext('static') == 'true'] == [
        ET.tostring(m) for m in original.iter('model') if m.findtext('static') == 'true']
    loose, = [m for m in world.iter('model') if m.findtext('static') == 'false']
    target, = bindings(yaml.safe_load((directory / 'rgbd_targets.yaml').read_text()),
                       allow_primitives=True).values()
    cylinder = loose.find('link/visual/geometry/cylinder')
    diameter = 2 * float(cylinder.findtext('radius'))
    colour = [float(v) for v in loose.findtext('link/visual/material/diffuse').split()[:3]]
    assert target['object'] == loose.get('name')
    assert target['shape'] == 'cylinder' and target['size_m'] == [diameter, diameter, float(cylinder.findtext('length'))]
    assert _inside(_opencv_hsv(colour), target)


def test_isaac_can_uses_the_bright_block_finish_without_changing_lid_geometry():
    path = MAP.with_name('mobile_fetch_lab_can') / 'rgbd_targets.yaml'
    config = yaml.safe_load(path.read_text())
    target = bindings(config, allow_primitives=True, simulator='isaac')['fetch_can']
    original = bindings(config, allow_primitives=True, simulator='pybullet')['fetch_can']
    assert target['shape'] == 'cylinder' and target['size_m'] == original['size_m']
    assert _inside([8, 22, 245], target) and not _inside([0, 0, 245], target)
    assert target['median_rgb'] and 'median_rgb' not in original
    assert _inside([8, 55, 245], target) and not _inside([8, 55, 245], original)
    for name, (_, colour) in _world_boxes().items():
        if name != 'fetch_block':
            assert not _inside(_opencv_hsv(colour), target), name


@pytest.mark.parametrize('variant,object_name,size,shape', [
    ('mobile_fetch_lab', 'fetch_block', [.04, .04, .15], 'box'),
    ('mobile_fetch_lab_can', 'fetch_can', [.04, .04, .15], 'cylinder'),
])
def test_live_perception_bindings_require_matching_collision_shape_and_dimensions(variant, object_name, size, shape):
    pytest.importorskip('rclpy')
    script = MAP.parents[1].parent / 'robot_lab_bringup' / 'scripts' / 'urdf_pick_place.py'
    spec = importlib.util.spec_from_file_location('pick_place_for_rgbd_binding', script)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    node = object.__new__(module.PickPlace)
    world = MAP.with_name(variant) / 'worlds' / (variant + '.world')
    node.get_parameter = lambda name: SimpleNamespace(value=str(world) if name == 'world_path' else '')
    node.object_sizes = {object_name: size}
    node.object_shapes = {object_name: shape}
    assert object_name in node._rgbd_bindings()
    node.object_sizes[object_name] = [.04, .04, .17]
    with pytest.raises(ValueError, match='world geometry'):
        node._rgbd_bindings()
    node.object_sizes[object_name] = size
    node.object_shapes[object_name] = 'cylinder' if shape == 'box' else 'box'
    with pytest.raises(ValueError, match='world geometry'):
        node._rgbd_bindings()
