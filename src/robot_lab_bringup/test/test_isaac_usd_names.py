import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

sys.path.insert(0, str(Path(__file__).parents[2] / 'robot_lab_isaac/python'))
pytest.importorskip('rclpy')

URDF = '''<robot name="r"><link name="r2/base"/><link name="r2/head"/><link name="plain"/><link name="camera.optical"/>
<joint name="r2/neck/joint1" type="revolute"><parent link="r2/base"/><child link="r2/head"/></joint>
<joint name="0" type="revolute"><parent link="r2/head"/><child link="plain"/><mimic joint="r2/neck/joint1"/></joint>
</robot>'''


def test_isaac_gets_names_usd_accepts_and_ros_keeps_the_source_names():
    from robot_lab_isaac.isaac_spawner import _renamed, _usd_names
    text, names = _usd_names(URDF, ['r2/neck/joint1', '0'])
    assert names == {'r2/base': 'r2_base', 'r2/head': 'r2_head', 'camera.optical': 'camera_optical',
                     'r2/neck/joint1': 'r2_neck_joint1', '0': '_0'}
    neck, finger = ET.fromstring(text).findall('joint')
    assert (neck.find('parent').get('link'), neck.find('child').get('link')) == ('r2_base', 'r2_head')
    assert (finger.get('name'), finger.find('child').get('link')) == ('_0', 'plain')
    assert finger.find('mimic').get('joint') == 'r2_neck_joint1'
    message = {'joint_targets': {'position': {'r2/neck/joint1': .2}}, 'dofs': ['r2/neck/joint1', '0'], 'rate': 0}
    sent = _renamed(message, names)
    assert sent == {'joint_targets': {'position': {'r2_neck_joint1': .2}}, 'dofs': ['r2_neck_joint1', '_0'], 'rate': 0}
    assert _renamed(json.loads(json.dumps(sent)), {new: name for name, new in names.items()}) == message


def test_accepted_joint_names_leave_the_description_alone():
    from robot_lab_isaac.isaac_spawner import _renamed, _usd_names
    text = URDF.replace('r2/neck/joint1', 'neck')
    assert _usd_names(text, ['neck']) == (text, {})
    message = {'dofs': ['neck']}
    assert _renamed(message, {}) is message


def test_two_names_may_not_become_one():
    from robot_lab_isaac.isaac_spawner import _usd_names
    with pytest.raises(ValueError, match='same USD name'):
        _usd_names(URDF.replace('"plain"', '"r2_head"'), ['r2/neck/joint1'])
