"""Pinned Halodi EVE R3 source/adapter checks, separate from robot missions."""
import copy
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

from robot_lab_utils import eve_source as eve
from robot_lab_utils.urdf_articulation import URDFArticulation

REVISION = 'ba9e7c8cdbd63e20fc6526dbbea1b91c102fb820'


@pytest.fixture
def source():
    path = (Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))
            / 'external_assets/sources/halodi_robot_models' / REVISION / eve.ENTRY)
    if not path.is_file():
        pytest.skip('Pinned Halodi source not downloaded')
    return ET.parse(path).getroot()


@pytest.fixture
def portable(source):
    sensors = eve.portable_description(source)
    return source, sensors


def test_the_drive_base_is_the_root_and_every_leg_joint_keeps_its_range(source):
    before = {joint.get('name'): copy.deepcopy(joint) for joint in source.findall('joint')}
    masses = sorted(m.get('value') for m in source.findall('link/inertial/mass'))
    eve.portable_description(source)
    joints = {joint.get('name'): joint for joint in source.findall('joint')}
    children = {joint.find('child').get('link') for joint in joints.values()}
    assert {link.get('name') for link in source.findall('link')} - children == {'base_footprint'}
    for name in eve.LEG:
        old, new = before[name], joints[name]
        assert new.find('parent').get('link') == old.find('child').get('link')
        assert new.find('child').get('link') == old.find('parent').get('link')
        for end in ('lower', 'upper'):
            assert new.find('limit').get(end) == old.find('limit').get(end)
        axis = [[float(v) for v in joint.find('axis').get('xyz').split()] for joint in (old, new)]
        assert axis[1] == [-v for v in axis[0]]
    kept = sorted(m.get('value') for m in source.findall('link/inertial/mass'))
    assert kept and all(value in masses for value in kept)
    assert not source.findall('.//plugin')


def test_the_leg_is_one_upright_lift(portable, tmp_path):
    root, sensors = portable
    drive, config = eve.contracts(root)
    model = tmp_path/'eve.urdf'
    model.write_text(ET.tostring(root, encoding='unicode'))
    arm = URDFArticulation(config, model.read_text(), model)
    assert not set(eve.LIFT_FOLLOWERS) & set(arm.masters)
    for name in eve.LEG_ROLLS:
        assert (arm.joints[name]['lower'], arm.joints[name]['upper']) == (-eve.ROLL_HOLD, eve.ROLL_HOLD)
    # Spawned in the home crouch, the followers with their master.
    assert arm.spawn_positions == pytest.approx(eve.HOME)
    arm.step(dict(eve.HOME), dict.fromkeys(eve.HOME, 0.), .02, now=1.)
    arm.heartbeat(now=1.)
    # A hip or ankle target on its own would tip the robot over.
    assert not arm.command(dict(plant_id=arm.plant_id, targets={'j_hip_y': -.9}), now=1.)
    arm.heartbeat(now=1.)
    assert arm.command(dict(plant_id=arm.plant_id, targets={eve.LIFT: 1.2}), now=1.)
    measured, still = dict(eve.HOME), dict.fromkeys(eve.HOME, 0.)
    for tick in range(200):
        arm.heartbeat(now=1.+.02*tick)
        measured.update(arm.step(measured, still, .02, now=1.+.02*tick)['position'])
        assert measured['j_hip_y'] == pytest.approx(-measured[eve.LIFT]/2, abs=.01)
        assert measured['j_ankle_y'] == pytest.approx(measured['j_hip_y'])
    assert measured[eve.LIFT] == pytest.approx(1.2)
    assert drive['wheel_separation'] == .53966 and sensors['laser_link_name'] == 'lab_lidar'


@pytest.mark.parametrize('change', ['wheel', 'ball_friction', 'limits'])
def test_rejects_a_changed_source_interface(source, change):
    if change == 'wheel':
        source.find("joint[@name='j_l_wheel_y']/origin").set('xyz', '0 .3 0')
    elif change == 'ball_friction':
        source.find("gazebo[@reference='base']/mu1").text = '.5'
    else:
        source.find("joint[@name='j_knee_y']/limit").set('effort', '150')
    with pytest.raises(ValueError):
        eve.portable_description(source)
