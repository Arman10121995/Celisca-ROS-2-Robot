"""Pinned PR2 source/adapter checks, separate from robot missions."""
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

from robot_lab_utils import pr2_source as pr2
from robot_lab_utils.drive_kinematics import drive_from_config
from robot_lab_utils.urdf_articulation import URDFArticulation

REVISION = '24b61c71c07e831a55c5bac1e8d3e2ee83ff9b99'


@pytest.fixture
def source():
    path = (Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))
            / 'external_assets/sources/robot_assets' / REVISION / pr2.ENTRY)
    if not path.is_file():
        pytest.skip('Pinned PR2 source not downloaded')
    return ET.parse(path).getroot()


@pytest.fixture
def fixed():
    overlays = Path(__file__).resolve().parents[2]/'robot_lab_robots/config/installed_overlays.yaml'
    return yaml.safe_load(overlays.read_text())['robots']['asset_pr2']['articulation']


def test_the_casters_drive_and_the_servos_leave_them_alone(source, fixed):
    masses = [m.get('value') for m in source.findall('link/inertial/mass')]
    sensors = pr2.portable_description(source)
    drive, _ = pr2.contracts(source, fixed)
    assert [m.get('value') for m in source.findall('link/inertial/mass')] == masses
    assert drive['pybullet_expected_mass_kg'] == pytest.approx(265.04, abs=.01)
    driven = {value for key, value in drive.items() if key.endswith('_joint')}
    assert len(driven) == 12 and driven <= {joint.get('name') for joint in source.findall('joint')}
    assert not driven & (set(fixed['joints']) | set(fixed['couplings']))
    base = drive_from_config(drive)
    for _ in range(200):
        targets = base.targets(0., 0., dt=.02, vy=.2)
    # Sideways: every caster turns a quarter turn and all eight wheels roll.
    assert targets.lateral == pytest.approx(.2)
    assert [abs(angle) for angle in targets.position.values()] == pytest.approx([math.pi/2]*4)
    assert [abs(rate) for rate in targets.velocity.values()] == pytest.approx([.2/pr2.WHEEL_RADIUS]*8)
    assert sensors['laser_link_name'] == 'lab_lidar'


def test_the_declared_counterbalance_is_the_only_changed_servo(source, fixed, tmp_path):
    pr2.portable_description(source)
    _, config = pr2.contracts(source, fixed)
    changed = {name for name in config['joints'] if config['joints'][name] != fixed['joints'][name]}
    assert changed == set(pr2.SHOULDERS)
    for name in changed:
        servo = config['joints'][name]
        assert servo['effort'] == pr2.SHOULDER_EFFORT+pr2.SPRING_EFFORT
        assert (servo['kp'], servo['kd']) == (40.*servo['effort'], pytest.approx(8.*math.sqrt(servo['effort'])))
    assert 'fixed_base' not in config and fixed['fixed_base'] is True
    assert 'mujoco_base_contact_exclusions' not in config and fixed['mujoco_base_contact_exclusions']
    model = tmp_path/'pr2.urdf'
    model.write_text(ET.tostring(source, encoding='unicode'))
    arm = URDFArticulation(config, model.read_text(), model)
    assert {name: arm.spawn_positions[name] for name in config['home']} == pytest.approx(config['home'])


@pytest.mark.parametrize('change', ['caster', 'wheel', 'steer_effort', 'shoulder', 'head'])
def test_rejects_a_changed_source_interface(source, change):
    if change == 'caster':
        source.find("joint[@name='fl_caster_rotation_joint']/origin").set('xyz', '.2 .2246 .0282')
    elif change == 'wheel':
        source.find("link[@name='br_caster_l_wheel_link']/collision/geometry/cylinder").set('radius', '.08')
    elif change == 'steer_effort':
        source.find("joint[@name='bl_caster_rotation_joint']/limit").set('effort', '20')
    elif change == 'shoulder':
        source.find("joint[@name='l_shoulder_lift_joint']/limit").set('effort', '80')
    else:
        source.remove(source.find("link[@name='head_plate_frame']"))
    with pytest.raises(ValueError):
        pr2.portable_description(source)


def test_the_light_roll_joints_do_not_saturate_at_small_speed_errors(source, fixed):
    # At 40 x effort MuJoCo's servo flipped between its effort limits every
    # step and the rolls stood still on average (2026-12-26).
    pr2.portable_description(source)
    _, driven = pr2.contracts(source, fixed)
    for config in (fixed, driven):
        rolls = {name: spec for name, spec in config['joints'].items() if spec['mode'] == 'velocity'}
        assert len(rolls) == 4 and set(config['mujoco_joint_armature']) == set(rolls)
        for spec in rolls.values():
            assert spec['kd']*spec['max_velocity'] == pytest.approx(spec['effort'], rel=.01)
