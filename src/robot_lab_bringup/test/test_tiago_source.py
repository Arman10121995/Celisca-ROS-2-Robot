"""Pinned complete TIAGo source/adapter checks, separate from robot missions."""
import os
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

from robot_lab_utils.tiago_source import contracts, portable_description, POSITION_JOINTS
from robot_lab_utils.urdf_articulation import URDFArticulation


def test_isaac_parked_wheels_capture_at_rest_and_release_together():
    from unittest.mock import Mock
    from robot_lab_isaac.isaac_runtime import ParkedWheelHold

    robot = Mock()
    robot.get_joint_positions.return_value = [0., 1., math.pi - .001]
    robot.get_joint_velocities.return_value = [0., .3, 0.]
    hold = ParkedWheelHold(['left', 'right'], ['lift', 'right', 'left'])
    parked = {'velocity': {'left': 0., 'right': 0.}, 'position': {'lift': .2}}
    assert hold.apply(robot, parked) is parked
    assert hold.anchor is None
    robot.get_joint_velocities.return_value = [0., 0., 0.]
    assert hold.apply(robot, parked) == parked
    robot.get_joint_positions.return_value = [0., .99, -math.pi + .001]
    corrected = hold.apply(robot, parked)
    assert corrected['velocity'] == pytest.approx({'left': -.024, 'right': .04})
    assert corrected['position'] == parked['position']
    assert parked['velocity'] == {'left': 0., 'right': 0.}
    turn = {'velocity': {'left': 0., 'right': .2}}
    assert hold.apply(robot, turn) is turn
    assert hold.anchor is None
    assert hold.apply(robot, parked) == parked
    robot.get_joint_positions.return_value = [0., math.nan, 0.]
    assert hold.apply(robot, parked) is parked
    assert hold.anchor is None


@pytest.fixture
def original():
    store = Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))/'external_assets'
    config = store/'installed/robots.yaml'
    profile = yaml.safe_load(config.read_text())['robots'].get('asset_pal_tiago') if config.exists() else None
    if not profile:
        pytest.skip('Complete official TIAGo source not provisioned')
    path = Path(profile['xacro']).parent/'source-expanded.urdf'
    return ET.parse(path).getroot()


def test_preserves_all_source_mechanics_and_independent_fingers(original, tmp_path):
    protected = [(e.tag, e.get('name'), ET.tostring(e)) for e in original
                 if e.tag in ('link', 'joint')]
    drive, config = contracts(original)
    sensors = portable_description(original)
    assert [(e.tag, e.get('name'), ET.tostring(e)) for e in original
            if e.tag in ('link', 'joint')] == protected
    assert drive['mujoco_expected_mass_kg'] == pytest.approx(84.66799184112)
    assert not config['couplings'] and set(config['joints']) == set(POSITION_JOINTS)
    assert config['joints']['arm_5_joint']['effort'] == 3.
    assert config['joints']['torso_lift_joint']['max_velocity'] <= .07
    assert sensors['camera_link_name'] == 'head_front_camera_color_frame'
    assert sensors['imu_link_name'] == 'base_footprint'
    assert not original.findall('.//plugin') and not original.findall('ros2_control')
    assert float(original.findtext("gazebo[@reference='caster_front_left_2_link']/mu1")) == .01
    model = tmp_path/'model.urdf'
    model.write_text(ET.tostring(original, encoding='unicode'))
    articulation = URDFArticulation(config, model.read_text(), model)
    assert len(articulation.masters) == 12


def test_isaac_tiago_pairs_jaw_targets_and_reports_measured_skew(original, tmp_path):
    _, config = contracts(original)
    overlay_path = Path(__file__).resolve().parents[2]/'robot_lab_robots/config/installed_overlays.yaml'
    overlay = yaml.safe_load(overlay_path.read_text())['robots']['asset_pal_tiago']['articulation']
    config.update(overlay)
    portable_description(original)
    model = tmp_path/'tiago.urdf'
    model.write_text(ET.tostring(original, encoding='unicode'))
    arm = URDFArticulation(config, model.read_text(), model, symmetric_grip=config['isaac_symmetric_grip'])
    # Spawned tucked: the zero pose holds the arm 1.04 m out beside the base.
    assert arm.spawn_positions == pytest.approx(config['home'])
    left, right = arm.symmetric_grip
    measured = config['home'].copy()
    still = dict.fromkeys(measured, 0.)
    arm.step(measured, still, .02, now=1.)
    arm.heartbeat(now=1.)
    assert arm.command(dict(plant_id=arm.plant_id, targets={right: .02}), now=1.)
    targets = arm.step(measured, still, .02, now=1.02)['position']
    assert targets[left] == targets[right]
    assert arm.targets[left] == arm.targets[right] == .02
    measured[right] -= .02
    arm.step(measured, still, .02, now=1.04)
    state = arm.state()
    assert state['coupling_error'][right] == pytest.approx(-.02)
    assert state['coupling_inhibited'] and state['base_inhibited']
    generation = arm.plant_id
    assert not arm.command(dict(plant_id=generation, targets={left: .02, right: .01}), now=1.04)
    assert arm.holding and arm.plant_id != generation


@pytest.mark.parametrize('change', ['wheel_geometry', 'command_interface', 'mimic'])
def test_rejects_changed_source_contract(original, change):
    if change == 'wheel_geometry':
        original.find("joint[@name='wheel_left_joint']/origin").set('xyz', '0 .4 0')
    elif change == 'command_interface':
        original.find("ros2_control/joint[@name='arm_1_joint']/command_interface").set('name', 'effort')
    else:
        ET.SubElement(original.find("joint[@name='gripper_right_finger_joint']"),
                      'mimic', joint='gripper_left_finger_joint')
    with pytest.raises(ValueError):
        contracts(original)


def test_isaac_position_gain_override_preserves_source_limits():
    pytest.importorskip('rclpy')
    from robot_lab_isaac.isaac_spawner import _scale_position_drives

    joint = dict(mode='position', kp=120., kd=12., effort=3., max_velocity=.35)
    drive = dict(mode='velocity', kp=0., kd=50.)
    cfg = dict(joints={'wrist': dict(joint), 'wheel': drive}, isaac_position_gain_scale={'wrist': 4.})
    _scale_position_drives(cfg)
    assert cfg['joints']['wrist'] == dict(joint, kp=480., kd=24.)
    assert drive == dict(mode='velocity', kp=0., kd=50.)
    for key, value in [('absent', 2.), ('wheel', 1.), ('wrist', -1.), ('wrist', math.nan), ('wrist', True)]:
        with pytest.raises(ValueError, match='drive scale'):
            _scale_position_drives(dict(cfg, isaac_position_gain_scale={key: value}))


def test_isaac_rate_gain_override_changes_only_the_named_speed_servo():
    pytest.importorskip('rclpy')
    from robot_lab_isaac.isaac_spawner import _scale_rate_drives

    wrist = dict(mode='position', kp=120., kd=12.)
    roll = dict(mode='velocity', effort=30., kp=0., kd=85.7)
    cfg = dict(joints={'wrist': dict(wrist), 'roll': dict(roll), 'other': dict(roll)})
    _scale_rate_drives(cfg)
    assert cfg['joints']['roll'] == roll
    _scale_rate_drives(dict(cfg, isaac_rate_damping_scale={'roll': 14.}))
    assert cfg['joints']['roll'] == dict(roll, kd=pytest.approx(1199.8))
    assert cfg['joints']['other'] == roll and cfg['joints']['wrist'] == wrist
    for key, value in [('absent', 2.), ('wrist', 1.), ('roll', -1.), ('roll', math.nan), ('roll', True)]:
        with pytest.raises(ValueError, match='rate drive scale'):
            _scale_rate_drives(dict(cfg, isaac_rate_damping_scale={key: value}))


def test_fixed_roll_brake_only_counters_creep_during_live_zero_rate():
    from robot_lab_isaac.isaac_spawner import _RateBrake
    cfg = dict(fixed_base=True, isaac_zero_rate_brake=['roll'],
               joints={'roll': dict(mode='velocity', max_velocity=.08)})
    brake = _RateBrake(cfg)

    def target(value, request=0., enabled=True):
        rates = dict(roll=request, other=0.)
        brake.apply(rates, {'roll': value}, enabled)
        assert rates['other'] == 0.
        return rates['roll']

    assert target(3.14) == 0.
    assert -.08 < target(-3.14) < 0.
    assert target(3.3) == -.08
    assert target(3.31, .06) == .06
    assert target(3.32) == 0.
    assert target(3.34, enabled=False) == 0.
    assert target(3.38) == 0.
    assert target(3.37) == pytest.approx(.06)
    assert target(float('nan')) == 0.
    assert target(3.5) == 0.
    with pytest.raises(ValueError):
        _RateBrake(dict(cfg, fixed_base=False))
    with pytest.raises(ValueError):
        _RateBrake(dict(cfg, isaac_zero_rate_brake=['bogus']))


def test_rate_brake_uses_simulated_distance_and_never_chases_missed_travel():
    from robot_lab_isaac.isaac_spawner import _RateBrake
    brake = _RateBrake(dict(fixed_base=True, isaac_zero_rate_brake=['roll'],
                             joints={'roll': dict(mode='velocity', max_velocity=1.)}))

    def apply(rate, position, dt=.1):
        command = {'roll': rate}
        brake.apply(command, {'roll': position}, True, dt)
        return command['roll']

    assert apply(-.3, .0) == -.3
    assert apply(-.3, -.035) == pytest.approx(-.24)
    assert apply(-.3, -.035) == -.3
    assert apply(-.3, -.066) == pytest.approx(-.288)
    assert apply(.3, -.07) == .3
    assert apply(.3, .13) == pytest.approx(.225)
    assert apply(.3, .16, .6) == .3
    assert apply(0., .18) == 0.
