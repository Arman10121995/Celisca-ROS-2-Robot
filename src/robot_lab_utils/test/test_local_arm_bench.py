"""Portable controls and fail-closed checks for the two local arm fixtures."""
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

from robot_lab_utils.local_arm_bench import (IMPORTS, REVISION, ROLLS, WHEELS, bench_model,
                                             ginger_description, ginger_limits)
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world
from robot_lab_utils.urdf_lab_servos import lab_servo_articulation

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from screen_local_arm_bench import complete, prepare


def test_ginger_does_not_override_source_limits_or_ignore_missing_links():
    raw = '<robot>' + ''.join(f'<joint name="{name}" type="continuous"/>' for name in ginger_limits()) + '</robot>'
    text = ginger_description(raw)
    servo = lab_servo_articulation(text)
    assert len(servo['joints']) == 49
    assert servo['joints']['Right_5_3']['upper'] == .25
    assert servo['joints']['Back_Z']['lower'] == -.10
    assert servo['joints']['Left_Shoulder_X']['max_velocity'] == .25
    with pytest.raises(ValueError, match='Unexpected Ginger'):
        ginger_description(text)
    with pytest.raises(ValueError, match='Unexpected Ginger'):
        ginger_description(raw.replace('/>', '><limit/></joint>', 1))
    with pytest.raises(ValueError, match='Missing Ginger'):
        ginger_description('<robot/>')


def test_wrong_import_rejected_before_stage(tmp_path):
    path = tmp_path/'model.urdf'
    path.write_text('<robot/>')
    with pytest.raises(ValueError, match='Unrecognized'):
        bench_model('fetch', path)


@pytest.mark.parametrize('kind', IMPORTS)
def test_installed_arm_can_stage_in_isolation(kind, tmp_path):
    store = Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))/'external_assets'
    original = store/'models'/IMPORTS[kind][0]/REVISION/'model.urdf'
    if not original.exists():
        pytest.skip('Pinned local import absent')
    before = original.read_bytes()
    _, profile, receipt = prepare(kind, 'mujoco', store, tmp_path)
    assert before == original.read_bytes()
    assert profile['supported_modes'] == ['display']
    assert profile['supported_simulators'] == ['mujoco']
    path = Path(profile['xacro'])
    assert path.is_relative_to(tmp_path) and fixed_to_world(path.read_text())
    contract = URDFArticulation(profile['articulation'], path.read_text(), path)
    assert contract.model_sha256 == receipt['model_sha256']
    assert len(contract.joints) == (49 if kind == 'ginger' else 13)
    if kind == 'fetch':
        assert all(contract.joints[n]['mode'] == 'velocity' for n in ROLLS)
        assert not set(contract.joints).intersection(WHEELS)
        assert ET.parse(path).find("joint[@name='wrist_roll_joint']").get('type') == 'continuous'


def test_complete_requires_external_identity_all_motion_channels_and_watchdog():
    joints = dict(slide=dict(mode='position'), wrist=dict(mode='velocity'))
    phase = dict(joint='slide', passed=True, out=dict(target=.025, final=.024, base_inhibited_seen=True),
                 back=dict(final=.001))
    rate = dict(joint='wrist', passed=True, forward=.2, backward=-.2, stopped=0., stopped_again=0.)
    report = dict(passed=True, model_sha256='expected', plant_id='test', initial={'slide': 0.},
                  phases=[phase], rate_phases=[rate], stop=dict(passed=True), watchdog=dict(passed=True))
    assert complete(report, 'expected', joints)
    for change in (dict(model_sha256='wrong'), dict(phases=[]), dict(rate_phases=[]), dict(watchdog={}),
                   dict(rate_phases=[dict(rate, stopped=.2)]),
                   dict(phases=[dict(phase, out=dict(phase['out'], final=.005))]),
                   dict(phases=[dict(phase, back=dict(final=.022))])):
        assert not complete(dict(report, **change), 'expected', joints)
