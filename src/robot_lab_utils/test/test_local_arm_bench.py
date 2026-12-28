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
    # Every movable source joint except Fetch's two passive drive wheels.
    movable = {j.attrib['name'] for j in ET.fromstring(before).findall('joint')
               if j.attrib['type'] in ('revolute', 'prismatic', 'continuous')}
    assert set(contract.joints) == movable - (set(WHEELS) if kind == 'fetch' else set())
    if kind == 'fetch':
        assert all(contract.joints[n]['mode'] == 'velocity' for n in ROLLS)
        assert not set(contract.joints).intersection(WHEELS)
        assert ET.parse(path).find("joint[@name='wrist_roll_joint']").get('type') == 'continuous'


def test_complete_requires_external_identity_all_motion_channels_and_watchdog():
    joints = dict(slide=dict(mode='position'), wrist=dict(mode='velocity'))
    phase = dict(joint='slide', passed=True, out=dict(target=.025, final=.024, base_inhibited_seen=True),
                 back=dict(final=.001))
    rate = dict(joint='wrist', passed=True, forward=.2, backward=-.2, stopped=0., stopped_again=0.)
    report = dict(passed=True, model_sha256='expected', plant_id='test', revocations=dict(stop='b', watchdog='c'),
                  initial={'slide': 0.},
                  phases=[phase], rate_phases=[rate], stop=dict(passed=True), watchdog=dict(passed=True))
    assert complete(report, 'expected', joints)
    for change in (dict(model_sha256='wrong'), dict(revocations={}),
                   dict(revocations=dict(stop='b', watchdog='test')),
                   dict(revocations=dict(stop='b', watchdog='b')), dict(phases=[]), dict(rate_phases=[]), dict(watchdog={}),
                   dict(rate_phases=[dict(rate, stopped=.2)]),
                   dict(phases=[dict(phase, out=dict(phase['out'], final=.005))]),
                   dict(phases=[dict(phase, back=dict(final=.022))])):
        assert not complete(dict(report, **change), 'expected', joints)


def test_command_revocation_does_not_authorize_an_unrelated_plant():
    pytest.importorskip('rclpy')
    from screen_urdf_arm import ScreenIdentity

    check = ScreenIdentity('model')
    initial = dict(plant_id='a', model_sha256='model', holding=True)
    check.observe(initial)
    stopped = dict(initial, plant_id='b', status='stopped; holding measured positions')
    with pytest.raises(RuntimeError):
        check.observe(stopped)
    check.expect('stop')
    check.observe(initial)
    with pytest.raises(RuntimeError):
        check.require_transition()
    for change in (dict(model_sha256='other'), dict(status='reset'), dict(fault='bad'), dict(holding=False)):
        with pytest.raises(RuntimeError):
            check.observe(dict(stopped, **change))
    check.observe(stopped)
    check.require_transition()
    check.expect('watchdog')
    watch = dict(stopped, plant_id='c', status='heartbeat absent; holding measured articulation')
    with pytest.raises(RuntimeError):
        check.observe(dict(watch, plant_id='a'))
    check.observe(watch)
    check.require_transition()
    assert check.changes == {'stop': 'b', 'watchdog': 'c'}


def test_ginger_replaces_only_zero_inertia_using_mesh_box(tmp_path):
    import struct
    from robot_lab_utils.local_arm_bench import _restore_zero_inertias

    mesh = tmp_path / 'link.stl'
    mesh.write_bytes(bytes(80) + struct.pack('<I12fH', 1, 0, 0, 1, 0, 0, 0, 1, 2, 0, 0, 0, 3, 0))
    root = ET.fromstring(f'''<robot><link name="tip">
        <inertial><origin/><mass value="12"/><inertia ixx="0" iyy="0" izz="0"/></inertial>
        <collision><origin/><geometry><mesh filename="{mesh}"/></geometry></collision>
        </link><link name="other"><inertial><inertia ixx="1"/></inertial></link></robot>''')
    _restore_zero_inertias(root)
    assert root.find('link/inertial/inertia').attrib == dict(ixx='13', iyy='10', izz='5')
    assert root.find("link[@name='other']/inertial/inertia").attrib == dict(ixx='1')


def test_bench_exercises_real_travel_near_joint_stop():
    pytest.importorskip('rclpy')
    from screen_urdf_arm import travel_targets

    # Ginger's finger started 0.011 rad above the positive target.
    assert travel_targets(.211, .15, -.2, .2, prefer_travel=True) == pytest.approx((.061, .2))
    assert travel_targets(0., .15, -.2, .2, prefer_travel=True) == [.15, -.15]
    assert travel_targets(.211, .15, -.2, .2) == pytest.approx((.2, .061))


def test_retained_files_survive_trial_cleanup_and_detect_changes(tmp_path):
    import hashlib
    import shutil
    from screen_local_arm_bench import retain_trial

    run = tmp_path/'run'
    store = tmp_path/'store'
    hashes = {}
    for key, path in [('model', 'mounted.urdf'), ('raw', 'screen.txt'), ('partial', 'progress.json'),
                      ('profile', 'external_assets/installed/robots.yaml'), ('evidence', 'receipt.json')]:
        file = run/path
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(key)
        hashes[key + '_sha256'] = hashlib.sha256(file.read_bytes()).hexdigest()
    profile = dict(name='asset_fixture_bench', xacro=str(run/'mounted.urdf'))
    receipt = dict(simulator='mujoco', **hashes)
    model, evidence = retain_trial(store, profile, run/'receipt.json', receipt)
    assert model.is_relative_to(store) and evidence.is_relative_to(store)
    assert retain_trial(store, profile, run/'receipt.json', receipt) == (model, evidence)
    (run/'mounted.urdf').write_text('different')
    with pytest.raises(ValueError, match='changed after screening'):
        retain_trial(tmp_path/'other', profile, run/'receipt.json', receipt)
    model.write_text('edited')
    with pytest.raises(ValueError, match='Existing local bench'):
        retain_trial(store, profile, run/'receipt.json', receipt)
    assert model.read_text() == 'edited'
    shutil.rmtree(run)
    assert evidence.read_text() == 'evidence'
    assert (evidence.parent/'robots.yaml').read_text() == 'profile'
    assert (evidence.parent/'screen.txt').read_text() == 'raw'
    assert (evidence.parent/'progress.json').read_text() == 'partial'


def test_previous_screens_only_survive_changes_isolated_to_unqualified_simulators():
    from screen_local_arm_bench import compatible_controller

    first = dict(fixed_base=True, joints={'roll': dict(kd=12.)}, mujoco_joint_armature={'roll': .02})
    revised = dict(first, isaac_joint_armature={'roll': .01})
    assert compatible_controller(first, revised, ['pybullet', 'mujoco'])
    assert not compatible_controller(first, revised, ['isaac'])
    for change in (dict(mujoco_joint_armature={}), dict(mujoco_rate_damping_scale={'roll': .1}),
                   dict(isaac_unreviewed=True), dict(joints={'roll': dict(kd=13.)}), dict(fixed_base=False)):
        assert not compatible_controller(first, dict(revised, **change), ['pybullet', 'mujoco'])
    assert not compatible_controller(None, first, [])
