"""Pro630 arm composition onto the myAGV Pro: declared estimates, not missions."""
import copy
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

from robot_lab_utils import myagv_pro630
from robot_lab_utils.fetch_receipt import (
    laser_arm_plans_verified, loaded_nav2_outcome, localized_fetch_verified, withdrawal_verified)
from robot_lab_utils.urdf_articulation import (
    URDFArticulation, add_mujoco_articulation_actuators, base_motion_limits, DEFAULT_BASE_MOTION_LIMITS)

REVISION = 'd42ff61a78122c79246623391540d75738b03b23'
F100_REVISION = 'b8176c264e583b073e1c4293c2edb1241b20e1aa'


def test_f100_experimental_workcell_screens_match_their_reports():
    repo = Path(__file__).resolve().parents[3]
    robot = 'asset_elephant_myagv_pro_pro630_f100'
    overlays = yaml.safe_load((repo / 'src/robot_lab_robots/config/installed_overlays.yaml').read_text())
    profiles = overlays['robots'][robot]['experimental_backend_options']
    verified = set()
    for backend, profile in profiles.items():
        for trial in profile.get('runtime_interruptions', []):
            report = json.loads((repo / trial['report']).read_text())
            assert trial['reason'] and report['robot'] == robot
            assert trial['backend'] == backend == report['simulator']
            assert report['mode'] == trial['mode'] and [report['map']] == trial['maps']
            assert report['model_sha256'] == report['result']['model_sha256'] == trial['model_sha256']
            assert report['passed'] is False and report['result']['passed'] is False
        for screen in [*profile.get('runtime_screens', []), *profile.get('additional_runtime_screens', [])]:
            can = screen['maps'] == ['mobile_fetch_lab_f100_can_walled']
            if not can and not {'mobile_fetch_lab_f100', 'mobile_fetch_lab_f100_walled'}.intersection(screen['maps']):
                continue
            mode = screen['mode']
            assert screen['backend'] == backend
            assert screen['reports']
            beam_recorded = dual_recorded = laser_recorded = reverse_recorded = approach_recorded = False
            for path in screen['reports']:
                report = json.loads((repo / path).read_text())
                if 'trials' in report:
                    assert report['robot'] == robot and [report['map']] == screen['maps']
                    assert backend == 'gazebo' and report['backend'] == 'Gazebo Harmonic / Bullet Featherstone'
                    assert mode == report['mode'] == 'display'
                    passes = [row for row in report['trials'].values()
                              if row['source_description_sha256'] == screen['model_sha256']
                              and row['measurements']['passed']]
                    assert len(passes) >= 2
                    for row in passes:
                        motion = row['measurements']
                        assert motion['lateral_at_release_m'] > .15
                        assert motion['turn']['passed'] and motion['turn']['angle_rad'] >= math.pi / 2
                    continue
                result = report['result'] if 'result' in report else report['pick_place']['result']
                assert report['robot'] == robot and report['simulator'] == backend
                assert report['mode'] == mode and [report['map']] == screen['maps']
                assert result['model_sha256'] == report['model_sha256'] == screen['model_sha256']
                assert result['object'] == ('fetch_can' if can else 'fetch_block') and result['support'] == 'drop_table'
                assert report['passed'] is True and result['passed'] is True
                if 'RGB-D' in screen.get('task', ''):
                    assert result['pose_source'] == 'rgbd'
                    assert result['perceived']['frames_used'] >= 3
                    assert withdrawal_verified(result)
                    if backend in ('isaac', 'gazebo'):
                        aligned = [s for s in result['stages'] if s.get('alignment_target_source') == 'rgbd']
                        assert aligned and aligned[-1]['live_grasp_error_m'] <= aligned[-1]['grasp_alignment_tolerance_m']
                docks = [row for row in result['stages'] if row.get('laser_alignment')]
                if docks:
                    assert mode == 'nav' and withdrawal_verified(result)
                    assert [row['phase'] for row in docks] == ['to_object_arrived', 'carry_arrived']
                    for row, name in zip(docks, ('pickup_table', 'drop_table')):
                        fit = row['laser_alignment']
                        assert fit['support'] == name and fit['scans'] >= 2 and fit['beams'] >= 30
                        assert math.dist(fit['pose'][:2], row['final_pose'][:2]) == pytest.approx(
                            row['laser_error_m'], abs=.0001)
                    laser_recorded = True
                    reverse = [row for row in result['stages'] if row.get('reverse_alignment')]
                    if reverse:
                        assert [row['phase'] for row in reverse] == ['carry_laser_backoff', 'clear_laser_backoff']
                        for row, dock in zip(reverse, docks):
                            fit = row['reverse_alignment']
                            assert fit['support'] == dock['laser_alignment']['support']
                            assert fit['stamp'] > dock['laser_alignment']['stamp']
                            assert fit['scans'] >= 2 and fit['beams'] >= 30
                        reverse_recorded = True
                        if all(row.get('approach_tf') for row in docks):
                            for row in docks:
                                transform = row['approach_tf']
                                assert transform['frame'] == 'base_footprint' and transform['samples'] > 0
                                assert 0. <= transform['max_age_s'] <= .45
                                assert 0. < transform['stamp'] < row['laser_alignment']['stamp']
                            approach_recorded = True
                if 'camera and encoder footprint' in screen.get('task', ''):
                    from robot_lab_utils.fetch_receipt import camera_footprint_verified
                    assert report['camera_footprint_verified'] and camera_footprint_verified(result)
                if 'encoder carry' in screen.get('task', ''):
                    from robot_lab_utils.fetch_receipt import encoder_carry_verified
                    assert report['encoder_carry_verified'] and encoder_carry_verified(result)
                if 'two-table pickup' in screen.get('task', ''):
                    assert report['laser_arm_plans_verified'] and laser_arm_plans_verified(result)
                if 'calibrated height' in screen.get('task', ''):
                    heights = profile['pick_place']['mobile']['dock_base_z_m']
                    assert laser_arm_plans_verified(result, dock_base_z=heights)
                if 'scan-based placement' in screen.get('task', ''):
                    assert report['localized_fetch_verified'] and localized_fetch_verified(result)
                    scan = docks[-1]['laser_alignment']
                    assert result['plan']['place_base_laser_stamp_s'] == scan['stamp']
                    x, y, _, yaw = result['plan']['place_base_measured']
                    assert [x, y, yaw] == pytest.approx(scan['pose'], abs=.000051)
                    motion = docks[-1]['pad_motion']
                    assert motion['samples'] > 1 and motion['last_stamp_s'] > motion['first_stamp_s']
                    assert all(math.isfinite(motion['peak_shift_m'][side]) for side in ('left', 'right'))
                if 'survey' in screen.get('task', ''):
                    survey, = [s for s in result['stages'] if s.get('phase') == 'survey' and s.get('frames_used')]
                    grasp = result['perceived']
                    assert survey['frames_used'] >= 3 and survey['stamp_s'] < grasp['stamp_s']
                    assert grasp['survey_delta_m'] == pytest.approx(math.dist(survey['position'], grasp['position']))
                if backend == 'mujoco' and result.get('pose_source') == 'rgbd' and (not docks or can):
                    views = report['camera_sample']['frames']
                    for kind in ('rgb', 'depth', 'info'):
                        assert views['base_' + kind]['frame'] == 'oakd_rgb_camera_optical_frame'
                        assert views['overhead_' + kind]['frame'] == result['perceived']['camera_frame']
                    assert views['overhead_rgb']['sha256'] != views['base_rgb']['sha256']
                    dual_recorded = True
                parameters = report.get('observer', {}).get('amcl_parameters', {})
                beam_recorded |= parameters.get('laser_model_type') == 'beam'
                if mode == 'nav':
                    assert loaded_nav2_outcome(result) in ('handoff', 'arrived')
                    assert withdrawal_verified(result)
                if withdrawal_verified(result):
                    verified.add((backend, mode))
            if backend == 'mujoco' and 'RGB-D' in screen.get('task', ''):
                assert dual_recorded
            if 'laser docking' in screen.get('task', ''):
                assert laser_recorded
            if 'laser-guided reversal' in screen.get('task', ''):
                assert reverse_recorded
            if 'map approach' in screen.get('task', ''):
                assert approach_recorded
            if 'beam AMCL' in screen.get('task', ''):
                assert beam_recorded
    # Older receipts predate continuous post-release observation. Require
    # a full withdrawal record for each backend advertised in Display.
    assert {(name, 'display') for name in ('gazebo', 'isaac', 'pybullet', 'mujoco')} <= verified
    assert {('pybullet', 'nav'), ('mujoco', 'nav')} <= verified


def test_f100_display_badge_requires_matching_measured_release(monkeypatch, tmp_path):
    repo = Path(__file__).resolve().parents[3]
    monkeypatch.syspath_prepend(str(repo / 'scripts'))
    from provision_myagv_pro import recorded_f100_fetch

    proof = repo / 'docs/status/evidence/r143-pro630-f100-2026-11-20/gui-fetch-custody-2026-11-21.json'
    recordings = json.loads(proof.read_text())
    completed = next(trial for trial in recordings if trial['run'] == 11)
    digest = completed['result']['model_sha256']
    robot = 'asset_elephant_myagv_pro_pro630_f100'
    assert recorded_f100_fetch(proof, robot, digest) == 'mobile_fetch_lab_f100'
    assert recorded_f100_fetch(proof, robot, 'changed model') is None
    retreat = next(stage for stage in completed['result']['stages'] if stage.get('stage') == 'retreat')
    retreat['inside_support'] = False
    failed = tmp_path / 'unsupported.json'
    failed.write_text(json.dumps(recordings))
    assert recorded_f100_fetch(failed, robot, digest) is None


@pytest.mark.parametrize('simulator', ['pybullet', 'isaac'])
def test_f100_preset_badge_requires_all_measured_followers(monkeypatch, tmp_path, simulator):
    repo = Path(__file__).resolve().parents[3]
    monkeypatch.syspath_prepend(str(repo / 'scripts'))
    from provision_myagv_pro import recorded_f100_preset_travel

    prefix = 'bullet' if simulator == 'pybullet' else 'isaac'
    proof = repo / 'docs/status/evidence/r143-pro630-f100-2026-11-20' / f'{prefix}-gui-gripper-confirmed.json'
    report = json.loads(proof.read_text())
    digest = report.get('model_sha256') or report['selected_description_sha256']
    robot = report['robot']
    followers = list(report['gripper']['open']['followers'])
    assert len(followers) == 5
    assert recorded_f100_preset_travel(proof, robot, digest, followers, simulator) == 'nav_empty'
    assert recorded_f100_preset_travel(proof, robot, 'changed model', followers, simulator) is None
    assert recorded_f100_preset_travel(proof, robot, digest, followers, 'gazebo') is None
    report['gripper']['close']['followers'].pop(followers[0])
    failed = tmp_path / 'incomplete-jaw-data.json'
    failed.write_text(json.dumps(report))
    assert recorded_f100_preset_travel(failed, robot, digest, followers, simulator) is None


def test_f100_nav_badge_requires_both_costmaps_and_the_exact_drive_contract(monkeypatch, tmp_path):
    repo = Path(__file__).resolve().parents[3]
    monkeypatch.syspath_prepend(str(repo / 'scripts'))
    from provision_myagv_pro import recorded_f100_navigation

    path = repo / 'docs/status/evidence/r143-pro630-f100-2026-11-20/nav-gui-fetch-confirmed.json'
    proof = json.loads(path.read_text())
    damping = {'pro630_joint1_to_base': 12.}
    assert recorded_f100_navigation(path, proof['robot'], proof['model_sha256'], damping, 5.) == 'mobile_fetch_lab_f100'
    assert recorded_f100_navigation(path, proof['robot'], proof['model_sha256'], damping, 6.) is None
    result = proof['pick_place']['result']
    receipt = next(stage for stage in result['stages'] if stage.get('phase') == 'carry_footprint_ready')
    receipt['consumers'] = ['local']
    altered = tmp_path / 'missing-costmap.json'
    altered.write_text(json.dumps(proof))
    assert recorded_f100_navigation(altered, proof['robot'], proof['model_sha256'], damping, 5.) is None


@pytest.fixture(scope='module')
def composed(tmp_path_factory):
    root = Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))
    arm_root = root / 'external_assets/sources/elephant_mycobot_ros2' / REVISION
    if not (arm_root / myagv_pro630.ARM_URDF).is_file():
        pytest.skip('Official mycobot_ros2 source not provisioned on this host')
    pytest.importorskip('trimesh')
    pytest.importorskip('pybullet')
    base = ET.fromstring('<robot name="base"><link name="base_link"/></robot>')
    articulation, receipt = myagv_pro630.compose(base, arm_root, tmp_path_factory.mktemp('meshes'))
    return base, articulation, receipt


def test_arm_is_prefixed_and_fixed_to_the_deck(composed):
    base, articulation, _ = composed
    names = [link.get('name') for link in base.findall('link')]
    assert names[0] == 'base_link' and all(n.startswith('pro630_') for n in names[1:])
    mount = base.find("joint[@name='pro630_mount_joint']")
    assert mount.get('type') == 'fixed' and mount.find('parent').get('link') == 'base_link'
    assert mount.find('origin').get('xyz') == '0 0 0.22'
    assert len(articulation['joints']) == 6 and articulation['panel'] == 'arm'


def test_declared_masses_limits_and_effort_floor(composed):
    base, articulation, receipt = composed
    masses = [float(link.find('inertial/mass').get('value')) for link in base.findall('link')[1:]]
    assert sum(masses) == pytest.approx(myagv_pro630.ARM_MASS_KG, rel=1e-6) and min(masses) > 0
    for name, spec in articulation['joints'].items():
        joint = base.find("joint[@name='%s']" % name)
        assert float(joint.find('limit').get('velocity')) == myagv_pro630.MAX_JOINT_SPEED
        assert float(joint.find('limit').get('effort')) == spec['effort'] >= 5.
        gravity = receipt['estimates']['gravity_torque_nm'][name]
        assert spec['effort'] >= myagv_pro630.EFFORT_MARGIN * gravity    # carries the rated payload
    assert 'arm masses and inertias (vendor publishes no weight)' in receipt['declared_estimates']


def test_contract_accepts_the_composed_arm(composed, tmp_path):
    base, articulation, _ = composed
    path = tmp_path / 'composed.urdf'
    path.write_text(ET.tostring(base, encoding='unicode'))
    contract = URDFArticulation(articulation, path.read_text(), str(path))
    assert set(contract.joints) == set(articulation['joints'])
    assert base_motion_limits(articulation) == (.10, .20)


def test_vendor_f100_preserves_the_mount_and_normalizes_follower_coordinates(composed, tmp_path):
    root = Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))
    source = root/'external_assets/sources/elephant_pro630_f100'/F100_REVISION
    if not (source/myagv_pro630.F100_URDF).is_file():
        pytest.skip('Vendor Pro630 F100 source not provisioned on this host')
    bare_model, bare_config, _ = composed
    model, config = copy.deepcopy(bare_model), copy.deepcopy(bare_config)
    receipt = myagv_pro630.attach_f100(model, config, source, tmp_path/'meshes')
    assert len(model.findall('link')) == len(bare_model.findall('link')) + 10
    assert len(config['couplings']) == 5 and len(receipt['reversed_follower_axes']) == 3
    for joint in bare_model.findall('joint'):
        assert ET.tostring(model.find(f"joint[@name='{joint.get('name')}']")) == ET.tostring(joint)
    mount = model.find("joint[@name='pro630_joint6_to_gripper_connect']")
    assert mount.find('parent').get('link') == 'pro630_link6'
    grasp = receipt['grasp_reference']
    reference = model.find(f"joint[@name='{grasp['frame']}_joint']")
    assert reference.find('parent').get('link') == 'pro630_gripper_base'
    assert grasp['nominal']['gap_m'] == pytest.approx(.04, abs=.005)
    gaps = [sample['gap_m'] for sample in grasp['aperture_samples']]
    assert gaps == sorted(set(gaps)) and gaps[-1] == pytest.approx(.109, abs=.001)
    for side in ('left', 'right'):
        jaw = f'gripper_{side}1'
        part = model.find(f"link[@name='pro630_{jaw}']")
        assert [collision.get('name') for collision in part.findall('collision')] == [
            f'pro630_{jaw}_{label}_contact' for label in ('mount', 'finger', 'pad')]
        assert receipt['jaw_collision'][jaw]['pad']['sha256']
    leader, = config['grip_joints']
    assert leader in config['joints'] and config['joints'][leader]['effort'] == .8
    for follower, spec in config['couplings'].items():
        urdf_joint = model.find(f"joint[@name='{follower}']")
        assert spec == dict(joint=leader, multiplier=1., offset=0., mechanical=True, passive=True)
        assert urdf_joint.find('mimic').get('multiplier') == '1'
        assert float(urdf_joint.find('axis').get('xyz').split()[-1]) == (-1. if follower in receipt['reversed_follower_axes'] else 1.)
    output = tmp_path/'pro630_f100.urdf'
    output.write_text(ET.tostring(model, encoding='unicode'))
    contract = URDFArticulation(config, output.read_text(), output)
    assert len(contract.masters) == 7 and len(contract.joints) == 12
    fixture = '<mujoco><worldbody><body>' + ''.join(
        f'<joint name="{name}"/>' for name in contract.joints) + '</body></worldbody></mujoco>'
    compiled = ET.fromstring(add_mujoco_articulation_actuators(fixture, contract))
    assert {item.get('joint') for item in compiled.findall('actuator/general')} == set(contract.masters)
    expected = {leader: .003, **dict.fromkeys(contract.couplings, .00015)}
    assert {item.get('name'): float(item.get('armature'))
            for item in compiled.findall('worldbody//joint[@armature]')} == expected


@pytest.mark.parametrize('limits', [[.2, .2], [.1, .5], [0, .1], [-.1, .1]])
def test_base_motion_limits_are_bounded(limits):
    with pytest.raises(ValueError):
        base_motion_limits({'base_motion_limits': limits})
    assert base_motion_limits({}) == DEFAULT_BASE_MOTION_LIMITS
