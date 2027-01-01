"""Mobile Fetch stays private until both controllers pass on the same backend."""
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import pytest

from robot_lab_utils.urdf_base import fixed_to_world
from robot_lab_utils.local_arm_bench import REVISION, WHEELS

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
from screen_fetch_mobile import drive_complete, prepare


@pytest.mark.parametrize('backend', ['mujoco', 'pybullet', 'isaac'])
def test_local_fetch_drive_and_joint_ownership(tmp_path, backend):
    store = Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))/'external_assets'
    original = store/'models/asset_fetch'/REVISION/'model.urdf'
    if not original.exists():
        pytest.skip('Pinned local import absent')
    before = original.read_bytes()
    _, profile, _ = prepare(store, tmp_path, backend)
    assert original.read_bytes() == before
    model = Path(profile['xacro']).read_text()
    assert not fixed_to_world(model)
    root = ET.fromstring(model)
    for end in ('front', 'back'):
        assert root.find(f"link[@name='lab_{end}_support']/collision/geometry/sphere") is not None
    for link in ('base_link', 'l_gripper_finger_link', 'r_gripper_finger_link'):
        inertia = root.find(f"link[@name='{link}']/inertial/inertia")
        axes = [float(inertia.get(k)) for k in ('ixx', 'iyy', 'izz')]
        assert min(axes) > 0 and 2 * max(axes) < sum(axes)
    servo = profile['articulation']
    assert servo['joints']['shoulder_pan_joint']['max_velocity'] == .12
    assert not servo.get('fixed_base') and not servo.get('isaac_zero_rate_brake')
    assert set(servo['joints']).isdisjoint(WHEELS)
    assert len(servo['joints']) == 12
    drive = profile['drive']
    assert drive['left_wheel_joint'] == 'l_wheel_joint'
    assert drive['wheel_separation'] == .37476 and drive['wheel_force_limit'] == 8.85
    assert profile['supported_modes'] == ['display']


def test_loss_screen_requires_motion_before_silence():
    row = dict(phase='straight', measured=dict(vx=0., vy=0., wz=0.))
    report = dict(odom='/odom/ground_truth', cmd_topic='/cmd_vel', phase_clock='sim', phases=[row],
                  publisher_loss=dict(duration_s=3., tail_vx_mps=0., tail_wz_rps=0., coast_distance_m=.05))
    assert not drive_complete(report, True)
    row['measured']['vx'] = .18
    assert drive_complete(report, True)
    assert not drive_complete(report)
    report['publisher_loss']['tail_wz_rps'] = .2
    assert not drive_complete(report, True)


def test_silence_stays_on_simulation_clock_at_half_speed(monkeypatch):
    from types import SimpleNamespace
    pytest.importorskip('rclpy')
    import sim_drive_check as check

    node = SimpleNamespace(samples=[(0., 0., 0., 0., 0.)], _dt=check.DriveCheck._dt)
    wall = [0.]
    monkeypatch.setattr(check, 'time', SimpleNamespace(monotonic=lambda: wall[0]))

    def advance(node, timeout_sec):
        wall[0] += .25
        stamp = wall[0] / 2.
        node.samples.append((wall[0], stamp, .1 * min(stamp, 1.), 0., 0.))

    monkeypatch.setattr(check.rclpy, 'spin_once', advance)
    result = check.DriveCheck.run_silence(node, 3., use_sim_time=True)
    assert result['duration_s'] == 3. and wall[0] == 6.
    assert result['coast_distance_m'] == .1 and result['tail_vx_mps'] == 0.


def test_bullet_contact_change_preserves_only_other_backends():
    from screen_fetch_mobile import compatible_profile
    prior = dict(supported_simulators=['isaac', 'mujoco'], articulation=dict(joints={'arm': {}}))
    current = dict(articulation=dict(prior['articulation'], pybullet_support_contacts=['caster']))
    assert compatible_profile(prior, current, 'pybullet')
    assert not compatible_profile(prior, current, 'mujoco')
    prior['supported_simulators'].append('pybullet')
    assert not compatible_profile(prior, current, 'pybullet')
    prior['supported_simulators'].pop()
    current['articulation']['joints'] = {}
    assert not compatible_profile(prior, current, 'pybullet')


def test_fetch_workflows_are_opt_in_and_bound_to_local_display_receipts():
    from robot_lab_utils.asset_support import experimental_asset_profile
    from robot_lab_utils.installed_assets import installed_profiles
    from robot_lab_utils.fetch_mobile import experimental_workflows

    profile = installed_profiles('robots').get('asset_fetch_drive')
    if not profile:
        pytest.skip('Mobile Fetch has not been registered here')
    assert experimental_asset_profile(profile)['supported_modes'] == ['display']
    enabled = experimental_asset_profile(profile, True)
    for backend in profile['supported_simulators']:
        assert set(enabled['supported_modes_by_simulator'][backend]) == {'display', 'loc', 'slam', '3d_slam', 'nav'}
    assert 'gazebo' not in enabled['supported_modes_by_simulator']
    raw = {key: value for key, value in profile.items() if key != 'experimental_modes_by_simulator'}
    changed = [dict(screen, model_sha256='0'*64) for screen in raw['runtime_screens']]
    assert 'experimental_modes_by_simulator' not in experimental_workflows(dict(raw, runtime_screens=changed))
