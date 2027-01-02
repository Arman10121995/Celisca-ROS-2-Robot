"""Owned Nav2 action transitions in the mobile pick-and-place node."""
from concurrent.futures import Future
import importlib.util
import json
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest


@pytest.fixture
def pick_place():
    pytest.importorskip('rclpy')
    path = Path(__file__).resolve().parents[1]/'scripts/urdf_pick_place.py'
    spec = importlib.util.spec_from_file_location('urdf_pick_place', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_calibrated_close_meters_only_the_shaft_during_closure(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.close_pad_force = None
    node.spec = SimpleNamespace(aperture=[(0., 0.), (1., .10)])
    node.measured = lambda: {'shaft': .36}
    close = {'name': 'close', 'fingers': {'shaft': .31}}
    outputs = [node._stage_fingers(close)['shaft'] for _ in range(7)]
    assert outputs == pytest.approx([.35, .34, .33, .32, .31, .31, .31])
    release = {'name': 'release', 'fingers': {'shaft': 1.}}
    assert node._stage_fingers(release) == release['fingers']


def test_force_limited_grasp_uses_named_bilateral_load_through_placement(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.spec = SimpleNamespace(aperture=[(0., 0.), (1., .10)])
    node.measured = lambda: {'shaft': .50}
    node.min_pad_force = .1
    node.close_pad_force = .7
    node.task = {'object': 'block'}
    pads = {'other': {'left': 1., 'right': 1.}, 'block': {'left': 0., 'right': 1.}}
    node.state = {'grip_contacts': {'normal_force_n': pads}}
    close = {'name': 'close', 'fingers': {'shaft': .31}}
    assert node._stage_fingers(close)['shaft'] == pytest.approx(.49)
    pads['block']['left'] = .8
    assert node._stage_fingers(close)['shaft'] == pytest.approx(.49)
    node.task['loaded_grip'] = close['fingers']
    for name in ('lift', 'over_support', 'lower'):
        assert node._stage_fingers({'name': name, 'fingers': {'shaft': .31}})['shaft'] == pytest.approx(.49)
    assert node._stage_fingers({'name': 'release', 'fingers': {'shaft': 1.}}) == {'shaft': 1.}


def test_compound_release_accepts_a_settled_heading_but_rejects_rotation(pick_place, monkeypatch):
    from robot_lab_mujoco.arm_pick_place import Box, CompoundPayload

    node = object.__new__(pick_place.PickPlace)
    identity = (1., 0., 0., 0.)
    part = Box('foot', (0., 0., -.012), identity, (.068, .061, .02))
    payload = CompoundPayload('part', (.5, .25, .322), identity, part.size, 'compound', parts=(part,))
    table = Box('table', (.5, .25, .15), identity, (.30, .30, .30))
    node.supports = {'table': table}
    heading = (math.cos(.155), 0., 0., math.sin(-.155))
    node.truth = {'part': [*payload.position, *heading]}
    node.truth_at = 2.
    monkeypatch.setattr(pick_place, '_now', lambda: 2.)
    task = dict(object='part', support='table', obj=payload, plan={'place_orientation': identity},
                wait_until=2., rest_sample=payload.position, rest_orientation=heading)
    assert node._check(task, 'retreat')['passed'] is True
    task['rest_orientation'] = identity
    assert node._check(task, 'retreat')['passed'] is False
    node.truth['part'][3:] = (0., 1., 0., 0.)
    task['rest_orientation'] = (0., 1., 0., 0.)
    assert node._check(task, 'retreat')['passed'] is False


def test_return_home_needs_a_fixed_base_and_an_untouched_object(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    monkeypatch.setattr(pick_place, '_now', lambda: 2.)
    node.truth, node.truth_at, node.supports = {'cube': [.5, .2, .32, 1., 0., 0., 0.]}, 2., {'table': None}
    node._feedback_blocker = lambda source: None
    node.measured, node.config = dict, {}
    node.spec = SimpleNamespace(arm_joints=[], finger_joints=[])
    for node.mobile, value in ((True, True), (False, 'yes'), (False, 1)):
        with pytest.raises(ValueError, match='return_home'):
            node._plan(dict(object='cube', support='table', return_home=value))
    task = dict(object='cube', support='table', log=[dict(phase='start'), dict(stage='retreat', final_pose=[.5, .2, .32])])
    assert node._check(task, 'return_home')['passed'] is True
    node.truth['cube'][0] = .51
    moved = node._check(task, 'return_home')
    assert moved['passed'] is False and '10.0 mm' in moved['reason']


def test_loaded_steady_timer_renews_without_accelerating_on_a_paused_clock(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.mobile = {'carry_drive_speed_scale': .5, 'carry_drive_ramp_seconds': 2.}
    node._drive_clock = Mock(side_effect=[1., 1.02, 1.02, 1.04, .5])
    node._twist = Mock()
    phase = dict(carrying=True, sim_ramp=True)
    for speed in [0., .00075, .00075, .0015]:
        node._drive_twist(phase, 0., .30, vy=.15)
        assert node._twist.call_args.kwargs['vy'] == pytest.approx(speed)
        assert node._twist.call_args.args[1] == pytest.approx(2 * speed)
    node._drive_twist(phase, .15, .30)
    assert node._twist.call_args.args == (0., 0.)
    assert 'carry_drive_command' not in phase


def test_loaded_direct_drive_slows_and_ramps_without_delaying_stop(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.mobile = {'carry_drive_speed_scale': .5, 'carry_drive_ramp_seconds': 2.}
    node._twist = Mock()
    phase = {'carrying': True}
    monkeypatch.setattr(pick_place, '_now', lambda: 1.)
    node._drive_twist(phase, -.15, .30)
    assert node._twist.call_args.args == pytest.approx((-.00375, .0075))
    monkeypatch.setattr(pick_place, '_now', lambda: 1.05)
    node._drive_twist(phase, -.15, .30)
    assert node._twist.call_args.args == pytest.approx((-.005625, .01125))
    node._drive_twist(phase, 0., 0.)
    assert node._twist.call_args.args == (0., 0.)
    assert 'carry_drive_command' not in phase
    node._drive_twist({}, -.15, .30)
    assert node._twist.call_args.args == (-.15, .30)


def test_live_alignment_requires_tool_feedback_before_departure(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.scene_error, node.compound_shapes = '', {}
    node.task, node.truth, node.truth_at = None, {'block': [0.] * 7}, 10.
    node.state = {'initialized': True, 'grip_contacts': {}}
    node.spec = SimpleNamespace(pad_geoms=('left', 'right'), tool_body='flange', tcp_offset=[0., 0., 0.])
    node.mobile = {'align_live_grasp': True}
    node.rgbd_enabled = False
    node.base_pose = [0.] * 4
    node.base_at = node.state_at = 10.
    node.link_poses_at = -math.inf
    node.link_poses = {}
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    assert '/simulation/link_poses' in node._feedback_blocker()
    assert not node._feedback_blocker('rgbd')
    node.link_poses_at = 10.
    node.link_poses['flange'] = [0.] * 7
    assert '/simulation/link_poses' in node._feedback_blocker('truth')
    node.link_poses['flange'][3] = 1.
    assert not node._feedback_blocker('truth')
    node.link_poses_at = 8.
    assert '/simulation/link_poses' in node._feedback_blocker('truth')
    node.mobile = {'reach': .5}
    assert not node._feedback_blocker()
    node.truth_at = 9.3
    assert '/simulation/free_bodies' in node._feedback_blocker()
    node.truth_at = 10.
    node.truth.clear()
    assert '/simulation/free_bodies' in node._feedback_blocker()


def test_overhead_alignment_corrects_to_camera_instead_of_simulated_object(pick_place, monkeypatch):
    import numpy as np

    node = object.__new__(pick_place.PickPlace)
    node.mobile = {'align_live_grasp': True}
    node.workcell_rgbd = True
    node.spec = SimpleNamespace(pad_geoms=('left', 'right'))
    node._table_under = Mock(return_value=SimpleNamespace(name='pickup'))
    node._plan_grasp_alignment = Mock()
    node._tcp_truth = Mock(return_value=np.array([1.004, 0., .57]))
    node.truth = {'payload': [1.004, 0., .54, 1., 0., 0., 0.]}
    node.base_twist = (0., 0.)
    task = dict(object='payload', table='pickup', pose_source='rgbd',
                perceived=dict(position=[1.001, 0., .54], orientation_wxyz=[1., 0., 0., 0.]))
    monkeypatch.setattr(pick_place, '_now', lambda: node.base_at)
    for t in (1., 1.1, 1.2):
        node.link_poses_at = node.truth_at = node.base_at = t
        result = node._check_grasp_alignment(task, 'down_to_grasp', np.array([1., 0., .57]))
    assert result['align'] and result['alignment_target_source'] == 'rgbd'
    assert node._plan_grasp_alignment.call_args.args[3] == pytest.approx([-.003, 0.])
    node.workcell_rgbd = False
    assert node._check_grasp_alignment(task, 'down_to_grasp', None) == {'passed': True}


def test_live_alignment_checks_distinct_samples_and_refuses_remaining_offset(pick_place, monkeypatch):
    import numpy as np

    node = object.__new__(pick_place.PickPlace)
    node.mobile = {'align_live_grasp': True}
    node.spec = SimpleNamespace(pad_geoms=('left', 'right'))
    node._table_under = Mock(return_value=SimpleNamespace(name='pickup'))
    node._plan_grasp_alignment = Mock()
    node._tcp_truth = Mock(return_value=np.array([1.004, 0., .57]))
    node.truth = {'payload': [1., 0., .54]}
    node.base_twist = (0., 0.)
    task = dict(object='payload', table='pickup', pose_source='truth')
    tcp = np.array([1.0, 0., .57])
    clock = [0.]
    monkeypatch.setattr(pick_place, '_now', lambda: clock[0])

    def check(stage, timestamp):
        clock[0] = node.link_poses_at = node.truth_at = node.base_at = timestamp
        return node._check_grasp_alignment(task, stage, tcp)

    for t in (1.0, 1.0, 1.55):
        assert check('down_to_grasp', t) is None
    result = check('down_to_grasp', 2.1)
    assert result['align'] and result['live_grasp_error_m'] == pytest.approx(.004)
    node._plan_grasp_alignment.assert_called_once()
    assert node._plan_grasp_alignment.call_args.args[3] == pytest.approx([-.004, 0.])
    assert check('align_grasp', 2.65) is None
    assert check('align_grasp', 3.2) is None
    assert check('align_grasp', 3.75)['passed'] is False
    node._plan_grasp_alignment.assert_called_once()

    task = dict(object='payload', table='pickup', pose_source='truth')
    node.steady_command_timer = True
    node._sim_seconds = Mock(side_effect=[10., 11., 11.1, 11.2])
    assert check('down_to_grasp', 4.) is None
    assert check('down_to_grasp', 9.) is None  # five wall seconds, one simulated
    node._tcp_truth.return_value = np.array([1., 0., .57])
    assert check('down_to_grasp', 9.5) is None
    assert check('down_to_grasp', 10.) is None  # still includes the earlier 4 mm offset
    node._sim_seconds = Mock(return_value=11.3)
    assert check('down_to_grasp', 10.5)['passed']

    task = dict(object='payload', table='pickup', pose_source='truth')
    node._tcp_truth.return_value = None
    assert check('down_to_grasp', 11.) is None
    assert check('down_to_grasp', 16.)['passed'] is False

    # On a compliant mount an apparently stationary flange can be at
    # either turning point of the oscillation just after a raised move.
    task = dict(object='payload', table='pickup', pose_source='truth')
    node.close_max_deflection = .026
    node._sim_seconds = Mock(side_effect=[20., 20.1, 20.2, 20.3, 20.4, 20.7, 21.1, 21.2, 21.3, 21.4])
    node._tcp_truth.return_value = np.array([1.003, 0., .57])
    for t in (17., 17.1, 17.2, 17.3, 17.4):
        assert check('align_grasp', t) is None
    node._tcp_truth.return_value = np.array([1., 0., .57])
    for t in (17.7, 18.1, 18.2, 18.3):
        assert check('align_grasp', t) is None
    assert check('align_grasp', 18.4)['passed']
    node._plan_grasp_alignment.assert_called_once()
    # Run 16 lost the sample window on a 0.010006 rad/s frame
    # before one simulated second. Rebuild all five samples.
    task = dict(object='payload', table='pickup', pose_source='truth')
    node._sim_seconds = Mock(side_effect=[30., 30.6, 31., 31.1, 31.2, 31.3, 31.4])
    assert check('down_to_grasp', 20.) is None
    node.base_twist = (0., .010006)
    assert check('down_to_grasp', 25.) is None
    assert not task['grasp_alignment_samples']
    node.base_twist = (0., 0.)
    for t in (27., 27.1, 27.2, 27.3):
        assert check('down_to_grasp', t) is None
    assert check('down_to_grasp', 27.4)['passed']

    task = dict(object='payload', table='pickup', pose_source='truth')
    node._sim_seconds = Mock(return_value=32.)
    node.base_twist = (0., .011)
    assert check('down_to_grasp', 28.) is None
    assert not check('down_to_grasp', 69.)['passed']



def test_pick_place_uses_authored_collision_pose_from_measured_model_pose(pick_place, tmp_path):
    node = object.__new__(pick_place.PickPlace)
    node.object_shapes, node.object_collision_frames = {}, {}
    world = tmp_path/'shifted_object.world'
    world.write_text('''<sdf version="1.7"><world name="lab">
      <model name="block"><static>false</static>
        <link name="link"><pose>0.1 0 0 0 0 1.5707963267948966</pose>
          <inertial><mass>0.04</mass></inertial>
          <collision name="c"><pose>0.02 0 0 0 0 0.4</pose>
            <geometry><box><size>0.04 0.03 0.08</size></box></geometry>
          </collision>
        </link>
      </model>
      <model name="ball"><static>false</static>
        <link name="link"><inertial><mass>0.04</mass></inertial>
          <collision name="c"><geometry><sphere><radius>0.02</radius></sphere></geometry></collision>
        </link>
      </model>
      <model name="drawing"><static>true</static><link name="link">
        <visual name="v"><geometry><box><size>0.3 0.3 0.1</size></box></geometry></visual>
      </link></model>
      <model name="ramp"><static>true</static><pose>0 0 0 0.3 0 0</pose><link name="link">
        <collision name="c"><geometry><box><size>0.3 0.3 0.1</size></box></geometry></collision>
      </link></model>
      <model name="table"><static>true</static><pose>0 0 0 0 0 0.3</pose><link name="link">
        <collision name="top"><pose>0 0 0.52 0 0 0</pose>
          <geometry><box><size>0.3 0.3 0.04</size></box></geometry>
        </collision>
        <collision name="leg"><geometry><box><size>0.03 0.03 0.5</size></box></geometry></collision>
      </link></model>
      <model name="floor"><static>true</static><pose>0 0 -0.05 0 0 0</pose><link name="link">
        <collision name="c"><geometry><box><size>8 8 0.1</size></box></geometry></collision>
      </link></model>
      <model name="wall"><static>true</static><pose>0 0 1 0 0 0</pose><link name="link">
        <collision name="c"><geometry><box><size>0.1 4 2</size></box></geometry></collision>
      </link></model>
      <model name="pillar"><static>true</static><link name="link">
        <collision name="c"><geometry><cylinder><radius>0.2</radius><length>1</length></cylinder></geometry></collision>
      </link></model>
    </world></sdf>''')
    node.get_parameter = lambda name: SimpleNamespace(value=str(world))
    supports, sizes = node._world_boxes()
    assert sizes == {'block': [.04, .03, .08]}
    assert set(supports) == {'table'}
    assert supports['table'].top == pytest.approx(.54)
    assert sorted(box.name.split('/')[-1] for box in node.arm_obstacles) == ['floor', 'pillar', 'ramp', 'table', 'table', 'wall']
    assert [box.name.split('/')[-1] for box in node.arm_obstacles if box.floor] == ['floor']
    pillar, = [geometry for geometry in node.arm_obstacles if geometry.shape == 'cylinder']
    assert pillar.size == [.4, .4, 1.]
    assert sorted(box.name for box in node.drive_obstacles) == ['pillar', 'ramp', 'table', 'table', 'wall']
    ramp, = [box for box in node.drive_obstacles if box.name == 'ramp']
    assert ramp.size[:2] == pytest.approx([.3, .3*math.cos(.3)+.1*math.sin(.3)])
    s = math.sqrt(.5)
    node._on_truth(SimpleNamespace(data=json.dumps({'block': [2., 1., .5, s, 0., 0., s],
                                                  'ball': [0., 0., 1., 1., 0., 0., 0.]})))
    assert node.truth['block'] == pytest.approx([1.98, 1.1, .5, -math.sin(.2), 0., 0., math.cos(.2)])
    assert 'ball' not in node.truth
    node._on_truth(SimpleNamespace(data=json.dumps({'block': [2., 1., .5, 0., 0., 0., 0.]})))
    assert not node.truth


def test_compound_colliders_enter_measured_scene_and_moved_geometry_blocks_motion(pick_place, tmp_path):
    node = object.__new__(pick_place.PickPlace)
    node.object_shapes, node.object_collision_frames = {}, {}
    world = tmp_path / 'compound.world'
    world.write_text('''<sdf version="1.7"><world name="lab">
      <model name="fixture"><static>false</static><link name="body">
        <inertial><mass>1</mass></inertial>
        <collision name="base"><geometry><box><size>.10 .10 .10</size></box></geometry></collision>
        <collision name="handle"><pose>0 .22 0 0 0 0</pose>
          <geometry><cylinder><radius>.02</radius><length>.10</length></cylinder></geometry>
        </collision>
      </link></model>
    </world></sdf>''')
    node.get_parameter = lambda name: SimpleNamespace(value=str(world))
    assert node._world_boxes() == ({}, {})
    node.mobile = dict(pick_place.MOBILE_DEFAULTS)
    node._on_truth(SimpleNamespace(data=json.dumps({'fixture': [1., 0., .5, 1., 0., 0., 0.]})))
    task = dict(transit='straight', plan={})
    node._snapshot_compounds(task)
    assert not node.truth and task['plan']['compound_obstacles'] == ['fixture']
    base, handle = task['arm_obstacles']
    assert base.position == (1., 0., .5)
    assert handle.position == (1., .22, .5) and handle.shape == 'cylinder'
    assert not node._moved_compound(task)
    with pytest.raises(ValueError, match='clear of compound/fixture/'):
        node._route(task, (3., 0., 0.), (0., 0., 0., 0.), 0., .35)
    node._on_truth(SimpleNamespace(data=json.dumps({'fixture': [1., 0., .5, -1., 0., 0., 0.]})))
    assert not node._moved_compound(task)
    node._on_truth(SimpleNamespace(data=json.dumps({'fixture': [1., 0., .5, .999, 0., 0., .0447]})))
    assert node._moved_compound(task) == 'fixture'
    node._on_truth(SimpleNamespace(data='{}'))
    assert node._moved_compound(task) == 'fixture'


def test_world_loads_scaled_mesh_parts_as_obstacles_and_reports_missing_meshes(pick_place, tmp_path):
    pytest.importorskip('trimesh')
    node = object.__new__(pick_place.PickPlace)
    node.object_shapes, node.object_collision_frames = {}, {}
    mesh = tmp_path/'tetra.obj'
    mesh.write_text('v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n')
    world = tmp_path/'lab.world'
    world.write_text('''<sdf version="1.7"><world name="lab">
      <model name="fixture"><static>true</static><link name="link">
        <collision name="side"><pose>1 2 0.4 0 0 1.5707963267948966</pose><geometry>
          <mesh><uri>tetra.obj</uri><scale>0.2 0.4 0.6</scale></mesh>
        </geometry></collision>
        <collision name="missing"><geometry><mesh><uri>missing.obj</uri></mesh></geometry></collision>
      </link></model></world></sdf>''')
    node.get_parameter = lambda name: SimpleNamespace(value=str(world))
    supports, _ = node._world_boxes()
    assert not supports and node.scene_error == 'unresolved mesh missing.obj'
    obstacle, = node.arm_obstacles
    assert obstacle.shape == 'mesh'
    assert obstacle.size == pytest.approx([.2, .4, .6])
    assert obstacle.position == pytest.approx([.8, 2.1, .7])
    assert node.drive_obstacles[0].size[:2] == pytest.approx([.2, .4])


def test_preload_requires_three_strong_samples_but_does_not_change_hold_threshold(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.task = {'object': 'block'}
    node.min_pad_force, node.min_close_pad_force = .1, 1.
    node.truth, node.truth_at = {'block': [0., 0., .5]}, 10.
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    stage = dict(name='close')
    loads = {'left': .14, 'right': 4.77}
    contacts = {'normal_force_n': {'block': loads}}
    node.state = {'grip_contacts': contacts}
    for i, load in enumerate((2., 2., .14, 2., 2., 2.)):
        contacts['sim_time_s'] = 1. + i/10
        loads['left'] = load
        assert node._pad_check('block')['passed']
        assert node._pads_settled(stage) == (i == 5)


def test_can_preload_applies_only_to_the_named_payload_before_lift(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.close_preloads = {'fetch_can': 2.}
    node.min_pad_force = node.min_close_pad_force = .1
    node.truth_at = 10.
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    for name, stage, ready in (('fetch_can', 'close', False), ('fetch_block', 'close', True),
                               ('fetch_can', 'lift', True)):
        node.task = dict(object=name)
        node.truth = {name: [1.36, 0., .545]}
        loads = dict(left=1.82, right=3.)
        node.state = dict(grip_contacts=dict(normal_force_n={name: loads}))
        phase = dict(name=stage)
        for i in range(3):
            node.state['grip_contacts']['sim_time_s'] = 1. + i/10
            assert node._pads_settled(phase) == (ready and i == 2)
        if not ready:
            loads['left'] = 2.
            for i in range(3):
                node.state['grip_contacts']['sim_time_s'] = 1.3 + i/10
                assert node._pads_settled(phase) == (i == 2)


def test_pad_settling_needs_independent_bilateral_load_and_stable_payload(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.task = {'object': 'block'}
    node.min_pad_force = .1
    node.truth, node.truth_at = {'block': [0., 0., .5]}, 10.
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    stage = {}
    contacts = {'sim_time_s': 2., 'normal_force_n': {'block': {'left': .9, 'right': 1.1}}}
    node.state = {'grip_contacts': contacts}
    for _ in range(4):
        assert not node._pads_settled(stage)
    contacts['sim_time_s'] = 2.1
    assert not node._pads_settled(stage)
    contacts['sim_time_s'] = 2.2
    node.truth['block'] = [.008, 0., .5]
    assert not node._pads_settled(stage)
    contacts['sim_time_s'] = 2.3
    assert not node._pads_settled(stage)
    contacts['sim_time_s'] = 2.4
    assert node._pads_settled(stage)
    contacts['normal_force_n']['block']['right'] = 0.
    assert not node._pads_settled(stage)
    assert not stage['pad_settle']
    assert not node._pads_lost(stage, 'block')
    monkeypatch.setattr(pick_place, '_now', lambda: 10.5)
    assert node._pads_lost(stage, 'block')
    contacts['normal_force_n']['block']['right'] = .5
    assert not node._pads_lost(stage, 'block')
    assert 'pads_lost_at' not in stage


def test_shifted_calibrated_grasp_reapproaches_the_original_support_once(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.config = {'retry_shifted_grasp': True}
    node.spec = SimpleNamespace(pad_geoms=('left_pad', 'right_pad'))
    node._pad_check = lambda name: {'pad_normal_force_n': {'left': 0., 'right': .3}}
    node._table_under = lambda name: SimpleNamespace(name='pickup')
    node._plan_arm = Mock()
    node.carried_footprint = None
    node.state = {'coupling_error': {'follower': .12}}
    node.truth = {'block': [.02, 0., .5, 1., 0., 0., 0.]}
    phase = {'name': 'pick'}
    task = dict(object='block', table='pickup', object_start=[0., 0., .5], pose_source='rgbd', log=[])
    assert not node._retry_after_close_timeout(task, phase)
    task['pose_source'] = 'truth'
    task['table'] = 'different support'
    assert not node._retry_after_close_timeout(task, phase)
    task['table'] = 'pickup'
    assert node._retry_after_close_timeout(task, phase)
    assert task['log'][0]['displacement_m'] == .02
    assert task['log'][0]['max_follower_error_rad'] == .12
    assert task['object_start'] == [0., 0., .5]
    assert task['reapproach_support'] == 'pickup'
    assert not node._retry_after_close_timeout(task, phase)
    node._plan_arm.assert_called_once_with(task, phase, reapproach=True)


@pytest.mark.parametrize('slow', [False, True])
def test_retry_uses_fresh_post_retract_pose_on_the_same_support(pick_place, monkeypatch, slow):
    node = object.__new__(pick_place.PickPlace)
    node.steady_command_timer = slow
    node.truth_sim_time = 1.
    node.mobile, node.base_twist = True, (0., 0.)
    task = dict(object='block', object_start=[0., 0., .5], reapproach_support='pickup')
    node.truth = {'block': [.02, 0., .5]}
    node.truth_at = 10.
    node._table_under = lambda name: SimpleNamespace(name='pickup')
    monkeypatch.setattr(pick_place, '_now', lambda: node.truth_at + .05)
    assert node._check(task, 'retract_grasp') is None
    assert node._check(task, 'retract_grasp') is None
    node.truth['block'][0] = .031
    node.truth_sim_time += .1
    node.truth_at += .1
    assert node._check(task, 'retract_grasp') is None
    for _ in range(2):
        node.truth_sim_time += .1
        node.truth_at += .6 if slow else .1
        result = node._check(task, 'retract_grasp')
    assert result['passed'] and result['samples'] == 3
    node._table_under = lambda name: SimpleNamespace(name='another table')
    assert not node._check(task, 'retract_grasp')['passed']


def test_pregrasp_anchor_catches_heading_drift_after_base_stops(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.base_pose, node.base_twist = (.8808, -.0004, -.0034, -.0146), (.0, .0)
    node.truth, node.base_at, node.truth_at = {'block': [1.36, 0., .545]}, 10., 10.
    node._table_under = lambda name: SimpleNamespace(name='pickup')
    monkeypatch.setattr(pick_place, '_now', lambda: 10.1)
    task = dict(object='block', table='pickup', pregrasp_still_since=9.,
                scene=SimpleNamespace(base=(.883, .0004, -.0036, -.0237)),
                obj=SimpleNamespace(position=[1.36, 0., .545]))
    first = node._check_pregrasp_anchor(task, [1.361, 0., .60])
    assert first['passed'] and first['replan']
    assert first['projected_tool_drift_m'] == pytest.approx(.00417, abs=.0001)
    task.update(pregrasp_replans=1, pregrasp_previous_drift=.01763)
    assert node._check_pregrasp_anchor(task, [1.361, 0., .60])['replan']
    task.update(pregrasp_replans=2, pregrasp_previous_drift=.00417)
    assert not node._check_pregrasp_anchor(task, [1.361, 0., .60])['passed']
    task['scene'].base = node.base_pose
    second = node._check_pregrasp_anchor(task, [1.361, 0., .60])
    assert second['passed'] and not second['replan']
    task.update(pose_source='rgbd', object_start=list(node.truth['block']))
    task['obj'].position = [1.357, 0., .545]  # 3 mm camera bias, stationary object
    assert node._check_pregrasp_anchor(task, [1.361, 0., .60])['payload_drift_m'] == 0.
    node.base_twist = (.05, .0)
    assert node._check_pregrasp_anchor(task, [1.361, 0., .60]) is None

    node.steady_command_timer = True
    task['transit'] = 'nav2'
    node.base_twist = (0., 0.)
    node._sim_seconds = Mock(side_effect=[1., 1.1, 1.51])
    assert node._check_pregrasp_anchor(task, [1.361, 0., .60]) is None
    node.base_at = node.truth_at = 11.
    monkeypatch.setattr(pick_place, '_now', lambda: 11.)
    assert node._check_pregrasp_anchor(task, [1.361, 0., .60]) is None
    assert node._check_pregrasp_anchor(task, [1.361, 0., .60])['passed']


def test_holonomic_dock_corrects_the_measured_pose_after_settling(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.base_pose = (.8686, .01, -.002, -.0531)
    node.base_at, node.base_twist, node.state = 10., (0., 0.), {}
    node.drive_obstacles, node.mobile = [], {'holonomic_docking': True, 'base_radius': .37}
    node.dock_tolerance = .01
    node._twist, node._next_phase = Mock(), Mock()
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    task = dict(interlock={'drive_ticks': 0}, log=[])
    goal = dict(x=.89, y=0., yaw=0.)
    phase = dict(name='to_object', started=9., waypoints=[goal], waypoint=0, at_point=True)
    node._drive(task, phase)
    args, kwargs = node._twist.call_args
    assert args[0] > 0 and args[1] > 0 and kwargs['vy'] < 0
    assert math.hypot(args[0], kwargs['vy']) <= pick_place.HOLONOMIC_DOCK_SPEED_MPS
    assert phase['precision_dock'] == goal
    node.mobile['dock_linear_speed_floor_mps'] = .014
    node.base_pose = (.879, 0., -.002, .01)
    node._drive(task, phase)
    args, kwargs = node._twist.call_args
    assert math.hypot(args[0], kwargs['vy']) == pytest.approx(.014)
    assert args[1] == 0.0
    phase.update(waypoint=1, still=9.)
    node._drive(task, phase)
    assert phase['waypoint'] == 0 and phase['dock_recaptures'] == 1
    node._next_phase.assert_not_called()
    node.base_pose = (.886, .003, -.002, .01)
    phase.update(waypoint=1, still=9.)
    phase['name'] = 'to_object'
    node._drive(task, phase)
    node._next_phase.assert_called_once_with(task)
    assert task['log'][0]['dock_recaptures'] == 1


def test_handoff_compares_amcl_at_the_scan_stamp_without_extrapolation(pick_place):
    from collections import deque

    node = object.__new__(pick_place.PickPlace)
    node.odom_history = deque(maxlen=512)
    node.base_frame = 'base'

    def pose(msg, ms, x, yaw):
        msg.header.stamp.sec, ms = divmod(ms, 1000)
        msg.header.stamp.nanosec = ms * 1_000_000
        msg.pose.pose.position.x = x
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        return msg

    node._on_odom(pose(pick_place.Odometry(), 1000, .1, math.pi-.05))
    node._on_amcl(pose(pick_place.PoseWithCovarianceStamped(), 1050, .11, math.pi))
    assert node._localization_at_sample() is None
    node._on_odom(pose(pick_place.Odometry(), 1100, .12, -math.pi+.05))
    sample = node._localization_at_sample()
    assert sample['error_m'] == sample['yaw_error_rad'] == 0.
    assert sample['travel_to_stop_m'] == .01 and sample['age_at_stop_s'] == .05
    node._on_odom(pose(pick_place.Odometry(), 1500, .2, 0.))
    node._on_amcl(pose(pick_place.PoseWithCovarianceStamped(), 1200, .14, 0.))
    assert node._localization_at_sample() is None  # feedback gap
    node._on_amcl(pose(pick_place.PoseWithCovarianceStamped(), 1500, .25, 0.))
    assert node._localization_at_sample()['error_m'] == .05
    node._on_odom(pose(pick_place.Odometry(), 0, 0., 0.))
    assert not node.odom_history and node._localization_at_sample() is None


def test_live_amcl_readout_is_scoped_to_the_current_goal(pick_place):
    phase = dict(name='carry', nav_goal=dict(sent=10.))
    node = SimpleNamespace(
        task=dict(phase='executing', phases=[phase]), _feedback_blocker=lambda: None,
        _localization_at_sample=Mock(return_value=dict(stamp_s=7., age_at_stop_s=.3, error_m=.02)),
        amcl_at=9., state_pub=Mock(), stopping_nav=False, message='Carrying',
        truth={}, supports={}, mobile=True, rgbd_enabled=False, _nav2_ready=lambda: True,
        _approach_ready=Mock(return_value=True),
        rgbd_bindings={}, workcell_rgbd=False, last_result=None)

    def scan():
        pick_place.PickPlace._publish_state(node)
        return json.loads(node.state_pub.publish.call_args.args[0].data)['nav2_scan']

    assert scan() is None
    node.amcl_at = 11.
    assert scan() == dict(stamp_s=7., age_s=.3, error_m=.02)
    node._localization_at_sample.return_value = None
    assert scan() is None
    phase['nav_goal'] = None
    assert scan() is None
    assert node._localization_at_sample.call_count == 2
    phase['approach_tf'] = dict(frame='base_footprint', samples=1, age_s=.02)
    node._approach_ready.return_value = False
    phase['approach_wait'] = 12.
    scan()
    state = json.loads(node.state_pub.publish.call_args.args[0].data)
    assert not state['nav2_available'] and state['approach_tf'] is None
    node._approach_ready.return_value = True
    phase.pop('approach_wait')
    scan()
    state = json.loads(node.state_pub.publish.call_args.args[0].data)
    assert state['nav2_available'] and state['approach_tf'] == phase['approach_tf']


def test_contact_motion_uses_distinct_bilateral_samples_in_the_selected_pads(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.min_pad_force = .1
    phase = dict(carrying=True)
    forces = dict(left=1., right=1.)
    contacts = dict(normal_force_n={'can': forces}, sim_time_s=10.)
    node.state = dict(grip_contacts=contacts)
    assert not node._pads_lost(phase, 'can')
    assert 'pad_motion' not in phase
    contacts['pad_center_m'] = {'can': dict(left=[0., 0., 0.], right=[0., 0., 0.])}
    node._pads_lost(phase, 'can')
    contacts['pad_center_m'] = {'can': dict(left=[.003, .004, 0.], right=[0., 0., .002])}
    node._pads_lost(phase, 'can')
    assert phase['pad_motion']['samples'] == 1
    contacts['pad_center_stamp_s'] = contacts['sim_time_s']
    contacts['sim_time_s'] += .1
    node._pads_lost(phase, 'can')
    assert phase['pad_motion']['samples'] == 1  # still the same Harmonic sensor pair
    contacts.pop('pad_center_stamp_s')
    forces['left'] = 0.
    node._pads_lost(phase, 'can')
    assert phase['pad_motion']['samples'] == 1
    forces['left'] = 1.
    node._pads_lost(phase, 'can')
    assert phase['pad_motion']['peak_shift_m'] == pytest.approx(dict(left=.005, right=.002))
    contacts['sim_time_s'] = 1.
    node._pads_lost(phase, 'can')
    assert phase['pad_motion']['samples'] == 1 and not any(phase['pad_motion']['peak_shift_m'].values())


def test_carry_pad_readout_distinguishes_zero_from_missing_feedback(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.min_pad_force = .7
    pair = {'left': 2.7}
    node.state = {'grip_contacts': {'normal_force_n': {'block': pair}}}
    assert node._carry_pads('block') is None
    pair['right'] = 0.
    assert node._carry_pads('block') == {'normal_force_n': pair, 'bilateral': False}
    pair['right'] = 2.
    assert node._carry_pads('block')['bilateral']
    assert node._carry_pads('other') is None
    pair['right'] = float('nan')
    assert node._carry_pads('block') is None


def test_loaded_nav2_dock_preserves_minimum_speed_and_heading_limit(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.base_pose = (.468, 1.515, -.002, math.pi / 2)
    node.base_at = node.truth_at = 10.
    node.base_twist, node.state, node.drive_obstacles = (0., 0.), {}, []
    node.mobile = dict(holonomic_docking=True, base_radius=.37, dock_linear_speed_floor_mps=.014,
                       carry_drive_speed_scale=.5)
    node.dock_tolerance, node.dock_yaw_tolerance = .005, .01
    node.spec = SimpleNamespace(pad_geoms={})
    node.truth = {'block': [.45, 1.99, .59]}
    node._twist = Mock()
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    task = dict(interlock={'drive_ticks': 0}, log=[], object='block', transit='nav2')
    goal = dict(x=.45, y=1.515, yaw=math.pi / 2)
    phase = dict(name='carry', started=9., waypoints=[goal], waypoint=0, carrying=True)

    def command():
        phase['reference'] = node._in_base(node.truth['block'])
        node._drive(task, phase)
        args, kwargs = node._twist.call_args
        return math.hypot(args[0], kwargs['vy']), args[1]

    assert command() == pytest.approx((.014, 0.))
    task['transit'] = 'straight'
    assert command()[0] == pytest.approx(.0072)
    task['transit'] = 'nav2'
    node.mobile['carry_drive_speed_scale'] = .2
    assert command()[0] == pytest.approx(.2 * pick_place.HOLONOMIC_DOCK_SPEED_MPS)
    node.base_pose = (.45, 1.515, -.002, math.pi / 2 + .02)
    speed, yaw_rate = command()
    assert speed == 0. and yaw_rate < 0.


def test_dock_recovery_keeps_the_oriented_base_and_target_clear(pick_place):
    pytest.importorskip('shapely')
    from robot_lab_mujoco.arm_pick_place import Box

    node = object.__new__(pick_place.PickPlace)
    node.mobile = dict(pick_place.MOBILE_DEFAULTS, base_radius=.37,
                       nav_base_footprint=[[.29, .205], [.29, -.205], [-.29, -.205], [-.29, .205]])
    node.base_pose = (.4765, 1.531, -.0019, 1.5807)
    desk = Box('drop_table', (0., 2.2, .25), (1., 0., 0., 0.), (1.2, .6, .5))
    goal = dict(x=.45, y=1.515, yaw=math.pi/2)
    assert node._can_recover_dock([desk], goal)
    assert not node._can_recover_dock([desk], dict(goal, y=1.56))
    node.base_pose = (.4765, 1.61, -.0019, 1.5807)
    assert not node._can_recover_dock([desk], goal)
    node.base_pose = (.4765, 1.531, -.0019, 1.4)
    assert not node._can_recover_dock([desk], goal)


def test_pickup_margin_is_scoped_to_nav2_and_preserves_table_clearance(pick_place):
    from robot_lab_mujoco.arm_pick_place import Box

    node = object.__new__(pick_place.PickPlace)
    node.mobile = dict(pick_place.MOBILE_DEFAULTS, reach=.47, nav_pick_reach=.455, base_radius=.37)
    node.base_pose = (0., 0., 0., 0.)
    node.truth = {'block': (1.36, 0., .545)}
    table = Box('pickup', (1.6, 0., .25), (1., 0., 0., 0.), (.6, 1., .5))
    node.supports = {'pickup': table}
    node.drive_obstacles = [table]
    task = dict(object='block', table='pickup', transit='straight')
    assert node._pick_standoff(task)[0] == pytest.approx(.89)
    task['transit'] = 'nav2'
    stop = node._pick_standoff(task)
    assert stop[0] == pytest.approx(.905)
    assert node._route(task, stop, node.base_pose, 0., .37)
    node.mobile['nav_pick_reach'] = .40
    with pytest.raises(ValueError, match='clear of pickup'):
        node._route(task, node._pick_standoff(task), node.base_pose, 0., .37)
    node.mobile['nav_pick_reach'] = float('nan')
    with pytest.raises(ValueError, match='nominal reach'):
        node._pick_standoff(task)


def test_direct_mobile_legs_check_primitive_obstacles_and_keep_nav2_transit(pick_place):
    from robot_lab_mujoco.arm_pick_place import Box

    node = object.__new__(pick_place.PickPlace)
    node.mobile = dict(pick_place.MOBILE_DEFAULTS)
    # This wall blocks the transit to the run-up pose. Nav2 can route around it.
    node.drive_obstacles = [Box('hall wall', (1., 0., .8), (1., 0., 0., 0.), (.1, .3, 1.6))]
    start = (0., 0., 0., 0.)
    with pytest.raises(ValueError, match='clear of hall wall'):
        node._route({'transit': 'straight'}, (3., 0., 0.), start, 0., .35)
    assert node._route({'transit': 'nav2'}, (3., 0., 0.), start, 0., .35)[0]['nav2']

    node.drive_obstacles.append(Box('dock post', (2.9, 0., .5), (1., 0., 0., 0.), (.1, .1, 1.)))
    with pytest.raises(ValueError, match='clear of dock post'):
        node._route({'transit': 'nav2'}, (3., 0., 0.), start, 0., .35)

    node.base_pose = (1.6, 0., 0., 0.)
    with pytest.raises(ValueError, match='Retreat blocked by hall wall'):
        node._start_phase(dict(phases=[dict(kind='drive', name='clear')], phase_index=0))


def test_fetch_waits_for_the_initial_measured_arm_hold(pick_place, monkeypatch):
    from concurrent.futures import Future

    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    node = object.__new__(pick_place.PickPlace)
    node.mobile = {'hold_arm_on_fetch_start': True}
    node.stopping_nav = node.task = node.carried_footprint = None
    hold = Future()
    node.stop_client = SimpleNamespace(service_is_ready=lambda: True, call_async=lambda request: hold)
    node._plan = lambda request: {}
    node._on_request(SimpleNamespace(data='{}'))
    assert node.task['initial_arm_hold'] is hold
    node.base_pose, node.base_at = (0., 0., 0., 0.), 10.
    node._drive_clock = lambda: 0.
    node._twist = lambda linear, angular: (linear, angular)
    node._finish = lambda outcome, reason: (outcome, reason)
    phase = {'started': 10., 'name': 'to_object'}
    assert node._drive(node.task, phase) == (0., 0.)
    hold.set_result(SimpleNamespace(success=True))
    node.state = {'holding': False}
    assert node._drive(node.task, phase) == (0., 0.)
    assert 'initial_arm_hold' in node.task
    node._plan = lambda request: {}
    node.task = None
    failed_hold = Future()
    failed_hold.set_result(SimpleNamespace(success=False))
    node.stop_client.call_async = lambda request: failed_hold
    node._on_request(SimpleNamespace(data='{}'))
    assert node._drive(node.task, phase)[0] == 'failed'


def test_mobile_fetch_rejects_terrain_grade_on_direct_docking_and_retreat(pick_place, tmp_path):
    image = tmp_path / 'riser.pgm'
    row = ' '.join(['1'] * 10 + ['10'] * 6)
    image.write_text('P2\n16 16\n10\n' + '\n'.join([row] * 16) + '\n')
    world = tmp_path / 'terrain.world'
    world.write_text('''<sdf version="1.7"><world name="lab">
      <model name="riser"><static>true</static><link name="terrain">
        <collision name="field"><geometry><heightmap><uri>riser.pgm</uri>
          <size>8 8 1</size></heightmap></geometry></collision>
      </link></model></world></sdf>''')
    node = object.__new__(pick_place.PickPlace)
    node.config = {'mobile': {'base_radius': .35}}
    node.mobile = dict(pick_place.MOBILE_DEFAULTS)
    node.get_parameter = lambda name: SimpleNamespace(value=str(world))
    node._world_boxes()
    assert not node.scene_error
    start = (0., 0., 0., 0.)

    with pytest.raises(ValueError, match='riser terrain grade'):
        node._route({'transit': 'straight'}, (3., 0., 0.), start, 0., .35)
    assert node._route({'transit': 'nav2'}, (3., 0., 0.), start, 0., .35)[0]['nav2']
    with pytest.raises(ValueError, match='riser terrain grade'):
        node._route({'transit': 'nav2'}, (1.5, 0., 0.), start, 0., .35)
    node.base_pose = (1.6, 0., 0., 0.)
    with pytest.raises(ValueError, match='Retreat blocked by riser terrain grade'):
        node._start_phase(dict(phases=[dict(kind='drive', name='clear')], phase_index=0))


def test_fixed_arm_starts_with_camera_and_plans_from_its_estimate(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    node.mobile, node.look, node.config = None, {}, {}
    node.compound_shapes = {}
    node.truth, node.truth_at = {'cube': [.5, -.25, .32, 1., 0., 0., 0.]}, 10.
    node.supports = {'drop': object()}
    node.rgbd_enabled = True
    node.rgbd_bindings = {'cube': object()}
    node.spec = SimpleNamespace(arm_joints=('arm',), finger_joints=('jaw',))
    node._feedback_blocker = lambda pose_source=None: None
    node.measured = lambda: {'arm': 0., 'jaw': 0.}
    node._plan_arm = Mock()
    node._camera_stream = Mock()
    task = node._plan({'object': 'cube', 'support': 'drop', 'pose_source': 'rgbd'})
    look, arm = task['phases']
    assert look['kind'] == 'look' and look['targets'] == {}
    node._plan_arm.assert_not_called()
    node._camera_stream.assert_called_once_with('head')
    task['perceived'] = {'position': [.501, -.25, .32], 'orientation_wxyz': [1., 0., 0., 0.]}
    assert node._object_pose(task, arm) == [.501, -.25, .32, 1., 0., 0., 0.]
    node._next_phase(task)
    node._plan_arm.assert_called_once_with(task, arm)
    node._camera_stream.assert_called_with(None)


def test_camera_streams_exist_only_during_a_look(pick_place):
    # The simulators render only for subscribers; the node subscribes per look.
    node = object.__new__(pick_place.PickPlace)
    created, destroyed = [], []
    node.create_subscription = lambda kind, topic, callback, qos: created.append(topic) or topic
    node.destroy_subscription = destroyed.append
    node.camera, node.camera_subs, node.camera_qos, node.camera_kind = {'rgb': 'stale'}, [], 'qos', None
    node.camera_topics = dict(head=(('rgb', '/rgb', object), ('depth', '/depth', object)),
                              wrist=(('rgb', '/wrist/rgb', object), ('depth', '/wrist/depth', object)))
    node._camera_stream('head')
    node._camera_stream('head')
    assert created == ['/rgb', '/depth'] and node.camera == {}
    node._camera_stream(None)
    assert destroyed == ['/rgb', '/depth'] and node.camera_subs == []
    # A held look switches straight to the wrist camera's topics.
    node._camera_stream('head')
    node.camera['rgb'] = 'head frame'
    node._camera_stream('wrist')
    assert created[-2:] == ['/wrist/rgb', '/wrist/depth'] and destroyed[-2:] == ['/rgb', '/depth']
    assert node.camera == {} and node.camera_kind == 'wrist'


def test_stop_waits_for_late_nav2_acceptance_and_terminal_cancel(pick_place):
    node = object.__new__(pick_place.PickPlace)
    nav = dict(future=Future(), result=None)
    node.stopping_nav, node.task = nav, None
    node._twist = Mock()
    node._advance()
    assert node.stopping_nav is nav
    action_result = Future()
    handle = SimpleNamespace(accepted=True, get_result_async=lambda: action_result, cancel_goal_async=Mock())
    nav['future'].set_result(handle)
    node._advance()
    node._advance()
    handle.cancel_goal_async.assert_called_once_with()
    assert node.stopping_nav is nav
    action_result.set_result(SimpleNamespace(status=pick_place.GoalStatus.STATUS_CANCELED))
    node._advance()
    assert node.stopping_nav is None
    node._twist.assert_called_with(0.0, 0.0)


def test_steady_fetch_drive_keeps_renewing_but_arm_waits_for_simulation_steps(pick_place, monkeypatch):
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    node = object.__new__(pick_place.PickPlace)
    node.steady_command_timer = True
    node.stopping_nav = None
    node.state, node.state_at = {}, 10.
    node.truth, node.truth_at = {'block': []}, 10.
    node._moved_compound = lambda task: ''
    node.heartbeat_pub, node._drive, node._look, node._finish = Mock(), Mock(), Mock(), Mock()
    node._sim_seconds = Mock(return_value=4.)
    phase = {'kind': 'drive'}
    node.task = {'phases': [phase], 'phase_index': 0, 'object': 'block', 'traced': 10.}
    node._advance()
    node._advance()
    assert node._drive.call_count == 2
    node._sim_seconds.assert_not_called()

    phase['kind'] = 'look'
    node._advance()
    node._advance()
    node._look.assert_called_once_with(node.task, phase)
    node._sim_seconds.return_value += pick_place.PERIOD
    node._advance()
    assert node._look.call_count == 2
    node._sim_seconds.return_value = 1.
    node._advance()
    node._finish.assert_called_once_with('failed', 'Simulation clock reset during manipulation')
    assert node.heartbeat_pub.publish.call_count == 6


def test_arm_plan_waits_for_feedback_and_rejects_moved_payload(pick_place, monkeypatch):
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    node = object.__new__(pick_place.PickPlace)
    node.stopping_nav = None
    node.mobile = {'reach': .47}
    node.base_pose = (.89, 0., 0., 0.)
    node.base_at, node.state_at, node.truth_at = 9., 9., 9.
    node.state, node.truth = {}, {'block': [1.36, 0., .54]}
    node.heartbeat_pub, node._twist, node._finish = Mock(), Mock(), Mock()
    node.task = {'object': 'block', 'arm_plan_feedback': (9.5, node.base_pose, (1.36, 0., .54))}
    node._advance()
    node._twist.assert_called_once_with(0., 0.)
    node._finish.assert_not_called()
    node.base_at, node.state_at, node.truth_at = 10., 10., 10.
    node.truth['block'][0] += .02
    node._advance()
    node._finish.assert_called_once_with('failed', 'The base or payload moved while planning the arm route')


def test_a_fixed_arm_reads_the_state_queued_while_it_planned(pick_place, monkeypatch):
    clock = [10.95]
    monkeypatch.setattr(pick_place, '_now', lambda: clock[0])
    node = object.__new__(pick_place.PickPlace)
    node.stopping_nav, node.mobile, node.workcell_rgbd = None, {}, False
    node.base, node.base_pose, node.base_at = (0., 0., 0., 0.), None, -math.inf
    # The last messages arrived just before a planning step of 1.05 s.
    node.state, node.truth = {'status': 'heartbeat absent'}, {'block': [.46, -.25, .32]}
    node.state_at = node.truth_at = 9.88
    node.heartbeat_pub, node._finish, node._twist, node._trace = Mock(), Mock(), Mock(), Mock()
    node._moved_compound = Mock(return_value=None)
    node._check_ground = Mock()
    node.task = dict(object='block', stage_started=10.94, phases=[dict(kind='ground')], phase_index=0)
    node._require_feedback_after_planning(node.task)
    node._advance()
    node._finish.assert_not_called()
    node._check_ground.assert_not_called()
    clock[0] = 10.97
    node.state_at = node.truth_at = 10.96
    node._advance()
    node._finish.assert_not_called()
    node._check_ground.assert_called_once()
    # Feedback that never returns still ends the task.
    node.task['arm_plan_feedback'] = (11., node.base, (.46, -.25, .32))
    clock[0] = 12.1
    node._advance()
    node._finish.assert_called_once_with('failed', 'Fresh feedback did not return after arm planning')


def test_pick_limits_respect_exact_tiago_wrist_bounds_and_tighter_scene(pick_place):
    source = math.radians(120.)
    limits = {'arm_5_joint': (-2.0944, 2.0944), 'slide': (0., .3), 'finger': (0., .04)}
    pick_place._intersect_arm_limits(limits, {'arm_5_joint': (-source, source), 'slide': (-.1, .4)})
    lo, hi = limits['arm_5_joint']
    assert -source < lo < hi < source
    assert (lo, hi) == pytest.approx((-source, source), abs=1e-9)
    assert 0. <= limits['slide'][0] < limits['slide'][1] <= .3
    assert limits['finger'] == (0., .04)
    with pytest.raises(ValueError, match='slide'):
        pick_place._intersect_arm_limits(limits, {'slide': (.5, .6)})


def test_timeout_receipt_distinguishes_planned_and_accepted_joint_targets(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.state = dict(status='rejected', channels=[
        dict(name='slide', target=.2, reference=.19, measured=.18, units='m')])
    task = dict(log=[])
    stage = dict(name='down_to_grasp', targets=[dict(slide=.3)], fingers=dict(jaw=.04))
    message = node._timeout_details(task, stage)
    assert '0.1200 m' in message and 'rejected' in message
    observation, = task['log']
    assert observation['passed'] is False
    assert observation['joints']['slide'] == dict(planned=.3, target=.2, reference=.19, measured=.18, units='m')
    assert observation['joints']['jaw']['measured'] is None


@pytest.mark.parametrize('steady', [True, False])
def test_slow_fetch_arm_deadline_uses_simulation_time_with_a_wall_backstop(pick_place, monkeypatch, steady):
    node = object.__new__(pick_place.PickPlace)
    task = {'stage_started': 10., 'stage_started_sim': 5.}
    monkeypatch.setattr(pick_place, '_now', lambda: 60.)
    assert node._stage_expired({'stage_started': 10.})
    node.steady_command_timer = steady
    node._sim_seconds = Mock(return_value=15.)
    assert not node._stage_expired(task)
    node._sim_seconds.return_value = 36.
    assert node._stage_expired(task)
    node._sim_seconds.return_value = 2.
    assert node._stage_expired(task)
    node._sim_seconds.return_value = 15.
    monkeypatch.setattr(pick_place, '_now', lambda: 131.)
    assert node._stage_expired(task)


def test_rgbd_fetch_rejects_disturbed_can_before_descent(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.mobile = {'reach': .62}
    node.truth_at = 2.
    monkeypatch.setattr(pick_place, '_now', lambda: 2.)
    task = dict(object='can', object_start=[1.45, 0., .575], pose_source='rgbd')
    node.truth = {'can': [1.451, 0., .575, 1., 0., 0., 0.]}
    assert node._check(task, 'above_object')['passed']
    node.truth['can'][:3] = [1.4276, -.1126, .52]
    outcome = node._check(task, 'above_object')
    assert not outcome['passed'] and outcome['pregrasp_shift_m'] > .12
    assert 'limit 10.0 mm' in outcome['reason'] and 'Descent canceled' in outcome['reason']


def test_clearance_rejects_tip_or_shift_even_after_successful_arm_retreat(pick_place):
    node = object.__new__(pick_place.PickPlace)
    pose = [.4477, 2.0444, .575, 1., 0., 0., 0.]
    task = dict(object='block', released_pose=pose)
    node.truth = {'block': pose.copy()}
    phase = {}
    assert node._check_clearance(task, phase)['passed']
    node.truth['block'][3:] = [-1., 0., 0., 0.]  # equivalent quaternion
    assert node._check_clearance(task, phase)['passed']
    node.truth['block'][3:] = [.70710678, .70710678, 0., 0.]
    assert not node._check_clearance(task, phase)['passed']
    node.truth['block'] = pose.copy()
    assert not node._check_clearance(task, phase)['passed']
    node.truth['block'][:3] = [.4527, 1.9458, .52]
    assert not node._check_clearance(task, {})['passed']


def test_slow_fetch_retains_settling_samples_on_the_waypoint_clock(pick_place, monkeypatch):
    wall = Mock(side_effect=[10., 10.6, 11.2])
    monkeypatch.setattr(pick_place, '_now', wall)
    node = object.__new__(pick_place.PickPlace)
    node.steady_command_timer = True
    node.task = {'stage_started': 8., 'stage_started_sim': 3.}
    node.measured = lambda: {'arm': .011, 'finger': .99}
    node.spec = SimpleNamespace(pad_geoms=(), finger_joints=('finger',), pad_reach=())
    stage = {'name': 'open', 'targets': [{'arm': .011}], 'finger_goal': {'finger': 1.}}
    node._sim_seconds = Mock(side_effect=[4.2, 4.3, 4.4, 4.2, 4.3, 4.4])
    assert [node._settled(stage) for _ in range(3)] == [False, False, True]
    assert [node._arm_stopped({'arm': 0.}) for _ in range(3)] == [False, False, True]
    wall.assert_not_called()


def test_docking_waits_for_nav2_result_and_measured_stop(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.amcl_pose, node.amcl_at = (2.01, 1.0, 0.0), pick_place._now()
    node.base_pose, node.base_twist = (2.02, 1.0, 0., 0.), (.07, 0.)
    node._twist, node._set_footprint = Mock(), Mock()
    nav = dict(sent=pick_place._now(), handle=Mock(), result=Future())
    phase = dict(nav_goal=nav, name='carry', waypoint=0)
    task, target = dict(log=[]), dict(x=2., y=1., yaw=0.)
    node._nav2_leg(task, phase, target)
    nav['handle'].cancel_goal_async.assert_called_once_with()
    assert 'release control before docking' in node.message
    node._twist.assert_not_called()
    nav['result'].set_result(SimpleNamespace(status=pick_place.GoalStatus.STATUS_CANCELED))
    node._nav2_leg(task, phase, target)
    node._twist.assert_called_with(0., 0.)
    assert phase['waypoint'] == 0 and not task['log']
    assert 'base to stop before docking' in node.message
    node.base_twist = (0., 0.)
    node._nav2_leg(task, phase, target)
    assert phase['waypoint'] == 1 and phase['nav_goal'] is None
    assert task['log'][0]['status'] == pick_place.GoalStatus.STATUS_CANCELED
    assert task['log'][0]['handed_over']
    from robot_lab_utils.fetch_receipt import loaded_nav2_outcome
    ready = dict(phase='carry_footprint_ready', consumers=['local', 'global'])
    dock = dict(phase='carry_arrived', final_pose=list(node.base_pose), max_carry_drift_m=.01)
    assert loaded_nav2_outcome(dict(transit='nav2', stages=[ready, *task['log'], dock])) == 'handoff'


def test_loaded_nav2_action_requires_two_fresh_shape_receipts(pick_place):
    from builtin_interfaces.msg import Time
    from nav2_msgs.action import NavigateToPose
    from robot_lab_utils.footprint_receipts import FootprintReceipts

    node = object.__new__(pick_place.PickPlace)
    node.mobile = {'nav_base_footprint': [[.29, .205], [.29, -.205], [-.29, -.205], [-.29, .205]]}
    node.footprint_receipts = FootprintReceipts(padding=.03)
    node.footprint_pubs = [Mock(), Mock()]
    node._sim_seconds, node._twist = lambda: 10., Mock()
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=10)))
    node.nav_action, node.nav_client = NavigateToPose, Mock()
    node.carried_footprint = [(0.6, -0.15), (0.6, 0.15)]
    phase, task, target = dict(name='carry', carrying=True), dict(object='box', log=[]), dict(x=2., y=1., yaw=0.)
    node._nav2_leg(task, phase, target)
    node.nav_client.send_goal_async.assert_not_called()
    shape = node.footprint_receipts.expected
    assert node.footprint_receipts.observe('local', 'odom', 10., shape, 10.)
    node._nav2_leg(task, phase, target)
    node.nav_client.send_goal_async.assert_not_called()
    assert node.footprint_receipts.observe('global', 'map', 10., shape, 10.)
    node._nav2_leg(task, phase, target)
    node.nav_client.send_goal_async.assert_called_once()
    assert task['log'][0]['consumers'] == ['global', 'local']
    node._sim_seconds, node._finish = lambda: 13., Mock()
    node._nav2_leg(task, phase, target)
    node._finish.assert_called_once_with('failed', 'Loaded footprint acknowledgement was lost during Nav2 transit')


def test_rejected_dock_goal_records_rejection_and_stops(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.amcl_pose, node.base_pose = None, (0., 0., 0., 0.)
    node._finish = Mock()
    future = Future()
    future.set_result(SimpleNamespace(accepted=False))
    phase = dict(nav_goal=dict(sent=pick_place._now(), future=future, result=None), name='to_object', waypoint=0)
    task = dict(log=[])

    node._nav2_leg(task, phase, dict(x=2., y=1., yaw=0.))

    assert phase['waypoint'] == 0
    assert task['log'][0]['status'] == 'rejected'
    node._finish.assert_called_once_with('failed', 'to_object: Nav2 rejected the goal')


def test_held_arm_interlock_leaves_existing_nav2_goal_owned(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.base_pose, node.base_at = (0., 0., 0., 0.), pick_place._now()
    node._nav2_leg, node._twist, node._finish = Mock(), Mock(), Mock()
    target = dict(x=2., y=1., yaw=0., nav2=True)
    phase = dict(name='carry', started=node.base_at, waypoint=0, waypoints=[target])
    task = dict(interlock=dict(drive_ticks=0, drive_ticks_with_articulation_active=0))
    node.state = dict(base_inhibited=True, holding=True)

    node._drive(task, phase)
    node._twist.assert_called_once_with(0., 0.)
    node._nav2_leg.assert_not_called()
    node._twist.reset_mock()
    phase['nav_goal'] = dict()
    node._drive(task, phase)
    node._nav2_leg.assert_called_once_with(task, phase, target)
    node._twist.assert_not_called()

    node.state['holding'] = False
    node._drive(task, phase)
    node._finish.assert_called_once_with('failed', 'Articulation interlock during a Nav2 leg')


def test_stop_keeps_the_loaded_costmap_polygon(pick_place, tmp_path):
    node = object.__new__(pick_place.PickPlace)
    node.mobile, node.carried_footprint = True, [(0.6, 0.15)]
    node.compound_payloads = {}
    node.state, node.receipts = {}, tmp_path
    node._set_footprint, node._twist, node.get_logger = Mock(), Mock(), Mock()
    node.stop_client = SimpleNamespace(service_is_ready=lambda: False)
    nav = dict(result=None, future=Future())
    node.task = dict(phase_index=0, phases=[dict(name='carry', nav_goal=nav)], transit='nav2',
                     object='box', support='table', object_start=[0., 0., .2],
                     request={}, plan={}, log=[], started=pick_place._now())
    node._finish('stopped', 'Stopped by request')
    assert node.stopping_nav is nav
    assert node.carried_footprint == [(0.6, 0.15)]
    node._set_footprint.assert_not_called()


def test_loaded_outline_encloses_robot_and_rotated_payload_in_base_frame(pick_place):
    from shapely.geometry import Point, Polygon

    node = object.__new__(pick_place.PickPlace)
    node.base_pose = (4., -3., 0., math.pi/2)
    node.truth = dict(box=[3.9, -2.3, 0.7, math.sqrt(.5), 0., 0., math.sqrt(.5)])
    node.object_sizes = dict(box=[.12, .04, .2])
    robot = [[-.3, 0.], [.5, -.14], [.4, .25]]
    task = dict(scene=SimpleNamespace(robot_collision_points=lambda: robot), object='box')
    polygon = Polygon(node._carry_outline(task))
    assert all(polygon.covers(Point(*point)) for point in robot)
    assert polygon.covers(Point(.76, .12))
    assert polygon.bounds[2] == pytest.approx(.76+pick_place.CARRY_DRIFT)


def test_mobile_camera_fetch_measures_the_held_object_with_the_wrist_camera(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.mobile, node.look, node.config = dict(pick_place.MOBILE_DEFAULTS), {'pan': 0.}, {}
    node.held_look = {'grasp_raise_m': .03}
    node.compound_shapes = {}
    node.truth, node.truth_at = {'block': [1.45, 0., .575, 1., 0., 0., 0.]}, pick_place._now()
    node.supports = {'drop': object()}
    node.rgbd_enabled, node.rgbd_bindings = True, {'block': object()}
    node.spec = SimpleNamespace(arm_joints=('arm',), finger_joints=('jaw',))
    node._feedback_blocker = lambda pose_source=None: None
    node.measured = lambda: {'arm': 0., 'jaw': 0., 'pan': 0.}
    node._table_under = lambda name: SimpleNamespace(name='pickup')
    node._pick_standoff = lambda task: (1., 0., 0.)
    node._place_standoff = lambda task, xy: ((0., 1., 0.), (0., 1.5))
    node._start_phase = Mock()
    node.camera_topics = dict(wrist=(('rgb', '/wrist_camera/rgb/image_raw', object),))
    node.count_publishers = Mock(return_value=0)
    request = {'object': 'block', 'support': 'drop', 'pose_source': 'rgbd', 'transit': 'straight'}
    with pytest.raises(ValueError, match='wrist camera'):
        node._plan(request)
    node.count_publishers.assert_called_once_with('/wrist_camera/rgb/image_raw')
    node.count_publishers.return_value = 1
    task = node._plan(request)
    names = [phase['name'] for phase in task['phases']]
    assert names == ['to_object', 'look', 'pick', 'carry', 'held_look', 'place', 'clear']
    assert task['phases'][4]['camera'] == 'wrist' and 'wrist camera' in task['plan']['pose_sources']['place']
    node.held_look = {}
    assert 'held_look' not in [phase['name'] for phase in node._plan(request)['phases']]
    node.look, node.workcell_rgbd = {}, True
    task = node._plan(request)
    assert task['phases'][1] == dict(kind='look', name='look', camera='pickup')
    assert task['plan']['pose_sources']['grasp'] == 'rgbd: overhead pickup camera estimate'
    task['perceived'] = dict(position=[1.451, 0., .575], orientation_wxyz=[1., 0., 0., 0.])
    assert node._object_pose(task, task['phases'][2])[0] == 1.451
    node.mobile['nav_table_laser'] = 'laser_link'
    node.nav_client = Mock()
    node._nav2_ready = lambda: True
    node._plan_stops = Mock()
    task = node._plan(dict(request, transit='nav2'))
    assert [p['name'] for p in task['phases'][:4]] == ['survey', 'to_object', 'look', 'pick']
    assert task['phases'][0]['camera'] == task['phases'][2]['camera'] == 'pickup'
    node._plan_stops.assert_not_called()


@pytest.mark.parametrize('measured_x', [1.36, 1.12])
def test_survey_steers_to_the_measured_object_or_refuses_to_move(pick_place, monkeypatch, measured_x):
    from robot_lab_mujoco.arm_pick_place import Box

    node = object.__new__(pick_place.PickPlace)
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    node.measured = lambda: {}
    node._finish, node._next_phase = Mock(), Mock()
    node.base_twist, node.base_pose = (0., 0.), (0., 0., 0., 0.)
    node.mobile = dict(pick_place.MOBILE_DEFAULTS, nav_table_laser='laser_link',
                       nav_pick_reach=.455, reach=.47, max_depth=.10)
    node._approach_pose = Mock(return_value=(.01, 0., .02))
    node._place_standoff = lambda task, xy: ((0., 1., 0.), (0., 1.5))
    node.object_sizes, node.object_shapes = {'can': [.04, .04, .09]}, {'can': 'cylinder'}
    node.supports = {'pickup': Box('pickup', (1.6, 0., .25), (1., 0., 0., 0.), (.6, 1., .5))}
    node.truth = {'can': [1.37, 0., .545, 1., 0., 0., 0.]}
    fit = dict(position=[measured_x, .015, .545], orientation_wxyz=[1., 0., 0., 0.],
               camera_frame='pickup', position_std_bound_m=.003)
    node._rgbd_estimate = Mock(side_effect=[dict(fit, stamp_s=float(i)) for i in range(1, 4)])
    task = dict(object='can', transit='nav2', table='pickup', log=[], plan={})
    phase = dict(name='survey', camera='pickup', started=9., settled=8., frames_used=0,
                 estimates=[], targets={}, rejected=[])
    for i in range(3):
        node._next_phase.assert_not_called()
        node.camera = {key: (None, 9. + .1*i) for key in ('rgb', 'depth', 'info')}
        node._look(task, phase)
    if measured_x < 1.3:
        node._finish.assert_called_once()
        node._next_phase.assert_not_called()
        assert 'pick_base' not in task['plan']
    else:
        node._next_phase.assert_called_once()
        node._finish.assert_not_called()
        assert task['plan']['pick_base'][:2] == pytest.approx((.905, .015))
        assert task['log'][0]['phase'] == 'survey' and 'perceived' not in task
        assert task['survey']['stamp_s'] == 3.
        assert task['survey']['accepted_stamps_s'] == [1., 2., 3.]
        task['last_table_dock'] = dict(stamp=5.)
        phase = dict(name='look', kind='look', camera='pickup')
        task.update(phases=[phase], phase_index=0)
        node.look = {}
        node._start_phase(task)
        assert phase['last_stamp_s'] == 5.
        phase['settled'] = 8.
        node._rgbd_estimate.side_effect = [
            dict(fit, stamp_s=float(i), position=[1.36, .014, .545]) for i in (4, 5, float('nan'), 6, 7, 8)]
        for i in range(6):
            node.camera = {key: (None, 9. + .1*i) for key in ('rgb', 'depth', 'info')}
            node._look(task, phase)
        assert len(phase['rejected']) == 3
        assert task['perceived']['accepted_stamps_s'] == [6., 7., 8.]
        assert task['perceived']['survey_delta_m'] == pytest.approx(.001)


def test_held_look_replaces_the_grasp_offset_unless_it_moved_too_far(pick_place, monkeypatch):
    import numpy as np

    node = object.__new__(pick_place.PickPlace)
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    rotation = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    node._measured_tcp = lambda name: (np.array([1., 2., .7]), rotation)
    node.truth = {'block': [1.008, 2., .67, 1., 0., 0., 0.]}
    node._next_phase, node._finish = Mock(), Mock()
    node.measured = lambda: {}
    node.base_twist = (.05, 0.)
    task = dict(object='block', log=[], held_in_tool=(np.array([0., 0., -.03]), np.eye(3)))
    phase = dict(name='held_look', targets={}, settled=None, started=9., frames_used=0, estimates=[], rejected=[])
    node.camera = {key: (None, 9.) for key in ('rgb', 'depth', 'info')}
    node._rgbd_estimate = Mock()
    node._look(task, phase)
    assert 'base to stop' in node.message and phase['settled'] is None
    node._rgbd_estimate.assert_not_called()
    node.base_twist = (0., 0.)
    fit = dict(position=[1.007, 2., .67], orientation_wxyz=[1., 0., 0., 0.], camera_frame='wrist',
               position_std_bound_m=.004)
    node._rgbd_estimate = Mock(side_effect=[dict(fit, stamp_s=float(i), **({'hidden_top_edge_m': .006} if i == 2 else {}))
                                            for i in range(1, 4)])
    phase['settled'] = 1.
    for i in range(3):
        node.camera = {key: (None, 11. + i) for key in ('rgb', 'depth', 'info')}
        node._look(task, phase)
    assert all(call.kwargs == {'held': True} for call in node._rgbd_estimate.call_args_list)
    node._next_phase.assert_called_once_with(task)
    node._finish.assert_not_called()
    # 7 mm along world x is 7 mm along -y of this tool.
    np.testing.assert_allclose(task['held_in_tool'][0], [0., -.007, -.03], atol=1e-9)
    entry = task['log'][-1]
    assert entry['phase'] == 'held_look' and entry['correction_m'] == pytest.approx(.007)
    assert entry['offset_in_tool_truth_m'] == pytest.approx([0., -.008, -.03])
    assert entry['hidden_top_edge_m'] == .006
    task['held_in_tool'] = (np.array([0., .03, -.03]), np.eye(3))
    assert 'Placement canceled' in node._remeasure_held(task, dict(fit))
    assert task['held_in_tool'][0][1] == .03


def test_camera_requires_consecutive_fresh_estimates_after_rejection(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.measured = lambda: {}
    node.truth = {}
    node._next_phase = Mock()
    phase = dict(targets={}, settled=1., started=0., frames_used=0, estimates=[], rejected=[])
    task = dict(object='block', log=[])
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    fit = dict(position=[0., 0., .3], orientation_wxyz=[1., 0., 0., 0.],
               camera_frame='optical', position_std_bound_m=.005)
    node._rgbd_estimate = Mock(side_effect=[
        dict(fit, stamp_s=1.), dict(fit, stamp_s=1.), dict(fit, stamp_s=2.),
        ValueError('clipped rim'), *(dict(fit, stamp_s=i) for i in [3., 4., 5.])])
    for i in range(7):
        node._next_phase.assert_not_called()
        node.camera = {key: (None, 2. + i) for key in ('rgb', 'depth', 'info')}
        node._look(task, phase)
        if i in (1, 3):
            assert not phase['estimates'] and 'rejected' in node.message
    node._next_phase.assert_called_once_with(task)
    assert task['perceived']['frames_used'] == 7
    assert 'clipped rim' in task['log'][0]['rejected'][-1]


@pytest.mark.parametrize(('suffix', 'corners'), [('', 0), ('_mesh', 8), ('_arch', 4)])
def test_stepped_camera_target_derives_local_offsets_from_declared_colliders(pick_place, suffix, corners):
    node = object.__new__(pick_place.PickPlace)
    name = 'pickup_stepped' + suffix
    workcell = 'arm_pick_place_compound' + suffix
    world = Path(__file__).resolve().parents[2] / 'robot_lab_maps/maps' / workcell / 'worlds' / (workcell + '.world')
    node.get_parameter = lambda name: SimpleNamespace(value=str(world) if name == 'world_path' else '')
    node.object_shapes, node.object_collision_frames = {}, {}
    node.config = {'compound_payloads': {name: 'pinch_post'}}
    _, node.object_sizes = node._world_boxes()
    target = node._rgbd_bindings()[name]
    assert len(target.get('foot_outline_m', [])) == corners
    assert target['foot_size_m'] == pytest.approx([.068, .061, .020])
    assert target['post_center_z_m'] == pytest.approx(.031)
    assert target['foot_top_z_m'] == pytest.approx(-.002)
    payload = node.compound_payloads[name]
    payload.parts[payload.grasp_index].position = [.003, 0., .031]
    with pytest.raises(ValueError, match='stepped world geometry'):
        node._rgbd_bindings()
    node.compound_payloads.clear()
    assert node._rgbd_bindings() == {}


def test_one_sided_stall_does_not_wind_up_the_f100_shaft(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.close_pad_force, node.min_pad_force = .7, .1
    node.close_max_deflection = .026
    node.spec = SimpleNamespace(aperture=[(0., 0.), (1., .10)])
    node.measured = lambda: {'shaft': .52}
    node.task = {'object': 'block'}
    pads = {'left': .0, 'right': 1.6}
    node.state = {'grip_contacts': {'normal_force_n': {'block': pads}}}
    stage = dict(name='close', fingers={'shaft': .31})
    for _ in range(25):
        assert node._stage_fingers(stage)['shaft'] >= .494
    assert stage['fingers'] == {'shaft': .31}
    pads['left'] = .8
    assert node._stage_fingers(stage)['shaft'] == pytest.approx(.494)
    assert stage['fingers']['shaft'] == pytest.approx(.494)


def test_map_approach_rejects_bad_transforms_and_counts_unique_samples(pick_place):
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformException

    node = object.__new__(pick_place.PickPlace)
    node.base_frame, node.tf, node.mobile = 'base_footprint', Mock(), {'nav_table_laser': 'laser_link'}
    node._drive_clock = lambda: 10.
    node.tf.lookup_transform.side_effect = TransformException('missing')
    assert not node._approach_ready()
    node.tf.lookup_transform.side_effect = None
    tf = node.tf.lookup_transform.return_value = TransformStamped()
    tf.transform.translation.x = .33
    tf.transform.rotation.z = tf.transform.rotation.w = math.sqrt(.5)
    phase = {}
    for tf.header.stamp.sec in (0, 9, 11):
        assert not node._approach_ready()
    tf.header.stamp.sec = 10
    assert node._approach_ready()
    for _ in range(2):
        assert node._approach_pose(phase) == pytest.approx((.33, 0., math.pi / 2))
    assert node.tf.lookup_transform.call_args.args[:2] == ('map', 'base_footprint')
    assert phase['approach_tf']['samples'] == 1
    tf.transform.translation.x = math.nan
    assert not node._approach_ready()
    tf.transform.translation.x = 0.
    tf.transform.rotation.w = 0.
    assert not node._approach_ready()


def test_map_approach_never_steers_from_truth_on_tf_loss(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.base_pose, node.base_at = (.89, 0., 0., 0.), 10.
    node.base_twist, node.state = (0., 0.), {}
    node.drive_obstacles, node.mobile = [], {'nav_table_laser': 'laser_link', 'base_radius': .37}
    node.dock_tolerance, node.dock_scan = .005, None
    node._twist, node._finish = Mock(), Mock()
    node._drive_clock = lambda: 10.
    node._approach_pose = Mock(side_effect=[(.3, 0., 0.), ValueError('stale'), ValueError('stale')])
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    task = dict(interlock={'drive_ticks': 0}, log=[], transit='nav2', table='pickup')
    phase = dict(name='to_object', started=9., waypoints=[dict(x=.89, y=0., yaw=0.)], waypoint=0)
    node._drive(task, phase)
    # Ground truth says arrived. The navigation transform says drive forward.
    assert node._twist.call_args.args[0] > 0. and not phase.get('laser_dock')
    node._drive(task, phase)
    node._twist.assert_called_with(0., 0.)
    assert 'Approach stopped' in node.message
    phase['approach_wait'] -= 13.
    node._drive(task, phase)
    node._finish.assert_called_once_with('failed', node.message)


def test_laser_dock_latches_and_observes_a_fresh_stop(pick_place, monkeypatch):
    from robot_lab_utils import table_docking

    node = object.__new__(pick_place.PickPlace)
    node.base_pose, node.base_at = (.89, 0., 0., 0.), 10.
    node.base_twist, node.state = (0., 0.), {}
    node.drive_obstacles, node.mobile = [], {'nav_table_laser': 'laser_link', 'base_radius': .37}
    node.supports, node.dock_mount = {'pickup': Mock()}, Mock()
    node.dock_tolerance, node.dock_scan = .005, None
    node._twist, node._next_phase = Mock(), Mock()
    node._approach_pose = Mock(return_value=(.89, 0., 0.))
    node._drive_clock = lambda: 10.
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    task = dict(interlock={'drive_ticks': 0}, log=[], transit='nav2', table='pickup')
    goal = dict(x=.89, y=0., yaw=0.)
    phase = dict(name='to_object', started=9., waypoints=[goal], waypoint=0)
    node._drive(task, phase)
    node._twist.assert_called_with(0., 0.)
    assert phase['laser_dock'] and phase['waypoint'] == 0
    observed = Mock(side_effect=[dict(pose=[.86, .02, 0.]), dict(pose=[.889, 0., 0.]), dict(pose=[.889, 0., 0.])])
    monkeypatch.setattr(table_docking, 'table_pose', observed)
    for stamp in (8., 10.1):
        node.dock_scan = (Mock(), stamp, 10.)
        node._drive(task, phase)
        node._twist.assert_called_with(0., 0.)
    observed.assert_not_called()
    node.dock_scan = (Mock(), 9.6, 10.)
    node._drive(task, phase)
    # Ground truth already reads exactly on target. Only the scan
    # requires forward and rightward corrections.
    assert node._twist.call_args.args[0] > 0. and node._twist.call_args.kwargs['vy'] < 0.
    node.dock_scan = (Mock(), 9.8, 10.)
    node._drive(task, phase)
    assert phase['waypoint'] == 1
    node._drive(task, phase)
    assert 'new scan' in node.message
    node._next_phase.assert_not_called()
    node.dock_scan = (Mock(), 10., 10.)
    phase['still'] = 9.
    node._drive(task, phase)
    node._next_phase.assert_called_once_with(task)
    assert task['log'][0]['laser_alignment']['scans'] == 3
    assert task['log'][0]['laser_error_m'] == pytest.approx(.001)
    node._approach_pose.assert_called_once()


def test_reverse_reacquires_previous_table_before_driving(pick_place, monkeypatch):
    from robot_lab_utils import table_docking

    node = object.__new__(pick_place.PickPlace)
    node.base_pose, node.base_at = (.45, 1.51, 0., math.pi/2), 10.
    node.base_twist, node.state = (0., 0.), {}
    node.drive_obstacles, node.mobile = [], {'nav_table_laser': 'laser_link', 'base_radius': .37}
    node.supports, node.dock_mount = {'drop': Mock()}, Mock()
    node.dock_tolerance, node.dock_scan = .005, None
    node._twist = Mock()
    node._check_clearance = Mock(return_value={'passed': True})
    node._drive_clock = lambda: 10.
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    task = dict(interlock={'drive_ticks': 0}, log=[], transit='nav2', support='drop')
    phase = dict(name='clear', started=9., waypoints=[dict(x=.45, y=.91, reverse=True)], waypoint=0,
                 laser_retreat=dict(x=.45, y=1.515, yaw=math.pi/2, support='drop'))
    node._drive(task, phase)
    node._twist.assert_called_with(0., 0.)
    observed = Mock(side_effect=[dict(pose=[.45, 1.51, math.pi/2]), ValueError('lost edge'),
                                 dict(pose=[.45, .92, math.pi/2])])
    monkeypatch.setattr(table_docking, 'table_pose', observed)
    for stamp, moving in [(9.6, True), (9.8, False), (10., False)]:
        node.dock_scan = (Mock(), stamp, 10.)
        node._drive(task, phase)
        assert observed.call_args.args[2] is node.supports['drop']
        assert (node._twist.call_args.args[0] < 0.) == moving
    assert phase['waypoint'] == 1 and 'laser_retreat' not in phase
    assert task['log'][0]['phase'] == 'clear_laser_backoff'
    assert task['log'][0]['reverse_alignment']['scans'] == 2


def test_delivery_laser_anchors_both_arm_and_held_object(pick_place):
    import numpy as np
    node = object.__new__(pick_place.PickPlace)
    node._drive_clock = lambda: 10.
    node.base_pose = (.456, 1.507, -.003, 1.564)
    node.dock_tolerance, node.dock_yaw_tolerance = .012, .02
    dock = dict(support='drop', stamp=9.9, pose=[.452, 1.51, 1.57])
    task = dict(object='can', support='drop', pose_source='rgbd', plan={'pose_sources': {}},
                held_in_tool=([0., .03, -.02], np.eye(3)), last_table_dock=dock)
    base = node._placement_base(task)
    assert base == (.452, 1.51, -.003, 1.57)
    assert task['plan']['place_base_laser_stamp_s'] == 9.9
    node._measured_tcp = Mock(return_value=(np.array([.452, 1.96, .6]), np.eye(3)))
    pose = node._object_pose(task, dict(name='place'), arm_base=base)
    node._measured_tcp.assert_called_once_with('can', base=base)
    assert pose[:3] == pytest.approx((.452, 1.99, .58))
    for fault in [dict(support='pickup'), dict(stamp=9.), dict(stamp=10.2), dict(pose=[.5, 1.51, 1.57]),
                  dict(pose=[.452, 1.51, 1.7]), dict(pose=[.452, 1.51, math.nan])]:
        with pytest.raises(ValueError, match='laser'):
            node._placement_base(dict(task, last_table_dock=dict(dock, **fault)))


def test_round_can_only_uses_extra_deflection_with_both_pads_loaded(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.close_pad_force, node.min_pad_force = .7, .1
    node.close_max_deflection = .026
    node.object_closure = {'fetch_can': dict(force_n=1.65, max_deflection_rad=.04)}
    node.spec = SimpleNamespace(aperture=[(0., 0.), (1., .10)])
    node.measured = lambda: {'shaft': .52}
    node.task = {'object': 'fetch_can'}
    pads = dict(left=0., right=1.1)
    node.state = {'grip_contacts': {'normal_force_n': {'fetch_can': pads, 'block': pads}}}
    stage = dict(name='close', fingers={'shaft': .31})
    for _ in range(10):
        assert node._stage_fingers(stage)['shaft'] >= .494
    pads['left'] = 1.1
    node._sim_seconds = lambda: t
    t = 1.
    contact = node.state['grip_contacts']
    assert node._stage_fingers(stage)['shaft'] == pytest.approx(.494)
    contact['sim_time_s'] = .7
    assert node._stage_fingers(stage)['shaft'] == pytest.approx(.494)
    for i in range(12):
        contact['sim_time_s'] = t = 1. + .1*i
        before = stage['metered_close']['shaft']
        target = node._stage_fingers(stage)['shaft']
        assert .48 <= target <= before and before - target <= .004
        assert node._stage_fingers(stage)['shaft'] == target
    assert stage['fingers'] == {'shaft': .31}
    contact['sim_time_s'] = t = 2.2
    pads.update(left=1.7, right=1.8)
    assert node._stage_fingers(stage)['shaft'] == pytest.approx(.48)
    assert stage['fingers']['shaft'] == pytest.approx(.48)
    pads['right'] = 0.
    assert node._stage_fingers(stage)['shaft'] == pytest.approx(.494)
    assert stage['fingers'] == {'shaft': .31}
    node.task['object'] = 'block'
    pads.update(left=1.1, right=1.1)
    block = dict(name='close', fingers={'shaft': .31})
    assert node._stage_fingers(block) == block['fingers'] == {'shaft': .52}


def test_pickup_arm_reacquires_the_table_during_the_second_camera_observation(pick_place, monkeypatch):
    from robot_lab_utils import table_docking

    node = object.__new__(pick_place.PickPlace)
    monkeypatch.setattr(pick_place, '_now', lambda: 21.)
    fit = Mock(return_value=dict(pose=[.886, -.001, .002], reference='drop'))
    monkeypatch.setattr(table_docking, 'pickup_pose', fit)
    node._drive_clock = lambda: 10.
    node.base_pose, node.base_twist = (.89, 0., -.003, .0), (0., 0.)
    node.dock_mount = object()
    node.supports = {'pickup': object(), 'drop': object()}
    node.dock_tolerance, node.dock_yaw_tolerance = .012, .02
    dock = dict(support='pickup', stamp=9., x=.89, y=0., yaw=0.)
    task = dict(table='pickup', support='drop', plan={'pose_sources': {}}, last_table_dock=dock,
                perceived={'accepted_stamps_s': [9.6, 9.8, 10.]})
    scan = object()
    for node.dock_scan in (None, (scan, 9.6, 20.), (scan, 9.9, 18.), (scan, 10.1, 21.)):
        with pytest.raises(ValueError, match='laser'):
            node._pickup_base(task)
    fit.assert_not_called()
    node.dock_scan = scan, 9.9, 20.
    assert node._pickup_base(task) == (.886, -.001, -.003, .002)
    fit.assert_called_once_with(scan, node.dock_mount, node.supports['pickup'], dock, node.supports['drop'])
    assert task['plan']['pickup_scans'][0]['stamp'] == task['plan']['pick_base_laser_stamp_s'] == 9.9
    assert dock['stamp'] == 9.
    node.base_twist = (1., 0.)
    with pytest.raises(ValueError, match='stopped'):
        node._pickup_base(task)


def test_harmonic_hold_samples_are_independent_and_do_not_authorize_closure(pick_place, monkeypatch):
    import numpy as np

    node = object.__new__(pick_place.PickPlace)
    node.truth = {'payload': [1., 0., .54]}
    node.base_twist = (0., 0.)
    task = dict(object='payload', pose_source='truth')
    samples = []
    for t in (1., 2., 2.1, 2.2, 2.3, 2.4, 2.4):
        monkeypatch.setattr(pick_place, '_now', lambda: t)
        node.link_poses_at = node.truth_at = node.base_at = t
        node._sample_open_tool(task, samples, np.array([1., 0., .57]), t, 5)
    assert [s[0][0] for s in samples] == [2., 2.1, 2.2, 2.3, 2.4]
    assert 'grasp_alignment_sim_start' not in task
    node.base_twist = (1., 0.)
    node._sample_open_tool(task, samples, np.array([1., 0., .57]), 2.4, 5)
    assert samples == []


def test_flat_floor_plan_uses_calibration_and_vetoes_large_height_error(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.dock_tolerance, node.dock_yaw_tolerance = .012, .02
    node.dock_base_z = dict(pick=-.0039, place=-.0038)
    task = dict(plan=dict(pose_sources={}))
    laser = (.45, 1.51, 1.57)
    for observed in (-.0036, -.004):
        node.base_pose = (.451, 1.512, observed, 1.574)
        for phase in ('pick', 'place'):
            base = node._laser_arm_base(task, phase, laser, 80.)
            assert base == (.45, 1.51, node.dock_base_z[phase], 1.57)
            assert task['plan']['dock_heights'][phase]['observed_m'] == observed
    node.base_pose = (.451, 1.512, .002, 1.574)
    with pytest.raises(ValueError, match='height'):
        node._laser_arm_base(task, 'pick', laser, 80.)


def test_launch_stop_finishes_between_callbacks_before_destroy(pick_place, monkeypatch):
    node = Mock()
    executor = Mock()
    handlers, events = {}, []
    monkeypatch.setattr(pick_place.signal, 'signal', handlers.__setitem__)
    monkeypatch.setattr(pick_place, 'PickPlace', lambda: node)
    monkeypatch.setattr(pick_place.rclpy, 'init', Mock())
    monkeypatch.setattr(pick_place.rclpy, 'get_global_executor', lambda: executor)
    monkeypatch.setattr(pick_place.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(pick_place.rclpy, 'shutdown', lambda: events.append('shutdown'))

    def spin_once(timeout_sec):
        assert timeout_sec <= .1
        handlers[pick_place.signal.SIGINT](None, None)
        handlers[pick_place.signal.SIGINT](None, None)
        events.append('returned')

    executor.spin_once.side_effect = spin_once
    node._finish.side_effect = lambda outcome, _: events.append(outcome)
    node._nav_status.side_effect = lambda nav, cancel: events.append('cancel' if cancel else 'poll')
    node.destroy_node.side_effect = lambda: events.append('destroy')
    pick_place.main()
    assert events == ['returned', 'stopped', 'cancel', 'destroy', 'shutdown']


def test_harmonic_can_lift_cap_applies_only_to_selected_payload(pick_place):
    node = object.__new__(pick_place.PickPlace)
    rates = {'fetch_can': .10}
    node.mobile = {'lift_rate_by_object': rates}
    task = dict(object='fetch_can')
    assert node._stage_rate(task, 'lift') == .10
    assert node._stage_rate(task, 'close') == pick_place.RATE
    assert node._stage_rate(dict(object='fetch_block'), 'lift') == pick_place.RATE
    for bad in (0., -.1, .6, True, math.nan):
        rates['fetch_can'] = bad
        with pytest.raises(ValueError):
            node._stage_rate(task, 'lift')


def test_only_a_declared_gentle_carry_ramps_and_only_with_the_object(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.spec = SimpleNamespace(carry_ramp_s=.5)
    for config, loaded in (({}, {}), (dict(carry_ramp_s=.5), dict(ramp=.5))):
        node.config = config
        assert [node._stage_ramp(stage) for stage in ('lift', 'over_support', 'lower')] == [loaded] * 3
        assert [node._stage_ramp(stage) for stage in ('close', 'release', 'return_home')] == [{}] * 3


def test_loaded_recovery_only_waits_and_replans():
    import xml.etree.ElementTree as ET
    tree = ET.parse(Path(__file__).resolve().parents[2] /
                    'robot_lab_navigation/behavior_tree/loaded_navigation_wait_and_replan.xml')
    recovery = tree.find('BehaviorTree/RecoveryNode')
    assert recovery.get('number_of_retries') == '1'
    assert [n.tag for n in recovery] == ['PipelineSequence', 'Wait']
    assert [n.tag for n in recovery[0].iter() if not len(n)] == ['ComputePathToPose', 'FollowPath']


def test_interrupted_carry_records_valid_zero_and_omits_stale_force(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    node.min_pad_force = .1
    node.state_at = 9.99
    node.state = dict(grip_contacts=dict(sim_time_s=4., normal_force_n=dict(can=dict(left=.4, right=0.))))
    phase = dict(max_drift=.01, pad_motion=dict(samples=8))
    record = node._interrupted_carry(phase, 'can')
    assert record['contact_stamp_s'] == 4.
    assert record['final_pad_load'] == dict(normal_force_n=dict(left=.4, right=0.), bilateral=False)
    node.state_at = 0.
    stale = node._interrupted_carry(phase, 'can')
    assert stale['final_pad_load'] is None and stale['contact_stamp_s'] is None
    assert stale['pad_motion']['samples'] == 8 and stale['max_carry_drift_m'] == .01


def test_loaded_camera_outline_uses_kinematics_and_only_vetoes_on_disagreement(pick_place):
    import numpy as np
    from shapely.geometry import Point, Polygon

    node = object.__new__(pick_place.PickPlace)
    node.mobile = {'carry_radius': .85}
    node.base_pose = (4., -3., 0., math.pi/2)
    node.object_sizes = dict(can=[.04, .04, .09])
    node.truth = dict(can=[4., -2.53, .59, 1., 0., 0., 0.])
    robot = [[-.3, 0.], [.4, -.14], [.4, .25]]
    task = dict(
        scene=SimpleNamespace(robot_collision_points=lambda: robot, base=node.base_pose,
                              tcp=lambda: (np.array([4., -2.53, .62]), np.eye(3))),
        object='can', lift=.05, survey={}, plan=dict(pickup_scans=[{}], pose_sources={}),
        perceived=dict(position=[4., -2.53, .54], position_std_bound_m=.007),
        camera_close_tcp=([4., -2.53, .57], np.eye(3).tolist()))
    outline = node._carry_outline(task)
    hull = Polygon(outline)
    assert all(hull.covers(Point(*point)) for point in robot)
    record = task['plan']['payload_envelope']
    assert record['center_base_m'] == pytest.approx([.47, 0., .59])
    assert hull.covers(Point(.47, 0.).buffer(record['radius_m'] - 1e-6))
    node.truth['can'][0] += .005
    assert node._carry_outline(task) == outline
    node.truth['can'][0] += .02
    with pytest.raises(ValueError, match='disagrees'):
        node._carry_outline(task)
    node.truth['can'][0] = 4.
    task['lift'] = .08
    with pytest.raises(ValueError, match='short'):
        node._carry_outline(task)
    task.pop('camera_close_tcp')
    with pytest.raises(ValueError, match='Missing'):
        node._carry_outline(task)


def test_bilateral_can_lift_holds_last_target_on_contact_loss(pick_place, monkeypatch):
    now = [10.]
    monkeypatch.setattr(pick_place, '_now', lambda: now[0])
    node = object.__new__(pick_place.PickPlace)
    node.stopping_nav, node.mobile, node.steady_command_timer = None, None, False
    node.state, node.truth = {}, {'fetch_can': []}
    node._moved_compound = lambda task: ''
    node._stage_expired = lambda task: False
    node.heartbeat_pub, node._send, node._finish = Mock(), Mock(), Mock()
    node.spec = SimpleNamespace(pad_geoms=True, aperture=None)
    node.object_closure = {'fetch_can': {'force_n': 2.}}
    node._pad_check = Mock(return_value={'passed': False})
    stage = dict(name='lift', targets=[dict(arm=.1), dict(arm=.2), dict(arm=.3)])
    node.task = dict(phases=[dict(kind='arm')], phase_index=0, object='fetch_can',
                     stages=[stage], index=0, step=0, loaded_grip={'shaft': .49})

    def tick():
        node.state_at = node.truth_at = node.task['traced'] = now[0]
        node._advance()

    tick()
    node._send.assert_not_called()
    node._pad_check.return_value = {'passed': True}
    tick()
    assert node.task['step'] == 1
    node._pad_check.return_value = {'passed': False}
    tick()
    node._send.assert_called_with(dict(arm=.1, shaft=.49))
    assert node.task['step'] == 1
    node._pad_check.return_value = {'passed': True}
    tick()
    assert node.task['step'] == 2 and 'pads_lost_at' not in stage
    node._pad_check.return_value = {'passed': False}
    tick()
    now[0] += pick_place.PAD_LOSS_TIMEOUT + .01
    tick()
    node._finish.assert_called_once_with('failed', 'lift: lost bilateral contact with the payload')
    assert node.task['step'] == 2


def test_encoder_transport_uses_pickup_frame_and_rejects_missing_or_excess_motion(pick_place, monkeypatch):
    import numpy as np
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    node = object.__new__(pick_place.PickPlace)
    # No simulator object pose or current chassis pose is supplied.
    node.state = dict(state_monotonic=9.5)
    rotation = np.eye(3)
    position = np.array([4., -2.53, .62])
    node._tcp = lambda task: (position, rotation)
    envelope = dict(close_tcp=([4., -2.53, .57], rotation.tolist()), pickup_base=[4., -3., 0., math.pi/2],
                    center_base_m=[.47, 0., .59])
    task = dict(plan=dict(payload_envelope=envelope), perceived=dict(position=[4., -2.53, .54]))
    phase = {}
    node._track_encoder_load(task, phase)
    node._track_encoder_load(task, phase)
    motion = phase['encoder_motion']
    assert motion['samples'] == 1 and motion['peak_m'] < 1e-9
    position[0] += .005
    node.state['state_monotonic'] = 9.6
    node._track_encoder_load(task, phase)
    assert motion['peak_center_base_m'] == pytest.approx([.47, -.005, .59])
    node.state['state_monotonic'] = 9.7
    position[0] -= .004
    node._track_encoder_load(task, phase)
    assert motion['peak_m'] == pytest.approx(.005)
    assert motion['center_base_m'] == pytest.approx([.47, -.001, .59])
    for stamp in (8., 10.1, 9.6, float('nan')):
        node.state['state_monotonic'] = stamp
        with pytest.raises(ValueError):
            node._track_encoder_load(task, phase)
    node.state['state_monotonic'] = 10.
    position[0] += .031
    with pytest.raises(ValueError, match='transport allowance'):
        node._track_encoder_load(task, phase)
    assert motion['peak_m'] == pytest.approx(.032)


def test_loaded_room_crossing_uses_two_centered_nav2_goals(pick_place):
    from robot_lab_mujoco.arm_pick_place import Box

    node = object.__new__(pick_place.PickPlace)
    node.mobile = dict(pick_place.MOBILE_DEFAULTS)
    node.drive_obstacles = [
        Box('partition_west', (-1.35, 2.1, .5), (1., 0., 0., 0.), (.9, .1, 1.)),
        Box('partition_east', (1.65, 2.1, .5), (1., 0., 0., 0.), (3.1, .1, 1.))]
    waypoints = node._route({'transit': 'nav2'}, (.45, 3.83, math.pi / 2),
                            (.83, 0., 0., 0.), .6, .85)
    assert [w.get('passage') for w in waypoints] == [None, 'entry', 'exit', None, None]
    entry, exit_ = waypoints[1:3]
    assert all(w['nav2'] and w['x'] == pytest.approx(-.4) and w['yaw'] == pytest.approx(math.pi/2)
               for w in (entry, exit_))
    assert entry['y'] < 1.2 and exit_['y'] > 3.
    back = pick_place.partition_transit(node.drive_obstacles, (0., 4.), (0., 0.), .85)
    assert back[0]['y'] > back[1]['y'] and back[0]['yaw'] == pytest.approx(-math.pi/2)
    assert not pick_place.partition_transit(node.drive_obstacles, (0., 0.), (0., 1.), .85)
    hull = [(-.30, -.30), (.76, -.04), (-.18, .53)]
    node.carried_footprint = hull
    node.footprint_receipts = SimpleNamespace(requested=hull)
    loaded = node._route({'transit': 'nav2'}, (.45, 3.83, math.pi / 2), (.83, 0., 0., 0.), .6, .85)
    assert [w['x'] for w in loaded[1:3]] == pytest.approx([-.285, -.285])
    assert loaded[1]['y'] == pytest.approx(.69)
    assert loaded[2]['y'] == pytest.approx(exit_['y'])
    reverse = pick_place.partition_transit(node.drive_obstacles, (0., 4.), (0., 0.), .85, hull)
    assert [w['x'] for w in reverse] == pytest.approx([-.515, -.515])
    with pytest.raises(ValueError, match='too wide'):
        pick_place.partition_transit(node.drive_obstacles, (0., 4.), (0., 0.), .85, hull + [(0., -.6)])
    node.carried_footprint = None
    node.drive_obstacles.append(Box('post', (-.4, 1.08, .5), (1., 0., 0., 0.), (.1, .1, 1.)))
    with pytest.raises(ValueError, match='cannot turn'):
        node._route({'transit': 'nav2'}, (.45, 3.83, math.pi / 2), (.83, 0., 0., 0.), .6, .85)


def test_loaded_turn_limit_only_changes_loaded_yaw(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.mobile = {'carry_drive_speed_scale': .5}
    node._twist = Mock()
    phase = dict(carrying=True, loaded_turn_cap=.095)
    node._drive_twist(phase, .14, -.30, vy=.02)
    node._twist.assert_called_with(.07, -.095, vy=.01)
    node._drive_twist(phase, .14, .06)
    node._twist.assert_called_with(.07, .03, vy=0.)
    node._drive_twist(phase, 0., 0.)
    node._twist.assert_called_with(0., 0.)


def test_overhead_observation_holds_only_during_brief_stationary_dropout(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.stopping_nav = None
    node.mobile, node.workcell_rgbd = True, True
    node.heartbeat_pub, node._finish, node._twist = Mock(), Mock(), Mock()
    node.base_twist = (0., 0.)
    node.state, node.truth, node.camera = {}, {'can': []}, {'rgb': 'old'}
    node.state_at = node.base_at = 10.
    node.truth_at = 8.5
    phase = dict(kind='look', started=9., estimates=[1], settled=1.)
    node.task = dict(phases=[phase], phase_index=0, object='can')
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    node._advance()
    node._twist.assert_called_once_with(0., 0.)
    node._finish.assert_not_called()
    assert not node.camera and not phase['estimates'] and phase['settled'] is None
    phase['started'] = 7.
    node._advance()
    node._finish.assert_called_once_with('failed', 'Selected object pose is unavailable or stale')


def test_side_arm_chooses_turn_between_pickup_and_wall(pick_place):
    from robot_lab_mujoco.arm_pick_place import Box, segment_clearance
    node = object.__new__(pick_place.PickPlace)
    node.mobile = dict(pick_place.MOBILE_DEFAULTS, optimize_side_turn=True, base_radius=.25)
    node.drive_obstacles = [
        Box(name, (x, y, .5), (1., 0., 0., 0.), (w, h, 1.))
        for name, x, y, w, h in [('pickup_table', 1.6, 0., .6, 1.),
                                  ('south', .7, -1.85, 5.2, .1),
                                  ('partition_west', -1.35, 2.1, .9, .1),
                                  ('partition_east', 1.65, 2.1, 3.1, .1)]]
    args = ({'transit': 'nav2'}, (.43, 3.95, -math.pi), (.95, .021, 0., math.pi/2), 1., .30)
    first = node._route(*args)[0]
    turn = (first['x'], first['y'])
    assert first['reverse'] and first['x'] == pytest.approx(.95)
    assert segment_clearance(node.drive_obstacles, turn, turn)[0] > .67
    node.drive_obstacles = node.drive_obstacles[:2]
    assert node._route(*args)[0]['y'] == pytest.approx(-.979)


def test_loaded_doorway_uses_follow_path_with_both_costmaps_and_no_goal_shortcut(pick_place):
    from builtin_interfaces.msg import Time
    from nav2_msgs.action import FollowPath
    from robot_lab_utils.footprint_receipts import FootprintReceipts

    node = object.__new__(pick_place.PickPlace)
    node.follow_action, node.follow_client, node.nav_client = FollowPath, Mock(), Mock()
    node._sim_seconds, node._twist, node._finish = lambda: 10., Mock(), Mock()
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: Time(sec=10)))
    node.mobile = dict(pick_place.MOBILE_DEFAULTS)
    node.footprint_pubs = [Mock(), Mock()]
    node.footprint_receipts = FootprintReceipts(padding=.03)
    node.carried_footprint = [(-.2, .53), (.76, -.04)]
    task = dict(object='box', log=[])
    entry = dict(x=-.285, y=1.05, yaw=math.pi/2, passage='entry')
    exit_ = dict(entry, y=3.15, passage='exit')
    phase = dict(name='carry', carrying=True, waypoints=[entry, exit_], waypoint=1)
    node._nav2_leg(task, phase, exit_)
    node.follow_client.send_goal_async.assert_not_called()
    for consumer, frame in [('global', 'map'), ('local', 'odom')]:
        assert node.footprint_receipts.observe(consumer, frame, 10., node.footprint_receipts.expected, 10.)
    node._nav2_leg(task, phase, exit_)
    node.nav_client.send_goal_async.assert_not_called()
    goal, = node.follow_client.send_goal_async.call_args.args
    assert goal.path.header.frame_id == 'map' and goal.controller_id == 'FollowPath'
    assert all(p.pose.position.x == -.285 for p in goal.path.poses)
    assert goal.path.poses[0].pose.position.y == 1.05 and goal.path.poses[-1].pose.position.y == 3.15
    with pytest.raises(ValueError, match='entry'):
        node._crossing_goal(dict(entry, x=-.40), exit_)
    node._sim_seconds = lambda: 13.
    node._nav2_leg(task, phase, exit_)
    node._finish.assert_called_once_with('failed', 'Loaded footprint acknowledgement was lost during Nav2 transit')


def test_paused_lift_allows_short_one_pad_dropout_with_hard_wall_deadline(pick_place, monkeypatch):
    now = [5.]
    monkeypatch.setattr(pick_place, '_now', lambda: now[0])
    node = object.__new__(pick_place.PickPlace)
    node.object_closure, node.min_pad_force = {'can': {'force_n': 2.}}, .1
    pads = dict(left=1., right=0.)
    contact = dict(sim_time_s=3., normal_force_n={'can': pads})
    node.state = dict(grip_contacts=contact)
    stage = dict(name='lift')
    assert not node._pads_lost(stage, 'can')
    now[0], contact['sim_time_s'] = 5.61, 3.06
    assert not node._pads_lost(stage, 'can')
    pads['left'] = 0.
    assert node._pads_lost(stage, 'can')
    pads['left'] = 1.
    contact['sim_time_s'] = 3.16
    assert node._pads_lost(stage, 'can')
    pads['right'] = 1.
    assert not node._pads_lost(stage, 'can')
    assert 'pad_pause_stamp' not in stage and 'pads_lost_at' not in stage
    pads['right'] = 0.
    assert not node._pads_lost(stage, 'can')
    now[0] += 1.51
    assert node._pads_lost(stage, 'can')


def test_replan_from_original_grasp_after_release_collision(pick_place, monkeypatch):
    from robot_lab_mujoco import arm_pick_place as planner
    scene = SimpleNamespace(attached='grasp', held_jaw_depths={5: -.001}, set_joints=Mock())
    attempts = []

    def plan(scene, start, obj, support, place_xy, **options):
        assert scene.attached == 'grasp' and scene.held_jaw_depths == {5: -.001}
        attempts.append(place_xy)
        scene.attached = None
        scene.held_jaw_depths.clear()
        if len(attempts) == 1:
            raise planner.PlanningError('retreat collision')
        return {'stages': ['release', 'retreat']}

    monkeypatch.setattr(planner, 'plan_place', plan)
    result, point, failures = pick_place._place_on_support(
        scene, {'elbow': 1.}, 'block', 'table', [.45, 4.45], (0., 0., 0., math.pi/2), True,
        measured_fingers={'grip': .02})
    assert point == pytest.approx([.45, 4.425]) and len(failures) == 1
    assert result['stages'][-1] == 'retreat'
    scene.set_joints.assert_called_once_with({'elbow': 1., 'grip': .02})


@pytest.mark.parametrize('transit', ['direct', 'nav2'])
def test_steady_loaded_phase_uses_physics_time_in_both_modes(pick_place, transit):
    node = object.__new__(pick_place.PickPlace)
    node.steady_command_timer = True
    node.mobile = dict(carry_radius=.8, carry_drive_ramp_seconds=2.)
    node.base_pose = (0., 0., 0., 0.)
    node.truth = {'can': (1., 0., .6)}
    node._drive_clock = Mock(return_value=4.)
    node._place_standoff = Mock(return_value=((1., 0., 0.), (2., 0.)))
    node._carry_back_off = Mock(return_value=.1)
    node._route = Mock(return_value=[])
    phase = dict(kind='drive', name='carry', carrying=True)
    task = dict(phases=[phase], phase_index=0, object='can', transit=transit, plan={})
    node._start_phase(task)
    assert phase['sim_ramp']
    assert task['plan']['carry_direct_drive']['ramp_clock'] == 'simulation'


@pytest.mark.parametrize('previous,attempt,allow', [
    ((-.00143, .00096), 1, True),  # Gazebo can 11 crossed the camera target
    ((.00143, -.00096), 1, False),
    ((-.00143, .00096), 2, False),
    ((-.00145, .00065), 1, False),  # too little improvement
])
def test_compliant_grasp_retry_after_overshoot(pick_place, monkeypatch, previous, attempt, allow):
    import numpy as np
    node = object.__new__(pick_place.PickPlace)
    node.steady_command_timer = True
    node.close_max_deflection = .026
    node.mobile = dict(align_live_grasp=True, grasp_alignment_tolerance_m=.00125)
    node.spec = SimpleNamespace(pad_geoms=('left', 'right'))
    node._table_under = Mock(return_value=SimpleNamespace(name='pickup'))
    node._plan_grasp_alignment = Mock()
    node._tcp_truth = Mock(return_value=np.array([1.000595, .0014, .57]))
    node.truth = {'payload': [1., 0., .54]}
    node.base_twist = (0., 0.)
    task = dict(object='payload', table='pickup', pose_source='truth',
                grasp_alignment_previous_shift=previous, grasp_alignment_previous_error=math.hypot(*previous),
                grasp_alignment_corrections=attempt)
    monkeypatch.setattr(pick_place, '_now', lambda: node.base_at)
    node._sim_seconds = lambda: node.base_at
    for stamp in (1., 1.3, 1.6, 1.9, 2.2):
        node.link_poses_at = node.truth_at = node.base_at = stamp
        result = node._check_grasp_alignment(task, 'align_grasp', np.array([1., 0., .57]))
    assert result['passed'] is allow
    if allow:
        assert result['align'] and result['alignment_correction'] == 2
        assert node._plan_grasp_alignment.call_args.args[3] == pytest.approx([-.0002975, -.0007])
        assert not task['grasp_alignment_samples']
    else:
        node._plan_grasp_alignment.assert_not_called()


def test_redundant_placement_preserves_grasp_and_joint_limits(pick_place, monkeypatch):
    from robot_lab_mujoco import arm_pick_place as planner
    scene = SimpleNamespace(attached='grasp', held_jaw_depths={}, set_joints=Mock(),
                            limits={'swivel': (-1., 1.)})
    start = {'swivel': .9, 'wrist': .1}
    attempts = []

    def plan(scene, current, obj, support, place_xy, over_seed, **options):
        assert current == start and scene.attached == 'grasp'
        attempts.append(over_seed)
        if over_seed is None:
            scene.attached = None
            raise planner.PlanningError('forearm collision')
        assert over_seed == pytest.approx({'swivel': .55, 'wrist': .1})
        return {'stages': ['release', 'retreat']}

    monkeypatch.setattr(planner, 'plan_place', plan)
    result, point, failures = pick_place._place_on_support(
        scene, start, 'block', 'table', [.45, 4.45], (0., 0., 0., 0.), True,
        seed_joint='swivel', measured_fingers={'grip': .02})
    assert point == [.45, 4.45] and len(failures) == 5 and len(attempts) == 6
    assert result['placement_ik_seed'] == pytest.approx({'swivel': .55})
    assert scene.set_joints.call_count == 5


def test_lift_grip_take_up_needs_two_fresh_loads_and_stays_bounded(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.spec = SimpleNamespace(aperture=[(0., 0.), (1., .10)])
    node.task = dict(object='can', loaded_grip={'shaft': .427}, planned_close={'shaft': .31})
    node.object_closure = {'can': dict(force_n=2., max_deflection_rad=.05)}
    node.min_pad_force = .1
    pads = dict(left=1.5, right=1.6)
    contact = dict(normal_force_n={'can': pads})
    node.state = dict(grip_contacts=contact)
    stage = dict(name='lift', fingers={'shaft': .31})
    node.measured = Mock(return_value={'shaft': .4765})

    def tick(t, age=0.):
        contact['sim_time_s'] = t
        node._sim_seconds = lambda: t + age
        return node._stage_fingers(stage)['shaft']

    assert tick(1.) == tick(1.1, age=.3) == .427
    pads['left'] = 0.
    assert tick(1.2) == .427
    pads['left'] = 2.2
    assert tick(1.3) == .427
    pads['left'] = 1.5
    assert tick(1.4) == pytest.approx(.4265)
    node.measured.return_value = {'shaft': .46}
    assert tick(1.4) == pytest.approx(.4265)
    assert tick(1.45) == pytest.approx(.426)
    for k in range(25):
        tick(1.5 + .1*k)
    assert tick(4.) == pytest.approx(.415)
    assert node._stage_fingers(dict(name='release', fingers={'shaft': .8})) == {'shaft': .8}


def test_slow_gazebo_hold_collects_pairs_without_advancing_or_closing(pick_place, monkeypatch):
    import numpy as np

    node = object.__new__(pick_place.PickPlace)
    node.steady_command_timer = True
    node.close_max_deflection = .01
    node.mobile = {'align_live_grasp': True}
    node.spec = SimpleNamespace(pad_geoms=('left', 'right'))
    node.truth = {'payload': [1., 0., .54]}
    node.base_twist = (0., 0.)
    node._tcp_truth = Mock(return_value=np.array([1., 0., .57]))
    node._table_under = Mock(return_value=SimpleNamespace(name='pickup'))
    node._send = Mock()
    phase = dict(kind='arm', name='pick')
    task = dict(index=0, step=0, stages=[dict(name='down_to_grasp', targets=[{}])],
                table='pickup', object='payload', pose_source='truth')
    node._observe_open_hold(task, phase)
    node._tcp_truth.assert_not_called()
    task['step'] = 1
    monkeypatch.setattr(pick_place, '_now', lambda: node.base_at)
    for t in (1., 1.2, 1.4, 1.6, 1.8):
        node.link_poses_at = node.truth_at = node.base_at = t
        node._observe_open_hold(task, phase)
        node._observe_open_hold(task, phase)
    assert len(task['grasp_alignment_samples']) == 5
    assert 'grasp_alignment_started' not in task and task['step'] == 1
    node._sim_seconds = Mock(side_effect=[10., 11.])
    assert node._check_grasp_alignment(task, 'down_to_grasp', None) is None
    node.link_poses_at = node.truth_at = node.base_at = 2.
    result = node._check_grasp_alignment(task, 'down_to_grasp', None)
    assert result['passed'] and result['alignment_pair_ages_s'][0] == [.8, .8]
    node._send.assert_not_called()


def test_tiago_room_laser_refits_selected_edge_and_rejects_stale_scans(pick_place, monkeypatch):
    from robot_lab_utils import table_docking

    node = object.__new__(pick_place.PickPlace)
    node.room_laser = True
    node.dock_mount = ((.202, 0., .0945), (1., 0., 0., 0.))
    node.dock_base_z = dict(pick=0., place=0.)
    node.dock_tolerance = node.dock_yaw_tolerance = .03
    node.base_twist = (0., 0.)
    node.base_pose = (.801, .002, -.0001, .001)
    node._drive_clock = lambda: 10.
    node.supports = {'pickup': Mock(), 'delivery': Mock()}
    task = dict(table='pickup', support='delivery', plan={'pose_sources': {}},
                last_table_dock=dict(support='pickup', stamp=9.9, x=.83, y=0., yaw=0.))
    monkeypatch.setattr(pick_place, '_now', lambda: 22.)
    fit = Mock(return_value=dict(pose=[.8, .0, .0], beams=210))
    monkeypatch.setattr(table_docking, 'table_pose', fit)
    scan = Mock()
    for stamp, received in [(9.8, 22.), (10., 19.), (10.2, 22.)]:
        node.dock_scan = (scan, stamp, received)
        with pytest.raises(ValueError, match='stale'):
            node._room_dock_base(task, 'pick')
    node.dock_scan = (scan, 10., 21.9)
    with pytest.raises(ValueError, match='selected table'):
        node._room_dock_base(task, 'place')
    fit.assert_not_called()
    assert node._room_dock_base(task, 'pick') == (.8, 0., 0., 0.)
    fit.assert_called_once_with(scan, node.dock_mount, node.supports['pickup'], task['last_table_dock'],
                                require_frontal=True)
    assert task['plan']['pick_edge_fit']['beams'] == 210
    node.base_pose = (.705, .002, -.0001, .001)
    with pytest.raises(ValueError, match='disagrees'):
        node._room_dock_base(task, 'pick')


def test_room_laser_differential_dock_turns_without_strafing(pick_place, monkeypatch):
    node = object.__new__(pick_place.PickPlace)
    node.room_laser = True
    node.dock_tolerance = .03
    node.base_pose, node.base_at = (.83, 0., 0., 0.), 10.
    node.base_twist, node.state = (0., 0.), {}
    node.drive_obstacles, node.mobile = [], {'nav_table_laser': 'base_laser_link', 'base_radius': .35}
    node._twist = Mock()
    node._approach_pose = Mock(return_value=(.83, 0., 0.))
    node._table_alignment = Mock(return_value=(.78, .02, 0.))
    node._drive_clock = lambda: 10.
    monkeypatch.setattr(pick_place, '_now', lambda: 10.)
    task = dict(interlock={'drive_ticks': 0}, log=[], transit='nav2', table='pickup')
    goal = dict(x=.83, y=0., yaw=0.)
    phase = dict(name='to_object', started=9., waypoints=[goal], waypoint=0)
    node._drive(task, phase)
    assert node._twist.call_args.args[1] < 0.
    assert not node._twist.call_args.kwargs.get('vy')
    assert phase['precision_dock'] == goal
