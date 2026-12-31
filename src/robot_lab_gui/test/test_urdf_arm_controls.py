"""Generic mobile-arm page: profile joints, real contract feedback and Tk input."""
import json
import math
import os
from pathlib import Path
import sys
import time
import tkinter as tk
from tkinter import ttk
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_lab_gui import molar_controls
from robot_lab_gui.molar_controls import SCHEMA
from robot_lab_gui.urdf_arm_controls import UrdfArmControls, arm_config, selectable, validate_arm_feedback

ROOT = Path(__file__).resolve().parents[3]
J1, J2 = 'pro630_joint1_to_base', 'pro630_joint2_to_joint1'
URDF = '''<robot name="arm">
 <link name="base_link"/><link name="pro630_base"/><link name="pro630_link1"/><link name="pro630_link2"/>
 <joint name="pro630_mount_joint" type="fixed"><parent link="base_link"/><child link="pro630_base"/></joint>
 <joint name="%s" type="revolute"><parent link="pro630_base"/><child link="pro630_link1"/>
  <axis xyz="0 0 1"/><limit lower="-3.14" upper="3.14" effort="5" velocity="1"/></joint>
 <joint name="%s" type="revolute"><parent link="pro630_link1"/><child link="pro630_link2"/>
  <axis xyz="0 0 -1"/><limit lower="-2.6" upper="2.6" effort="43.4" velocity="1"/></joint>
</robot>''' % (J1, J2)
CONFIG = dict(schema=SCHEMA, panel='arm', home={J1: 0., J2: 0.}, base_motion_limits=[.1, .2], joints={
    J1: dict(mode='position', lower=-3.14, upper=3.14, max_velocity=1., effort=5., kp=200., kd=4.47),
    J2: dict(mode='position', lower=-2.6, upper=2.6, max_velocity=1., effort=43.4, kp=1736., kd=13.18)})


def command(backend='isaac', mode='display'):
    return ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py',
            'robot_model:=asset_elephant_myagv_pro_pro630', 'simulator:=' + backend, 'mode:=' + mode,
            'map_name:=nav_empty']


@pytest.fixture
def model(tmp_path):
    path = tmp_path / 'drive.urdf'
    path.write_text(URDF)
    return path


def contract_state(model, positions=(.1, -.2)):
    """Feedback from the real shared contract, not a hand-written state."""
    sys.path.insert(0, str(ROOT / 'src/robot_lab_utils'))
    from robot_lab_utils.urdf_articulation import URDFArticulation
    contract = URDFArticulation(CONFIG, URDF, str(model))
    contract.step(dict(zip((J1, J2), positions)), {J1: 0., J2: 0.}, .01)
    return contract.state()


def test_selectable_only_for_arm_panel_profiles():
    profile = {'articulation': CONFIG}
    for backend in molar_controls.BACKENDS:
        assert selectable('asset_elephant_myagv_pro_pro630', backend, 'nav', 'simulation', profile)
    assert not selectable('x', 'mujoco', 'display', 'hardware', profile)
    assert not selectable('x', 'mujoco', 'gait', 'simulation', profile)
    assert not selectable('x', 'other', 'display', 'simulation', profile)
    molar = {'articulation': dict(CONFIG, panel=None)}
    assert not selectable('molar_hri', 'mujoco', 'display', 'simulation', molar)
    velocity = {'articulation': dict(CONFIG, joints={J1: dict(CONFIG['joints'][J1], mode='velocity')})}
    assert arm_config(velocity) is None
    assert arm_config({}) is None


def test_real_contract_feedback_validates_and_mismatches_are_rejected(model):
    state = contract_state(model)
    channels = validate_arm_feedback(state, model, CONFIG)
    assert set(channels) == {J1, J2} and channels[J2]['measured'] == -.2
    for mutate in (lambda s: s['channels'].pop(),
                   lambda s: s['channels'][1].update(name=J1),
                   lambda s: s['channels'][0].update(limits=[-4., 3.14]),
                   lambda s: s['channels'][0].update(mode='velocity'),
                   lambda s: s['channels'][0].update(coupled=True),
                   lambda s: s['channels'][0].update(measured=math.nan),
                   lambda s: s['channels'][0].update(max_velocity=0.),
                   lambda s: s.update(state_monotonic=time.monotonic() - 10.),
                   lambda s: s.update(model_sha256='b' * 64)):
        bad = json.loads(json.dumps(state))
        mutate(bad)
        with pytest.raises((ValueError, KeyError)):
            validate_arm_feedback(bad, model, CONFIG)


@pytest.fixture
def panel(model, monkeypatch):
    if not os.environ.get('DISPLAY'):
        pytest.skip('Actual Tk requires Xvfb or a display')
    app = tk.Tk()
    app.geometry('720x850')
    app.robot_var = tk.StringVar(value='asset_elephant_myagv_pro_pro630')
    app.simulator_var = tk.StringVar(value='isaac')
    app.mode_var = tk.StringVar(value='display')
    app.launch_kind_var = tk.StringVar(value='simulation')
    app.map_var = tk.StringVar(value='nav_empty')
    app._robot_config = lambda: {'articulation': CONFIG}
    app._resolve_robot_path = lambda: str(model)
    app.process = None
    app._launch_running = False
    app.notebook = ttk.Notebook(app)
    app.notebook.pack(fill='both', expand=True)
    app.launch_tab = ttk.Frame(app.notebook)
    app.notebook.add(app.launch_tab, text='Launch')
    app.other_tab = ttk.Frame(app.notebook)
    app.notebook.add(app.other_tab, text='Other')
    app.control_notebook = ttk.Notebook(app.launch_tab)
    app.control_notebook.pack(fill='both', expand=True)
    widget = UrdfArmControls(app.control_notebook, app)
    app.drive_page = ttk.Frame(app.control_notebook)
    app.control_notebook.add(app.drive_page, text='Drive')
    app.update()
    monkeypatch.setattr(molar_controls, 'String', lambda **kw: SimpleNamespace(**kw), raising=False)
    monkeypatch.setattr(molar_controls, 'Empty', lambda: SimpleNamespace(), raising=False)
    monkeypatch.setattr(molar_controls, 'Trigger', SimpleNamespace(Request=lambda: SimpleNamespace()), raising=False)
    try:
        yield widget
    finally:
        widget.close()
        for job in app.tk.call('after', 'info'):
            app.tk.call('after', 'cancel', job)
        app.destroy()


def activate(panel, model):
    panel.app.process = Mock(args=command(panel.app.simulator_var.get(), panel.app.mode_var.get()))
    panel.app.process.poll.return_value = None
    panel.app._launch_running = True
    panel.node = Mock()
    panel.node.get_publishers_info_by_topic.return_value = [SimpleNamespace(endpoint_gid=b'arm-gid')]
    panel.node.count_subscribers.return_value = 1
    panel.pub, panel.heartbeat, panel.stop_client = Mock(), Mock(), Mock()
    panel.stop_client.service_is_ready.return_value = True
    panel.receive(SimpleNamespace(data=json.dumps(contract_state(model))),
                  SimpleNamespace(source_timestamp=time.time_ns(), publisher_gid=b'arm-gid'))


def sent(panel):
    return json.loads(panel.pub.publish.call_args.args[0].data)


def test_rows_follow_profile_and_only_explicit_actions_publish(panel, model):
    assert panel.joint_names == (J1, J2)
    assert [panel.joint_frame.winfo_children()[i].cget('text') for i in (0, 1)] == [
        'J1 · joint1_to_base', 'J2 · joint2_to_joint1']
    activate(panel, model)
    assert panel.ready()
    assert panel.target_vars[J2].get() == pytest.approx(-.2)       # measured, not zero
    panel.after_cancel(panel.job)
    panel.tick()
    assert 'J2 -0.200 rad (-11.5°)' in panel.feedback.get()
    panel.scales[J1].set(1.)
    panel.app.update()
    panel.pub.publish.assert_not_called()
    panel.apply_buttons[J1].invoke()
    assert sent(panel)['targets'] == {J1: 1.}
    panel.jog_buttons[J2, 1].invoke()
    assert sent(panel)['targets'][J2] == pytest.approx(-.15)
    panel.home_button.invoke()
    assert sent(panel)['targets'] == {J1: 0., J2: 0.}
    count = panel.pub.publish.call_count
    panel.target_vars[J2].set(2.7)                                   # outside the source limit
    panel.apply_buttons[J2].invoke()
    assert panel.pub.publish.call_count == count


def test_ownership_loss_holds_and_revokes(panel, model):
    activate(panel, model)
    panel.app.control_notebook.select(panel.app.drive_page)
    panel.app.update()
    assert panel.state is None and not panel.ready()
    panel.stop_client.call_async.assert_called_once()
    assert not panel.apply(J1)
    panel.pub.publish.assert_not_called()


def enable_planning(panel, model):
    panel.app.simulator_var.set('mujoco')
    panel.app._robot_config = lambda: {'articulation': dict(CONFIG,
        planning=dict(schema='robot_lab.articulation_plan.v1', backend='mujoco'))}
    activate(panel, model)
    panel.state['planning'] = dict(schema='robot_lab.articulation_plan.v1', available=True,
                                  phase='idle', message='Choose joint targets')


def test_tool_jog_edits_without_moving_then_requires_matching_plan(panel, model):
    enable_planning(panel, model)
    articulation = dict(panel.arm(), cartesian=dict(schema='robot_lab.cartesian_goal.v1',
                                                    reference_frame='base_link', tip_frame='tool'))
    panel.app._robot_config = lambda: {'articulation': articulation}
    state = panel.state['planning']
    state['tool'] = dict(schema='robot_lab.cartesian_goal.v1', frame='base_link', tip_frame='tool',
                         position=[.4, 0., .6], rpy_deg=[0., 30., 0.])
    panel.update_buttons()
    panel.jog_tool(2, 1)
    panel.pub.publish.assert_not_called()
    panel.plan_pose_button.invoke()
    request = sent(panel)
    assert request['operation'] == 'plan_cartesian'
    assert request['pose'] == dict(frame='base_link', position=[.4, 0., .62], orientation='keep')
    state.update(phase='ready', request_id=request['request_id'], plan_id='0'*32,
                 cartesian_request=request['pose'])
    panel.update_buttons()
    assert panel.execute_button.instate(['!disabled'])
    assert panel.execute_plan()
    assert sent(panel)['operation'] == 'execute_plan'
    panel.jog_tool(0, -1)
    assert not panel.execute_plan()


def test_plan_execute_are_separate_and_edits_revoke_local_execution(panel, model):
    enable_planning(panel, model)
    panel.target_vars[J1].set(.4)
    assert panel.plan_targets()
    request = sent(panel)
    assert request['operation'] == 'plan' and request['targets'][J1] == .4
    assert request['plant_id'] == panel.state['plant_id']
    assert request['model_sha256'] == panel.state['model_sha256']
    assert panel.pub.publish.call_count == 1
    panel.state['planning'].update(phase='ready', plan_id='a'*32,
        request_id=request['request_id'], targets=request['targets'])
    assert panel.plan_matches()
    panel.target_vars[J1].set(.5)
    assert not panel.execute_plan() and panel.pub.publish.call_count == 1
    panel.target_vars[J1].set(.4)
    assert panel.execute_plan()
    execute = sent(panel)
    assert execute['operation'] == 'execute_plan' and execute['plan_id'] == 'a'*32
    assert 'targets' not in execute
    panel.stop()
    assert not panel.plan_request and not panel.plan_matches()


def test_plan_home_builds_source_target_without_sending_motion(panel, model):
    enable_planning(panel, model)
    assert panel.plan_home()
    assert sent(panel)['operation'] == 'plan'
    assert sent(panel)['targets'] == {J1: 0., J2: 0.}
    assert panel.pub.publish.call_count == 1
    panel.app.simulator_var.set('isaac')
    assert not panel.planning_enabled() and not panel.execute_plan()


def test_a_mechanically_coupled_finger_is_reported_not_commanded(tmp_path):
    from robot_lab_utils.urdf_articulation import URDFArticulation
    urdf = '''<robot name="hand"><link name="base"/><link name="left"/><link name="right"/>
     <joint name="f1" type="prismatic"><parent link="base"/><child link="left"/><axis xyz="0 1 0"/>
      <limit lower="-0.001" upper="0.04" effort="20" velocity="0.3"/></joint>
     <joint name="f2" type="prismatic"><parent link="base"/><child link="right"/><axis xyz="0 -1 0"/>
      <limit lower="-0.001" upper="0.04" effort="20" velocity="0.3"/></joint></robot>'''
    path = tmp_path / 'hand.urdf'
    path.write_text(urdf)
    config = dict(schema=SCHEMA, panel='arm', home={'f1': .04}, couplings={
        'f2': dict(joint='f1', multiplier=1., offset=0., mechanical=True)}, joints={
        'f1': dict(mode='position', lower=-.001, upper=.04, max_velocity=.025, effort=20., kp=800., kd=20.)})
    contract = URDFArticulation(config, urdf, str(path))
    contract.step({'f1': .02, 'f2': .02}, {'f1': 0., 'f2': 0.}, .01)
    found = validate_arm_feedback(contract.state(), str(path), config)
    assert set(found) == {'f1', 'f2'} and found['f2']['coupled']
    assert arm_config({'articulation': config})['joints'].keys() == {'f1'}


def test_pick_place_runs_only_on_request_with_fresh_idle_node(panel, model):
    profile = {'articulation': CONFIG, 'pick_place': {'arm_joints': [J1, J2]}}
    panel.app._robot_config = lambda: profile
    activate(panel, model)
    panel.pick_pub = Mock()
    panel.update_pick_place()
    assert panel.pick_run_button.instate(['disabled'])              # no node state yet
    state = dict(schema='robot_lab.pick_place_state.v1', phase='idle', message='ready',
                 objects=['pickup_cube'], supports=['pickup_table', 'place_table'], last_result=None)
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(state)))
    panel.update_pick_place()
    assert panel.pick_object.get() == 'pickup_cube' and panel.pick_run_button.instate(['!disabled'])
    panel.pick_support.set('place_table')
    panel.pick_pub.publish.assert_not_called()                      # choosing sends nothing
    assert panel.run_pick_place()
    request = json.loads(panel.pick_pub.publish.call_args.args[0].data)
    assert request == dict(object='pickup_cube', support='place_table', lift=.1, pose_source='truth')
    panel.pick_home.set(True)
    assert panel.run_pick_place()
    assert json.loads(panel.pick_pub.publish.call_args.args[0].data) == dict(request, return_home=True)
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(dict(state, phase='executing'))))
    panel.update_pick_place()
    assert not panel.run_pick_place() and panel.pick_stop_button.instate(['!disabled'])
    panel.pick_lift.set(.5)
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(state)))
    assert not panel.run_pick_place()                               # lift outside 0.03-0.25 m


def test_camera_pose_source_is_offered_only_when_the_node_has_it(panel, model):
    profile = {'articulation': CONFIG, 'pick_place': {'arm_joints': [J1, J2], 'mobile': {}}}
    panel.app._robot_config = lambda: profile
    activate(panel, model)
    panel.pick_pub = Mock()
    state = dict(schema='robot_lab.pick_place_state.v1', phase='idle', message='ready', mobile=True,
                 objects=['fetch_block', 'other_block'], supports=['drop_table'], last_result=None)
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(state)))
    panel.update_pick_place()
    assert list(panel.pick_source_box['values']) == ['Simulator truth']
    state.update(pose_sources=['truth', 'rgbd'], rgbd_objects=['fetch_block'])
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(state)))
    panel.update_pick_place()
    assert list(panel.pick_source_box['values']) == ['Simulator truth', 'RGB-D camera']
    panel.pick_source.set('RGB-D camera')
    panel.pick_object.set('other_block')
    panel.update_pick_place()
    assert panel.pick_run_button.instate(['disabled'])
    assert 'fetch_block' in panel.pick_status.get()
    assert not panel.run_pick_place()                               # no declared colour and size
    panel.pick_pub.publish.assert_not_called()
    panel.pick_object.set('fetch_block')
    panel.update_pick_place()
    assert panel.pick_run_button.instate(['!disabled'])
    assert 'head camera' in panel.pick_status.get()
    panel.pick_state['workcell_rgbd'] = True
    panel.update_pick_place()
    assert 'overhead pickup camera' in panel.pick_status.get()
    panel.pick_lift_entry.delete(0, 'end')
    assert not panel.run_pick_place()
    panel.pick_lift.set(.10)
    assert panel.run_pick_place()
    assert json.loads(panel.pick_pub.publish.call_args.args[0].data)['pose_source'] == 'rgbd'
    state['last_result'] = dict(outcome='succeeded', perceived=dict(frames_used=4, spread_m=.0012))
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(state)))
    panel.update_pick_place()
    assert '4 frames · 1.2 mm spread' in panel.pick_status.get()
    assert 'Pickup estimate' not in panel.pick_status.get()
    state['last_result']['perceived']['error_m'] = .0003
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(state)))
    panel.update_pick_place()
    assert 'Pickup estimate vs simulator · 0.3 mm' in panel.pick_status.get()


def test_mobile_node_labels_the_section_as_fetch(panel, model):
    profile = {'articulation': CONFIG, 'pick_place': {'arm_joints': [J1, J2], 'mobile': {}}}
    panel.app._robot_config = lambda: profile
    activate(panel, model)
    state = dict(schema='robot_lab.pick_place_state.v1', phase='idle', message='ready', mobile=True,
                 objects=['fetch_block'], supports=['drop_table', 'pickup_table'], last_result=None)
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(state)))
    panel.update_pick_place()
    assert panel.pick_frame.cget('text').startswith('Fetch') and panel.pick_run_button.cget('text') == 'Run fetch'
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(dict(state, phase='executing', drive_phase='clear'))))
    panel.update_pick_place()
    assert 'until the base stops' in panel.pick_status.get()
    result = dict(passed=True, outcome='succeeded', stages=[dict(phase='clear_arrived')])
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(dict(state, last_result=result))))
    panel.update_pick_place()
    assert 'unverified' in panel.pick_status.get() and 'Succeeded' not in panel.pick_status.get()
    result['stages'][0].update(passed=True, max_release_shift_m=.0012, max_release_rotation_rad=.01,
                               object_final_pose=[.45, 2.05, .575, 1., 0., 0., 0.])
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(dict(state, last_result=result))))
    panel.update_pick_place()
    assert 'Succeeded' in panel.pick_status.get() and '1.20 mm · 0.57°' in panel.pick_status.get()
    panel.pick_pub = Mock()
    panel.app.mode_var.set('nav')
    activate(panel, model)
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(state)))
    panel.update_pick_place()
    assert panel.pick_run_button.instate(['disabled'])
    assert not panel.run_pick_place()
    assert 'Nav2 transit action' in panel.pick_status.get()
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(dict(state, nav2_available=True))))
    panel.update_pick_place()
    assert panel.pick_run_button.instate(['!disabled'])
    panel.pick_home.set(True)                                       # hidden for a mobile robot, never sent
    assert not panel.pick_home_box.winfo_manager()
    assert panel.run_pick_place()
    request = json.loads(panel.pick_pub.publish.call_args.args[0].data)
    assert request['transit'] == 'nav2' and 'return_home' not in request
    panel.pick_pub.reset_mock()
    panel.app.mode_var.set('display')
    activate(panel, model)
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(dict(state, restart_required=True,
        message='Loaded footprint retained. Restart the simulation before another fetch.'))))
    panel.update_pick_place()
    assert panel.pick_run_button.instate(['disabled'])
    assert not panel.run_pick_place()
    panel.pick_pub.publish.assert_not_called()
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(dict(state, ready=False,
        feedback_blocker='Waiting for measured base pose on /odom/ground_truth'))))
    panel.update_pick_place()
    assert panel.pick_run_button.instate(['disabled'])
    assert 'base pose' in panel.pick_status.get()
    assert not panel.run_pick_place()
    panel.pick_pub.publish.assert_not_called()
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(dict(state, mobile=False))))
    panel.update_pick_place()
    assert panel.pick_run_button.cget('text') == 'Run pick / place'


def test_fetch_shows_measured_lift_and_distinguishes_nav2_handoff(panel, model):
    profile = {'articulation': CONFIG, 'pick_place': {'arm_joints': [J1, J2], 'mobile': {}}}
    panel.app._robot_config = lambda: profile
    activate(panel, model)
    state = dict(schema='robot_lab.pick_place_state.v1', phase='executing', mobile=True,
                 objects=['can'], supports=['table'], drive_phase='carry', max_carry_drift_m=.0049,
                 last_completed=dict(stage='lift', passed=True, rise_m=.0991))

    def show():
        panel.receive_pick_place(SimpleNamespace(data=json.dumps(state)))
        panel.update_pick_place()
        return panel.pick_status.get()

    assert '99.1 mm' in show() and '4.9 mm' in show()
    state['approach_tf'] = dict(age_s=.025)
    assert 'Map approach · base transform 25 ms old' in show()
    state['table_scan'] = dict(beams=162, span_m=.99682)
    assert 'Map approach' not in show()
    assert 'Table edge · 162 laser returns · 0.997 m visible' in show()
    state['table_scan']['span_m'] = float('inf')
    assert 'Table edge' not in show()
    state['nav2_scan'] = dict(error_m=.0215, age_s=.58)
    assert 'AMCL error at scan · 21.5 mm · 0.6 sim s ago' in show()
    state['nav2_scan']['age_s'] = -1.
    assert 'AMCL error at scan' not in show()
    state['nav2_scan'] = None
    assert 'AMCL error at scan' not in show()
    state['payload_envelope'] = dict(radius_m=.0942, check_error_m=.003)
    assert 'load radius 94.2 mm · centre vs simulator 3.0 mm' in show()
    state['encoder_motion'] = dict(peak_m=.0041)
    assert 'Peak movement from arm encoders · 4.1 mm' in show()
    state['encoder_motion']['peak_m'] = float('nan')
    assert 'arm encoders' not in show()
    state['payload_envelope']['check_error_m'] = float('nan')
    assert 'load radius' not in show()
    state['carry_pads'] = dict(normal_force_n=dict(left=2.7, right=0.), bilateral=False)
    assert 'left 2.70 N' in show() and 'right 0.00 N' in show() and 'both pads' in show()
    state['carry_pads'].update(normal_force_n=dict(left=2.7, right=2.3), bilateral=True)
    assert 'right 2.30 N' in show() and 'both pads' not in show()
    state['pad_motion'] = dict(samples=2, peak_shift_m=dict(left=.0031, right=.0012))
    assert 'Peak contact shift · left 3.1 mm · right 1.2 mm' in show()
    state['pad_motion']['samples'] = 1
    assert 'Peak contact shift' not in show()
    state['carry_pads']['normal_force_n'].pop('right')
    assert 'Pad force' not in show()
    goal = dict(phase='carry_nav2', status=5, handed_over=True,
                goal=[.4, .8, 1.57], truth=[.3, .7, 1.4])
    stages = [dict(phase='carry_footprint_ready', consumers=['local', 'global']),
              goal, dict(phase='carry_arrived', final_pose=[.4, 1.4, 0., 1.57], max_carry_drift_m=.0049),
              dict(phase='clear_arrived', passed=True, max_release_shift_m=.001,
                   max_release_rotation_rad=.01, object_final_pose=[0., 0., .575, 1., 0., 0., 0.])]
    state.update(phase='idle', last_result=dict(outcome='succeeded', passed=True, transit='nav2', stages=stages))
    assert 'handed off' in show() and 'Both costmaps' in show()
    assert 'Peak movement relative to base · 4.9 mm' in show()
    stages[2].update(laser_alignment={'scans': 10}, laser_error_m=.0014)
    assert 'Delivery laser dock vs simulator · 1.4 mm' in show()
    state['last_result']['perceived'] = dict(frames_used=3, spread_m=.0001, survey_delta_m=.0012)
    assert 'RGB-D before drive vs at pickup · 1.2 mm' in show()
    fit = dict(lateral_correction_m=-.0038, reference_beams=35)
    state['last_result']['plan'] = dict(pickup_scans=[fit], dock_heights={
        'pick': dict(calibrated_m=-.0039, observed_m=-.0038)})
    assert 'calibrated base height -3.9 mm · simulator difference +0.10 mm' in show()
    assert 'second table · 35 returns · -3.8 mm lateral correction' in show()
    fit['lateral_correction_m'] = float('nan')
    assert 'second table' not in show()
    stages[2]['laser_error_m'] = float('nan')
    assert 'laser dock' not in show()
    goal.update(localization_error_m=.141)
    assert 'AMCL error at scan' not in show()
    goal.update(localization_at_sample=dict(error_m=.0123, travel_to_stop_m=.032))
    assert 'AMCL error at scan · 12.3 mm' in show() and 'scan to stop · 32.0 mm' in show()
    goal['localization_at_sample']['error_m'] = float('nan')
    assert 'AMCL error at scan' not in show()
    goal.update(status=4, handed_over=False)
    assert 'goal reached' in show()
    goal.update(status=5)
    assert 'No confirmed loaded Nav2 leg' in show()
    stages[-1]['max_release_shift_m'] = .1
    assert 'unverified' in show()
    stopped = dict(stage='above_object', passed=False, projected_tool_drift_m=.02323, payload_drift_m=0.)
    state['last_result'].update(outcome='failed', passed=False, stages=[stopped])
    assert 'projected tool shift 23.2 mm · object shift 0.0 mm' in show()
    stopped.pop('payload_drift_m')
    assert 'projected tool shift' not in show()
    state['last_result']['interrupted_carry'] = dict(
        max_carry_drift_m=.009, pad_motion=dict(samples=42, peak_shift_m=dict(left=.0001, right=.003)),
        final_pad_load=dict(normal_force_n=dict(left=1.5, right=0.), bilateral=False))
    assert 'Last pad force · left 1.50 N · right 0.00 N' in show()
    assert 'Peak contact shift · left 0.1 mm · right 3.0 mm' in show()
    assert 'Waiting for both pads' not in show()


def test_gripper_presets_are_explicit_and_held_joints_are_excluded_from_plans(panel, model):
    config = dict(CONFIG, planning={'joints': [J1]}, grip_presets={J2: {'open': .3, 'close': 0.}},
                  grip_joints=[J2], grip_aperture={J2: [[0., 0.], [.3, .06]]})
    panel.app._robot_config = lambda: {'articulation': config}
    panel.rebuild()
    assert [button.cget('text') for button in panel.grip_buttons] == ['Open', 'Close']
    assert not panel.apply_grip_preset(J2, .3)
    activate(panel, model)
    panel.apply_grip_preset(J2, .3)
    assert json.loads(panel.pub.publish.call_args.args[0].data)['targets'] == {J2: .3}
    assert panel.current_targets() == {J1: panel.target_vars[J1].get()}
    opening, _feedback, _aperture, button = panel.grip_openings[J2]
    panel.update_buttons()
    opening.set(30.)
    button.invoke()
    assert json.loads(panel.pub.publish.call_args.args[0].data)['targets'] == {J2: .15}
    panel.pub.publish.reset_mock()
    opening.set(61.)
    button.invoke()
    panel.pub.publish.assert_not_called()


def test_gripper_opening_follows_a_jaw_that_closes_with_its_shaft_angle(panel, model):
    config = dict(CONFIG, planning={'joints': [J1]}, grip_joints=[J2], grip_aperture={J2: [[0., .06], [.3, 0.]]})
    panel.app._robot_config = lambda: {'articulation': config}
    panel.rebuild()
    activate(panel, model)
    opening, _feedback, _aperture, button = panel.grip_openings[J2]
    panel.update_buttons()
    opening.set(20.)
    button.invoke()
    assert json.loads(panel.pub.publish.call_args.args[0].data)['targets'][J2] == pytest.approx(.2)


def test_pickup_preview_is_opt_in_and_drops_stale_frames(panel, model):
    pytest.importorskip('sensor_msgs.msg')
    pytest.importorskip('PIL.ImageTk')
    profile = {'articulation': CONFIG, 'pick_place': {'arm_joints': [J1, J2], 'mobile': {}}}
    panel.app._robot_config = lambda: profile
    activate(panel, model)
    state = dict(schema='robot_lab.pick_place_state.v1', phase='idle', mobile=True,
                 workcell_rgbd=True, objects=['fetch_block'], supports=['drop_table'])
    panel.receive_pick_place(SimpleNamespace(data=json.dumps(state)))
    panel.update_pick_place()
    view = panel.pickup_preview
    assert view.node is panel.node and view.subscription is None
    view.toggle.invoke()
    assert panel.node.create_subscription.call_args.args[1] == '/pickup_camera/rgb/image_raw'
    frame = SimpleNamespace(encoding='rgb8', width=2, height=2, step=8, data=bytes(16))
    view.receive(frame)
    assert view.photo.width() == view.photo.height() == 2
    view.last_frame -= 4.
    panel.update_pick_place()
    assert view.photo is None
    view.receive(frame)
    subscription = view.subscription
    panel.pick_received -= 3.
    panel.update_pick_place()
    panel.node.destroy_subscription.assert_called_once_with(subscription)
    assert not view.enabled.get() and view.photo is None and view.subscription is None


def transport_ready(panel, model, monkeypatch, tmp_path, script):
    """The LEAP-on-FER case selected and owned, with a stand-in for the cycle script."""
    from robot_lab_gui import hand_transport_controls
    app = panel.app
    app.robot_var.set('asset_leap_fer')
    app.simulator_var.set('pybullet')
    app.map_var.set('leap_fer_transport')
    activate(panel, model)
    app.process.args = ['ros2', 'launch', 'robot_lab_bringup', 'simulated_robot.launch.py',
                        'robot_model:=asset_leap_fer', 'simulator:=pybullet', 'mode:=display',
                        'map_name:=leap_fer_transport']
    panel.receive(SimpleNamespace(data=json.dumps(contract_state(model))),
                  SimpleNamespace(source_timestamp=time.time_ns(), publisher_gid=b'arm-gid'))
    fake = tmp_path / 'cycle.py'
    fake.write_text(script)
    monkeypatch.setattr(hand_transport_controls, 'SCRIPT', str(fake))
    monkeypatch.setenv('ROBOT_LAB_RUNTIME_ROOT', str(tmp_path / 'runtime'))
    assert panel.ready()
    return panel.hand_transport


def refreshed(panel, model):
    panel.receive(SimpleNamespace(data=json.dumps(contract_state(model))),
                  SimpleNamespace(source_timestamp=time.time_ns(), publisher_gid=b'arm-gid'))
    panel.update_buttons()


def test_transport_is_offered_only_for_its_robot_map_and_simulator(panel, model, monkeypatch, tmp_path):
    transport = panel.hand_transport
    panel.update_buttons()
    assert not transport.winfo_manager()
    transport_ready(panel, model, monkeypatch, tmp_path, '')
    panel.update_buttons()
    assert transport.winfo_manager() == 'grid' and not transport.run_button.instate(['disabled'])
    panel.app.map_var.set('nav_empty')
    panel.update_buttons()
    assert transport.run_button.instate(['disabled']) and 'leap_fer_transport' in transport.status.get()
    assert not transport.run()
    panel.app.simulator_var.set('mujoco')
    panel.update_buttons()
    assert 'PyBullet or Isaac' in transport.status.get()


def test_transport_reports_its_stages_and_runs_once_per_launch(panel, model, monkeypatch, tmp_path):
    from robot_lab_gui import hand_transport_controls
    go = tmp_path / 'go'
    transport = transport_ready(panel, model, monkeypatch, tmp_path, '''import json, os, sys, time
print('stage: close_1', file=sys.stderr, flush=True)
while not os.path.exists(%r):
    time.sleep(.01)
print(json.dumps(dict(argv=sys.argv[1:], passed=True, transport_m=.3, place_error_m=.004,
                      checks={n: True for n in %r})))
''' % (str(go), hand_transport_controls.CHECKS))
    assert transport.run() and not transport.run()
    deadline = time.monotonic() + 10.
    while transport.stage() != 'close 1' and time.monotonic() < deadline:
        time.sleep(.01)
    refreshed(panel, model)
    assert transport.status.get() == 'Running · close 1'
    # Nothing else may command the joints meanwhile.
    panel.pub.publish.reset_mock()
    assert panel.home_button.instate(['disabled']) and not panel.home() and not panel.jog(J1, 1)
    panel.pub.publish.assert_not_called()
    go.touch()
    transport.process.wait(timeout=10.)
    refreshed(panel, model)
    assert 'Passed · block moved 300 mm, set down 4.0 mm' in transport.status.get()
    report = json.loads((transport.out/'report.json').read_text())
    assert report['argv'] == ['leap_bench', '--simulator', 'pybullet', '--description', str(model)]
    assert panel.home() and transport.run_button.instate(['disabled']) and not transport.run()
    panel.app.process = Mock(args=panel.app.process.args)
    panel.app.process.poll.return_value = None
    refreshed(panel, model)
    assert not transport.run_button.instate(['disabled'])


@pytest.mark.parametrize('end', ('stop', 'selection', 'close'))
def test_stop_ends_the_transport_before_the_joints_are_held(panel, model, monkeypatch, tmp_path, end):
    transport = transport_ready(panel, model, monkeypatch, tmp_path, 'import time\ntime.sleep(60)\n')
    assert transport.run()
    process = transport.process
    alive = []
    panel.stop_client.call_async.side_effect = lambda _request: alive.append(process.poll() is None)
    if end == 'stop':
        transport.stop_button.invoke()
    elif end == 'selection':
        panel.app.map_var.set('nav_empty')
    else:
        panel.close()
    assert process.poll() is not None and not transport.running()
    assert alive and not any(alive)


def test_transport_summaries_never_call_an_incomplete_report_a_pass():
    from robot_lab_gui.hand_transport_controls import CASES, CHECKS, last_stage, summary
    checks = {name: True for name in CHECKS}
    assert summary(dict(passed=True, checks=dict(checks, home=False), transport_m=.3, place_error_m=0.)) == (
        'Not passed · checks not met: home.')
    assert summary(dict(passed=False, checks={}, error='no plan')) == 'Not passed · no plan.'
    assert summary({}) == 'Not passed · incomplete report.'
    assert last_stage('stage: lift\nwarning\nstage: return_home\n') == 'return home'
    sys.path.insert(0, str(ROOT / 'src/robot_lab_utils'))
    import importlib
    from robot_lab_utils import hand_arm
    for robot, (module, world) in CASES.items():
        hand = module.replace('_bench', '').replace('_transport', '')
        arm = hand_arm.arm_name(importlib.import_module('robot_lab_utils.' + module))
        assert (robot, world) == ('asset_%s_%s' % (hand, arm), '%s_%s_transport' % (hand, arm))
        assert (ROOT / 'src/robot_lab_maps/maps' / world).is_dir()


def test_load_preview_shows_only_current_confirmations_and_zoom_resets(panel):
    view = panel.load_preview
    points = [[-.3, -.25], [.6, -.25], [.6, .25], [-.3, .25]]
    envelope = dict(center_base_m=[.45, 0., .59], radius_m=.095)
    state = dict(phase='executing', drive_phase='carry', requested_xy_m=points,
                 payload_envelope=envelope)
    view.show(state)
    assert 'Waiting' in view.title.cget('text')
    view.show(dict(state, loaded_costmaps_ready=True))
    assert 'Both costmaps confirmed' in view.title.cget('text')
    assert view.canvas.find_withtag('load') and view.canvas.find_withtag('outline')
    assert not view.canvas.find_withtag('encoders')
    motion = dict(center_base_m=[.46, 0., .59])
    view.show(dict(state, loaded_costmaps_ready=True, encoder_motion=motion))
    assert view.canvas.find_withtag('encoders')
    before = view.canvas.coords('load')
    view.zoom.set(True)
    view._draw()
    after = view.canvas.coords('load')
    assert after[2] - after[0] > before[2] - before[0]
    stage = dict(phase='carry_footprint_ready', payload='fetch_can', requested_xy_m=points)
    arrival = dict(phase='carry_arrived', encoder_motion=motion)
    result = dict(object='fetch_can', plan=dict(payload_envelope=envelope), stages=[stage, arrival])
    view.show(dict(phase='idle', last_result=result))
    assert 'Recorded request' in view.title.cget('text') and view.canvas.find_withtag('encoders')
    view.show({})
    assert not view.canvas.find_all() and not view.zoom.get() and not view.grid_info()


def mixed_arm(model):
    from robot_lab_utils.urdf_articulation import URDFArticulation

    joints = dict(CONFIG['joints'])
    extra = ''
    for name in ('forearm_roll', 'wrist_roll'):
        extra += f'''<link name="{name}"/><joint name="{name}" type="continuous">
            <parent link="pro630_link2"/><child link="{name}"/>
            <axis xyz="1 0 0"/><limit effort="10" velocity=".5"/></joint>'''
        joints[name] = dict(mode='velocity', max_velocity=.5, effort=10., kp=0., kd=40.)
    urdf = URDF.replace('</robot>', extra+'</robot>')
    model.write_text(urdf)
    config = dict(CONFIG, fixed_base=True, joints=joints)
    contract = URDFArticulation(config, urdf, str(model))
    contract.step({J1: .1, J2: -.2, 'forearm_roll': 1.4, 'wrist_roll': -2.},
                  {**dict.fromkeys(joints, 0.), 'forearm_roll': .02}, .01)
    return dict(articulation=config, supported_simulators=['isaac'], supported_modes=['display']), contract.state()


def test_mixed_arm_requires_bounded_roll_units_and_supported_simulator(model):
    profile, state = mixed_arm(model)
    config = arm_config(profile)
    assert selectable('bench', 'isaac', 'display', 'simulation', profile)
    assert not selectable('bench', 'mujoco', 'display', 'simulation', profile)
    assert not selectable('bench', 'isaac', 'nav', 'simulation', profile)
    channels = validate_arm_feedback(state, str(model), config)
    roll = channels['forearm_roll']
    original = dict(roll)
    for change in (dict(mode='position'), dict(units='rad'), dict(units='m/s'), dict(coupled=True),
                   dict(limits=[-.6, .5]), dict(limits=[0., .5]), dict(max_velocity=.51),
                   dict(measured_velocity=float('nan')), dict(target=.75)):
        roll.update(change)
        with pytest.raises(ValueError):
            validate_arm_feedback(state, str(model), config)
        roll.update(original)
    config['joints']['forearm_roll']['max_velocity'] = float('inf')
    assert arm_config(profile) is None


def test_mixed_arm_edits_are_inert_and_only_one_roll_can_run(panel, model):
    activate(panel, model)
    profile, state = mixed_arm(model)
    panel.app._robot_config = lambda: profile
    panel.rebuild()
    panel.receive(SimpleNamespace(data=json.dumps(state)),
                  SimpleNamespace(source_timestamp=time.time_ns(), publisher_gid=b'arm-gid'))
    assert panel.ready()
    panel.show_feedback()
    panel.update_buttons()
    assert '0.020 rad/s' in panel.feedback.get() and 'Fixed base' in panel.feedback.get()
    assert not panel.planning_enabled()
    first, second = panel.rate_names
    assert panel.target_vars[first].get() == 0. and panel.target_vars[second].get() == 0.
    panel.scales[first].set(.2)
    panel.pub.publish.assert_not_called()
    panel.apply_buttons[first].invoke()
    assert sent(panel)['targets'] == {first: .2, second: 0.}
    panel.jog_buttons[second, -1].invoke()
    assert sent(panel)['targets'] == {first: 0., second: -.05}
    count = panel.pub.publish.call_count
    panel.joint_query.set('forearm ROLL')
    assert panel.joint_rows[first].grid_info() and not panel.joint_rows[second].grid_info()
    assert panel.pub.publish.call_count == count and panel.fixed_stop.instate(['!disabled'])
    panel.zero_rates.invoke()
    assert sent(panel)['targets'] == {first: 0., second: 0.}
    panel.joint_query.set('')
    assert all(row.grid_info() for row in panel.joint_rows.values())
    assert not panel.send({first: .51})
    assert not panel.send({first: .1, second: -.1})
    panel.target_vars[first].set(.1)
    panel.apply_buttons[first].invoke()
    panel.apply_buttons[J1].invoke()
    assert sent(panel)['targets'] == {first: 0., second: 0., J1: .1}
    panel.home_button.invoke()
    assert sent(panel)['targets'] == {first: 0., second: 0., J1: 0., J2: 0.}
