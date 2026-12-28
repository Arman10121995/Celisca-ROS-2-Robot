"""Prevent success reports without fresh truth and unreachable rotation windows."""
import copy
import importlib.util
from pathlib import Path

import pytest
import yaml

from robot_lab_utils.qualification import navigation_acceptance


@pytest.mark.parametrize('robot', ['four_wheel_steer_car', 'mecanum_car'])
def test_rotation_window_does_not_stop_translation_before_position_goal(robot):
    src = Path(__file__).resolve().parents[2]
    params = yaml.safe_load((src/'robot_lab_navigation/config/robots'/
                             (robot+'.yaml')).read_text())['controller_server']['ros__parameters']
    goal = params['general_goal_checker']
    assert 0 < params['FollowPath']['xy_goal_tolerance'] <= goal['xy_goal_tolerance']
    assert goal['yaw_goal_tolerance'] < 0.1


@pytest.mark.parametrize('robot', ['ackermann_car', 'rear_steer_car', 'anti_ackermann_car'])
def test_car_goal_checker_does_not_stop_at_the_default_circle(robot):
    # The stateful checker ends a goal when the estimate first enters the
    # circle; at the 0.25 m default the cars finished 0.26-0.36 m from truth.
    src = Path(__file__).resolve().parents[2]
    params = yaml.safe_load((src/'robot_lab_navigation/config/robots'/
                             (robot+'.yaml')).read_text())['controller_server']['ros__parameters']
    assert 0 < params['general_goal_checker']['xy_goal_tolerance'] <= 0.1


@pytest.mark.parametrize('robot', ['ackermann_car', 'rear_steer_car', 'anti_ackermann_car'])
def test_car_planner_inflation_covers_the_swinging_body(robot):
    # Below the circumscribed radius, Hybrid-A* routed the cars within a
    # cell of the nav_obstacle block and the swinging body end touched it.
    src = Path(__file__).resolve().parents[2]
    params = yaml.safe_load((src/'robot_lab_navigation/config/robots'/
                             (robot+'.yaml')).read_text())['global_costmap']['global_costmap']['ros__parameters']
    footprint = yaml.safe_load(params['footprint'])
    circumscribed = max((x*x + y*y) ** 0.5 for x, y in footprint)
    assert params['inflation_layer']['inflation_radius'] > circumscribed
    assert params['inflation_layer']['cost_scaling_factor'] <= 2.0


def test_stretch_plans_with_its_own_size_and_a_goal_circle_inside_the_screen():
    # V13 (2026-12-26): without an overlay it planned as a 0.10 m robot and
    # stopped on entering the 0.25 m circle, 0.263 m from goal B by truth.
    src = Path(__file__).resolve().parents[2]
    params = yaml.safe_load((src/'robot_lab_navigation/config/robots/asset_hello_stretch3.yaml').read_text())
    for name in ('global_costmap', 'local_costmap'):
        costmap = params[name][name]['ros__parameters']
        # A rear base corner of the stowed robot is 0.339 m from base_link.
        assert costmap['robot_radius'] >= 0.339
        assert costmap['inflation_layer']['inflation_radius'] > costmap['robot_radius']
    controller = params['controller_server']['ros__parameters']
    assert 0 < controller['general_goal_checker']['xy_goal_tolerance'] <= 0.1
    assert controller['FollowPath']['xy_goal_tolerance'] == controller['general_goal_checker']['xy_goal_tolerance']
    assert controller['FollowPath']['desired_linear_vel'] <= 0.2
    assert controller['FollowPath']['rotate_to_heading_angular_vel'] <= 0.5


def _controller_parameters(robot, motion_model):
    """What the launch gives controller_server, in order: overlay paths, dicts and explicit parameters."""
    from launch import LaunchContext
    from launch_ros.actions import Node
    src = Path(__file__).resolve().parents[2]
    spec = importlib.util.spec_from_file_location('nav_launch', src/'robot_lab_navigation/launch/navigation.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.get_package_share_directory = lambda _name: str(src/'robot_lab_navigation')
    captured = {}

    def node(**kwargs):
        captured.setdefault(kwargs.get('executable'), kwargs.get('parameters') or [])
        return Node(**kwargs)

    module.Node = node
    context = LaunchContext()
    for entity in module.generate_launch_description().entities:
        if type(entity).__name__ == 'DeclareLaunchArgument':
            entity.execute(context)
    context.launch_configurations.update(
        robot_model=robot, motion_model=motion_model,
        local_planner_plugin='dwb_core::DWBLocalPlanner',
        global_planner_plugin='nav2_smac_planner/SmacPlanner2D')
    module._setup(context)
    return captured['controller_server']


@pytest.mark.integration
@pytest.mark.parametrize('robot,motion_model', [
    ('asset_halodi_eve_r3_drive', 'diff'), ('asset_hello_stretch3', 'diff'), ('asset_husky', 'diff'),
    ('asset_pal_tiago', 'diff'), ('asset_turtlebot3_burger', 'diff'), ('asset_turtlebot4_standard', 'diff'),
    ('molar_hri', 'diff'), ('probot_l', 'diff'), ('asset_pr2_drive', 'omni')])
def test_robot_limits_reach_dwb(robot, motion_model):
    # Generated defaults land under /**, which outranks the overlay's own node
    # name; only explicit parameters outrank them (V13, 2026-12-26).
    from launch_ros.descriptions import Parameter
    src = Path(__file__).resolve().parents[2]
    follow = yaml.safe_load((src/'robot_lab_navigation/config/robots'/(robot+'.yaml')).read_text())[
        'controller_server']['ros__parameters']['FollowPath']
    explicit = {}
    for parameter in _controller_parameters(robot, motion_model):
        if isinstance(parameter, Parameter):
            explicit[''.join(part.text for part in parameter.name)] = parameter.value
    limits = [key for key in follow if key.startswith(('max_vel_', 'min_vel_', 'acc_lim_', 'decel_lim_', 'max_speed_'))]
    assert limits
    for key in limits:
        assert explicit['FollowPath.' + key] == follow[key]


@pytest.mark.parametrize('key,value', [
    ('outcome', 'aborted'), ('final_error_truth_m', 0.25),
    ('final_yaw_error_truth_deg', -14.0), ('truth_age_wall_s', 3.0),
    ('final_error_truth_m', float('nan')), ('final_yaw_error_truth_deg', None)])
def test_action_success_alone_cannot_pass_measured_acceptance(key, value):
    report = {'outcome': 'succeeded', 'final_error_truth_m': 0.08,
              'final_yaw_error_truth_deg': -2.0, 'truth_age_wall_s': 0.01}
    assert navigation_acceptance(report, 0.15, 5)['passed']
    bad = copy.copy(report)
    bad[key] = value
    assert not navigation_acceptance(bad, 0.15, 5)['passed']


@pytest.mark.integration
def test_selected_urdf_root_reaches_nav2_servers_and_nested_costmaps():
    from launch import LaunchContext
    src = Path(__file__).resolve().parents[2]
    path = src/'robot_lab_navigation/launch/navigation.launch.py'
    spec = importlib.util.spec_from_file_location('navigation_root_contract', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    for config, root in [('controller_server.yaml', ('local_costmap', 'local_costmap')),
                         ('planner_server.yaml', ('global_costmap', 'global_costmap')),
                         ('bt_navigator.yaml', ('bt_navigator',)),
                         ('behavior_server.yaml', ('behavior_server',))]:
        original = str(src/'robot_lab_navigation/config'/config)
        assert module._with_base_frame(original, '') == original
        rewritten = Path(module._with_base_frame(original, 'base_link').perform(LaunchContext()))
        try:
            loaded = yaml.safe_load(rewritten.read_text())
            for key in root:
                loaded = loaded[key]
            assert loaded['ros__parameters']['robot_base_frame'] == 'base_link'
        finally:
            rewritten.unlink()


def test_car_tree_backs_up_and_retries_more_than_once():
    # A car that stalls 0.1-0.2 m from a 0.1 m goal circle needs a fresh
    # approach; one retry left MuJoCo anti-Ackermann seed 2 0.15 m short.
    import xml.etree.ElementTree as ET
    src = Path(__file__).resolve().parents[2]
    tree = ET.parse(src/'robot_lab_navigation/behavior_tree/car_navigation_w_replanning_and_recovery.xml')
    recovery = tree.getroot().find('BehaviorTree/RecoveryNode')
    assert int(recovery.get('number_of_retries')) >= 3
    # Back up first; when that is blocked too, a short forward escape on the
    # current heading (both collision-checked), never an in-place spin.
    escape = recovery.find('Sequence/Fallback')
    assert [child.tag for child in escape] == ['BackUp', 'DriveOnHeading']
    assert float(escape.find('DriveOnHeading').get('dist_to_travel')) > 0
    assert recovery.find('.//Spin') is None


@pytest.mark.parametrize('name', ['simple', 'arrival', 'lattice'])
def test_spin_trees_go_on_after_a_refused_move(name):
    # V8 (2026-12-06): MOLAR's estimate sat inside the inscribed radius of a
    # CELISCA pillar, Spin refused ("Collision Ahead") and, as the first step
    # of a strict sequence, aborted goal B. A refused spin or back-up must
    # not end the recovery.
    import xml.etree.ElementTree as ET
    src = Path(__file__).resolve().parents[2]
    tree = ET.parse(src/f'robot_lab_navigation/behavior_tree/{name}_navigation_w_replanning_and_recovery.xml')
    recovery = tree.getroot().find('BehaviorTree/RecoveryNode/Sequence')
    assert [child.tag for child in recovery] == ['Fallback', 'Wait', 'Fallback']
    spin, escape = recovery.findall('Fallback')
    assert [child.tag for child in spin] == ['Spin', 'AlwaysSuccess']
    assert [child.tag for child in escape] == ['BackUp', 'DriveOnHeading', 'AlwaysSuccess']


def test_behavior_server_provides_the_car_escape():
    import yaml
    src = Path(__file__).resolve().parents[2]
    params = yaml.safe_load((src / 'robot_lab_navigation/config/behavior_server.yaml').read_text())
    server = params['behavior_server']['ros__parameters']
    assert 'drive_on_heading' in server['behavior_plugins']
    assert server['drive_on_heading']['plugin'] == 'nav2_behaviors/DriveOnHeading'


@pytest.mark.integration
def test_car_lookahead_follows_turning_radius_arcs():
    """Round 62: the 0.8 m lookahead cut the S-curve round cone 0 (0.05 m footprint clearance)."""
    import importlib.util
    src = Path(__file__).resolve().parents[2]
    spec = importlib.util.spec_from_file_location('nav_launch', src / 'robot_lab_navigation/launch/navigation.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    params = module.CAR_PARAMS['controller_server']
    assert params['FollowPath.lookahead_dist'] <= 1.25 * module.CAR_TURNING_RADIUS
    assert params['FollowPath.min_lookahead_dist'] < params['FollowPath.lookahead_dist'] < params['FollowPath.max_lookahead_dist']
