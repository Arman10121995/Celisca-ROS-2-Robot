"""Legged mapping/navigation launch wiring (2026-10-13).

In slam/nav a walking robot gets its provisioned rl_sar policy (it is the
only way it follows /cmd_vel) and leg kinematic odometry replaces wheel
odometry as the EKF's odom0, in every backend that runs the policy.
"""
import importlib.util
import os
from unittest import mock

import pytest

_BRINGUP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _build(**overrides):
    try:
        from launch import LaunchContext
        from launch.actions import DeclareLaunchArgument
        spec = importlib.util.spec_from_file_location(
            'robot_lab_legged_nav_launch', os.path.join(_BRINGUP, 'launch', 'simulated_robot.launch.py'))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        description = module.generate_launch_description()
    except Exception as exc:  # pragma: no cover - workspace not installed
        pytest.skip('launch file needs the installed workspace: %s' % exc)
    context = LaunchContext()
    for entity in description.entities:
        if isinstance(entity, DeclareLaunchArgument) and entity.default_value is not None:
            context.launch_configurations[entity.name] = ''.join(
                part.perform(context) for part in entity.default_value)
    context.launch_configurations.update(dict(gui='false', start_rviz='false'), **overrides)
    with mock.patch.object(module, '_run_id_actions', lambda: []):
        actions = module._build_simulation_actions(context)
    return context, actions


def _walk(items):
    for item in items:
        yield item
        handler = getattr(item, '_RegisterEventHandler__event_handler', None)
        nested = getattr(handler, '_OnActionEventBase__actions_on_event', None)
        if isinstance(nested, (list, tuple)):
            yield from _walk(nested)


def _text(context, value):
    from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def _parameters(context, node):
    flat = {}
    for entry in node._Node__parameters:
        if isinstance(entry, dict):
            for key, value in entry.items():
                key = key if isinstance(key, str) else _text(context, key)
                flat[key] = value if isinstance(value, (bool, int, float)) else _text(context, value)
    return flat


@pytest.mark.integration
@pytest.mark.parametrize('mode', ['nav', 'slam'])
def test_go2_walks_with_leg_odometry_in_mujoco(mode):
    from launch.actions import IncludeLaunchDescription
    from launch_ros.actions import Node
    context, actions = _build(robot_model='unitree_go2', simulator='mujoco', mode=mode,
                              map_name='nav_obstacle')
    every = list(_walk(actions))
    nodes = [a for a in every if isinstance(a, Node)]
    executables = {getattr(n, '_Node__node_executable', '') for n in nodes}
    assert 'legged-policy-controller' in executables
    assert 'leg_odometry' in executables
    policy = next(n for n in nodes if n._Node__node_executable == 'legged-policy-controller')
    assert _parameters(context, policy)['policy'].split('\n')[0].endswith('go2_moe_cts')
    odometry = next(n for n in nodes if n._Node__node_executable == 'leg_odometry')
    params = _parameters(context, odometry)
    assert params['base_link'].split('\n')[0] == 'base'
    assert 'FL_foot' in params['robot_description']
    local = [a for a in every if isinstance(a, IncludeLaunchDescription) and _text(
        context, a.launch_description_source._LaunchDescriptionSource__location).endswith(
            'local_localization.launch.py')]
    arguments = {_text(context, k): _text(context, v) for k, v in local[0].launch_arguments}
    assert arguments['odom0'] == '/leg_odometry'


@pytest.mark.integration
@pytest.mark.parametrize('robot,simulator,gains,rate', [
    ('unitree_go2', 'pybullet', True, '500'), ('unitree_g1_29dof', 'pybullet', True, '1000'),
    ('unitree_go2', 'mujoco', True, ''), ('unitree_go2', 'isaac', False, '200')])
def test_a_walking_robot_gets_the_simulators_gains_and_step(robot, simulator, gains, rate):
    from launch.actions import IncludeLaunchDescription
    from launch_ros.actions import Node
    context, actions = _build(robot_model=robot, simulator=simulator, mode='nav', map_name='nav_obstacle')
    every = list(_walk(actions))
    policy = next(a for a in every if isinstance(a, Node) and a._Node__node_executable == 'legged-policy-controller')
    assert _parameters(context, policy)['gains_in_targets'] is gains
    display = next(a for a in every if isinstance(a, IncludeLaunchDescription) and _text(
        context, a.launch_description_source._LaunchDescriptionSource__location).endswith('%s_simulator.launch.py' % simulator))
    arguments = {_text(context, k): _text(context, v) for k, v in display.launch_arguments}
    assert arguments.get('physics_rate', '') == rate
    assert '/legged_policy/joint_targets' in arguments['joint_pd_config']


@pytest.mark.parametrize('odom0,gyro', [('/leg_odometry', False), ('/odom/ground_truth', True)])
def test_the_ekf_takes_a_walking_robots_yaw_rate_from_leg_odometry(odom0, gyro):
    """The planar filter would read a swaying body's gyro z as its yaw rate."""
    import importlib.util
    from launch import LaunchContext
    path = os.path.join(os.path.dirname(_BRINGUP), 'robot_lab_localization', 'launch', 'local_localization.launch.py')
    spec = importlib.util.spec_from_file_location('local_localization_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update({
        'use_sim_time': 'true', 'use_python_imu_republisher': 'true', 'robot_model': 'unitree_go2',
        'odom0': odom0, 'base_frame': 'base'})
    ekf = module._setup(context)[0]
    overridden = [key for entry in ekf._Node__parameters if isinstance(entry, dict) for key in entry]
    assert ('imu0_config' in {_text(context, key) for key in overridden}) is not gyro


@pytest.mark.integration
@pytest.mark.parametrize('source,odom0', [('truth', '/odom/ground_truth'), ('wheels', '/robot_lab_controller/odom')])
def test_wheel_odometry_runs_outside_gazebo_and_can_feed_the_ekf(source, odom0):
    from launch.actions import IncludeLaunchDescription
    from launch_ros.actions import Node
    context, actions = _build(robot_model='labbot', simulator='mujoco', mode='nav',
                              map_name='nav_obstacle', odometry_source=source)
    every = list(_walk(actions))
    wheel = [a for a in every if isinstance(a, Node)
             and getattr(a, '_Node__node_executable', '') == 'wheel_odometry']
    assert wheel, 'wheel odometry not started'
    params = _parameters(context, wheel[0])
    assert params['left_wheel_joint'].split('\n')[0] == 'labbot_left_wheel_joint'
    local = [a for a in every if isinstance(a, IncludeLaunchDescription) and _text(
        context, a.launch_description_source._LaunchDescriptionSource__location).endswith(
            'local_localization.launch.py')]
    arguments = {_text(context, k): _text(context, v) for k, v in local[0].launch_arguments}
    assert arguments['odom0'] == odom0


@pytest.mark.integration
def test_wheeled_robots_keep_their_odometry():
    from launch.actions import IncludeLaunchDescription
    from launch_ros.actions import Node
    context, actions = _build(robot_model='bumperbot', simulator='mujoco', mode='nav',
                              map_name='nav_obstacle')
    every = list(_walk(actions))
    assert not [a for a in every if isinstance(a, Node)
                and getattr(a, '_Node__node_executable', '') == 'leg_odometry']
    local = [a for a in every if isinstance(a, IncludeLaunchDescription) and _text(
        context, a.launch_description_source._LaunchDescriptionSource__location).endswith(
            'local_localization.launch.py')]
    arguments = {_text(context, k): _text(context, v) for k, v in local[0].launch_arguments}
    assert arguments['odom0'] == '/odom/ground_truth'


@pytest.mark.integration
@pytest.mark.parametrize('robot,simulator,spin,override,policy', [
    # The default go2_moe_cts turns on the spot on all three (2026-12-23).
    ('unitree_go2', 'mujoco', 'true', 'auto', ''), ('unitree_go2', 'gazebo', 'true', 'auto', ''),
    ('unitree_go2', 'isaac', 'true', 'auto', ''), ('bumperbot', 'mujoco', 'true', 'auto', ''),
    # 2026-10-19 (1ab2b48): go2_himloco does not hold a turn on the spot in Isaac either.
    ('unitree_go2', 'mujoco', 'false', 'auto', 'go2_himloco'),
    ('unitree_go2', 'gazebo', 'false', 'auto', 'go2_himloco'),
    ('unitree_go2', 'isaac', 'false', 'auto', 'go2_himloco'),
    ('unitree_go2', 'isaac', 'true', 'true', 'go2_himloco'), ('bumperbot', 'mujoco', 'false', 'false', '')])
def test_robots_that_cannot_spin_back_up_instead(robot, simulator, spin, override, policy):
    from launch.actions import IncludeLaunchDescription
    context, actions = _build(robot_model=robot, simulator=simulator, mode='nav',
                              map_name='nav_obstacle', spin_in_place=override, legged_policy=policy)
    navigation = [a for a in _walk(actions) if isinstance(a, IncludeLaunchDescription) and _text(
        context, a.launch_description_source._LaunchDescriptionSource__location).endswith(
            'navigation.launch.py')]
    arguments = {_text(context, k): _text(context, v) for k, v in navigation[0].launch_arguments}
    assert arguments['spin_recovery'] == spin


@pytest.mark.integration
@pytest.mark.parametrize('robot,simulator,model,radius,override,policy', [
    ('unitree_go2', 'mujoco', 'forward_arc', '0.4', 'auto', 'go2_himloco'),
    ('unitree_go2', 'isaac', 'forward_arc', '0.4', 'auto', 'go2_himloco'),
    ('unitree_b2', 'mujoco', 'forward_arc', '0.5', 'auto', ''), ('unitree_b2', 'pybullet', 'forward_arc', '0.5', 'auto', ''), ('bumperbot', 'mujoco', 'diff', None, 'auto', ''),
    ('unitree_go2', 'isaac', 'diff', None, 'true', 'go2_himloco'), ('unitree_go2', 'mujoco', 'diff', None, 'auto', '')])
def test_robots_that_cannot_turn_on_the_spot_plan_forward_arcs(robot, simulator, model, radius, override, policy):
    from launch.actions import IncludeLaunchDescription
    context, actions = _build(robot_model=robot, simulator=simulator, mode='nav',
                              map_name='nav_obstacle', spin_in_place=override, legged_policy=policy)
    navigation = [a for a in _walk(actions) if isinstance(a, IncludeLaunchDescription) and _text(
        context, a.launch_description_source._LaunchDescriptionSource__location).endswith(
            'navigation.launch.py')]
    arguments = {_text(context, k): _text(context, v) for k, v in navigation[0].launch_arguments}
    assert arguments['motion_model'] == model
    if radius:
        assert arguments['turning_radius'] == radius
    assert float(arguments['recovery_speed']) == (0.4 if robot == 'unitree_b2' else 0.0)


@pytest.mark.integration
@pytest.mark.parametrize('robot,map_name,override,model', [
    ('unitree_go2', 'generated_hills_legged', 'auto', 'forward_arc'), ('unitree_a1', 'generated_hills_legged', 'auto', 'forward_arc'),
    ('unitree_go2', 'generated_hills_legged', 'true', 'diff'), ('unitree_a1', 'nav_obstacle', 'auto', 'diff')])
def test_legged_robots_plan_with_their_body_on_generated_terrain(robot, map_name, override, model):
    runtime = os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime')
    if map_name.startswith('generated_') and not os.path.isdir(os.path.join(runtime, 'terrain', map_name)):
        pytest.skip(f'{map_name} is not generated on this host')
    from launch.actions import IncludeLaunchDescription
    context, actions = _build(robot_model=robot, simulator='mujoco', mode='nav', map_name=map_name, spin_in_place=override)
    navigation = [a for a in _walk(actions) if isinstance(a, IncludeLaunchDescription) and _text(
        context, a.launch_description_source._LaunchDescriptionSource__location).endswith(
            'navigation.launch.py')]
    arguments = {_text(context, k): _text(context, v) for k, v in navigation[0].launch_arguments}
    assert arguments['motion_model'] == model
    assert arguments['spin_recovery'] == ('false' if model == 'forward_arc' else 'true')


def test_forward_arc_navigation_plans_curves_and_never_spins():
    import importlib.util
    spec = importlib.util.spec_from_file_location('robot_lab_navigation_launch', os.path.join(
        _BRINGUP, '..', 'robot_lab_navigation', 'launch', 'navigation.launch.py'))
    navigation = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(navigation)
    except Exception as exc:  # pragma: no cover - workspace not installed
        pytest.skip('navigation launch needs ROS: %s' % exc)
    planner, controller = navigation._compatible_planners('forward_arc', 'auto', 'auto')
    assert planner == 'nav2_smac_planner/SmacPlannerHybrid'
    with pytest.raises(ValueError):
        navigation._compatible_planners('forward_arc', 'nav2_smac_planner/SmacPlanner2D', 'auto')
    plan = navigation._motion_model_overrides('planner_server', 'forward_arc', planner, 0.4)[0]
    assert plan['GridBased.minimum_turning_radius'] == 0.4
    assert plan['GridBased.motion_model_for_search'] == 'DUBIN'
    assert plan['GridBased.allow_reverse_expansion'] is False
    # Position goals: nearby poses are tried when the requested one has no path.
    assert plan['GridBased.plugin'] == 'robot_lab_controller::AnyPosePlanner'
    assert plan['GridBased.inner_plugin'] == planner
    # The shift and Smac's own stop short of a blocked pose add to the goal error.
    assert plan['GridBased.goal_shift'] + plan['GridBased.tolerance'] <= 0.15 + 1e-9
    assert plan['GridBased.arrived_distance'] <= 0.15
    tree = os.path.join(_BRINGUP, '..', 'robot_lab_navigation', 'behavior_tree',
                        'forward_navigation_w_replanning_and_recovery.xml')
    text = open(navigation._tree_with_action_servers(tree, recovery_speed=0.4)).read()
    assert 'backup_speed="0.4"' in text and ' speed="0.4"' in text and '"0.25"' not in text
    follow = navigation._motion_model_overrides('controller_server', 'forward_arc', planner, 0.4)[0]
    assert follow['FollowPath.use_rotate_to_heading'] is False
    assert follow['FollowPath.allow_reversing'] is False
    # The goal is reached at the closest approach, not at the tolerance's edge.
    assert follow['general_goal_checker.plugin'] == 'robot_lab_controller::ClosestApproachGoalChecker'


    # A turn-in-place base keeps the forward search but with a tight radius.
    diff = navigation._motion_model_overrides('planner_server', 'diff', planner)[0]
    assert diff['GridBased.minimum_turning_radius'] == navigation.DIFF_HYBRID_TURNING_RADIUS < 0.4
    assert not navigation._motion_model_overrides('planner_server', 'diff', 'nav2_smac_planner/SmacPlanner2D')


def test_lattice_planner_falls_back_to_2d_near_the_goal():
    """V10: lattice replans failed 0.08-0.14 m from three goals (2026-11-28)."""
    import importlib.util
    import xml.etree.ElementTree as ET
    root = os.path.join(_BRINGUP, '..', 'robot_lab_navigation')
    spec = importlib.util.spec_from_file_location('robot_lab_navigation_launch_lattice', os.path.join(
        root, 'launch', 'navigation.launch.py'))
    navigation = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(navigation)
    except Exception as exc:  # pragma: no cover - workspace not installed
        pytest.skip('navigation launch needs ROS: %s' % exc)
    lattice = navigation._planner_parameter_overrides(
        'planner_server', 'nav2_smac_planner/SmacPlannerLattice', 'auto')[0]
    assert lattice['planner_plugins'] == ['GridBased', 'NearGoal']
    assert lattice['NearGoal.plugin'] == 'nav2_smac_planner/SmacPlanner2D'
    plain = navigation._planner_parameter_overrides(
        'planner_server', 'nav2_smac_planner/SmacPlanner2D', 'auto')[0]
    assert 'planner_plugins' not in plain
    tree = ET.parse(os.path.join(root, 'behavior_tree',
                                 'lattice_navigation_w_replanning_and_recovery.xml'))
    fallback = tree.find('.//Fallback')
    first, near = list(fallback)
    assert first.get('planner_id') == 'GridBased'
    assert [node.tag for node in near] == ['GoalReached', 'ComputePathToPose']
    assert near[1].get('planner_id') == 'NearGoal'


def _localization_launch():
    spec = importlib.util.spec_from_file_location('robot_lab_global_localization_launch', os.path.join(
        _BRINGUP, '..', 'robot_lab_localization', 'launch', 'global_localization.launch.py'))
    localization = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(localization)
    except Exception as exc:  # pragma: no cover - workspace not installed
        pytest.skip('localization launch needs ROS: %s' % exc)
    return localization


def test_amcl_overlays_are_specific_to_robot_and_room(tmp_path):
    resolve = _localization_launch().amcl_overlays
    robot = 'asset_elephant_myagv_pro_pro630_f100'
    room = 'mobile_fetch_lab_f100'
    config = os.path.join(_BRINGUP, '..', 'robot_lab_localization', 'config')
    assert resolve(config, robot, room) == [os.path.join(config, 'robots', robot, room + '.yaml')]
    assert resolve(config, robot, room + '_walled') == []
    assert resolve(config, 'other_robot', room) == []
    base = tmp_path / 'robots' / 'lab.yaml'
    override = tmp_path / 'robots' / 'lab' / 'room.yaml'
    override.parent.mkdir(parents=True)
    base.touch()
    override.touch()
    assert resolve(tmp_path, 'lab', 'room') == [str(base), str(override)]
    assert resolve(tmp_path, 'lab', '../lab/room') == [str(base)]


def test_amcl_recovery_is_opt_in():
    """V9: AMCL's random-particle recovery stays off unless requested."""
    from launch.actions import DeclareLaunchArgument
    localization = _localization_launch()
    arguments = {action.name: action for action in localization.generate_launch_description().entities
                 if isinstance(action, DeclareLaunchArgument)}
    assert arguments['amcl_recovery'].default_value[0].text == 'false'
    assert arguments['localization_relocalize'].default_value[0].text == 'false'
    assert localization.amcl_recovery_enabled('true') and not localization.amcl_recovery_enabled('false')
    assert localization.AMCL_RECOVERY_ALPHAS == {'recovery_alpha_slow': 0.001, 'recovery_alpha_fast': 0.1}


def test_parallel_steering_samples_backward_translation():
    """Crab/in_phase wheels translate in any direction: DWB must sample
    backwards too, or a goal behind the base deadlocks (2026-10-15)."""
    import importlib.util
    path = os.path.join(os.path.dirname(__file__), '..', '..', 'robot_lab_navigation', 'launch',
                        'navigation.launch.py')
    spec = importlib.util.spec_from_file_location('robot_lab_navigation_launch_parallel', path)
    navigation = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(navigation)
    except Exception as exc:  # pragma: no cover - workspace not installed
        pytest.skip('navigation launch needs ROS: %s' % exc)
    follow = navigation._motion_model_overrides(
        'controller_server', 'omni_parallel', 'nav2_navfn_planner/NavfnPlanner')[0]
    assert follow['FollowPath.min_vel_x'] < 0 < follow['FollowPath.max_vel_y']
    assert 'robot_lab_controller::ParallelSteeringCritic' in follow['FollowPath.critics']


@pytest.mark.integration
@pytest.mark.parametrize('mode,backend', [
    ('nav', 'pybullet'), ('display', 'pybullet'), ('nav', 'mujoco'),
    ('display', 'mujoco'), ('display', 'isaac')])
def test_f100_pickup_keeps_the_onboard_camera_and_backend_specific_drive(mode, backend):
    import json
    from launch.actions import IncludeLaunchDescription
    from launch_ros.actions import Node

    robot = 'asset_elephant_myagv_pro_pro630_f100'
    runtime = os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime')
    if not os.path.isdir(os.path.join(runtime, 'external_assets', 'models', robot)):
        pytest.skip('installed F100 fixture required')
    context, actions = _build(robot_model=robot, mode=mode, simulator=backend,
                              map_name='mobile_fetch_lab_f100_walled', allow_experimental_assets='true')
    node, = [a for a in _walk(actions) if isinstance(a, Node)
             and a._Node__node_executable == 'urdf_pick_place.py']
    params = _parameters(context, node)
    assert params.get('steady_command_timer', False) is (backend == 'pybullet' and mode == 'nav')
    simulator, = [a for a in _walk(actions) if isinstance(a, IncludeLaunchDescription)
                  and _text(context, a.launch_description_source._LaunchDescriptionSource__location)
                  .endswith(f'{backend}_simulator.launch.py')]
    args = {_text(context, k): _text(context, v) for k, v in simulator.launch_arguments}
    drive = json.loads(args['drive_config'])
    assert drive.get('pybullet_roller_anchors', False) is (backend == 'pybullet' and mode == 'nav')
    assert json.loads(args['pickup_rgbd_pose']) == [1.36, 0., .97, 0., 1., 0., 0.]
    assert not args.get('workcell_rgbd_pose')
    assert params['workcell_rgbd'] is True
    assert os.path.isfile(params['rgbd_bindings'].splitlines()[0])
    assert params['world_path'].splitlines()[0].endswith('/mobile_fetch_lab_f100_walled.world')


def test_holonomic_payload_overlay_provides_explicit_dwb_limits():
    import importlib.util
    from pathlib import Path
    from launch import LaunchContext

    package = Path(__file__).resolve().parents[2] / 'robot_lab_navigation'
    spec = importlib.util.spec_from_file_location('robot_lab_navigation_launch_payload', package / 'launch/navigation.launch.py')
    navigation = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(navigation)
    overlay = package / 'config/robots/asset_elephant_myagv_pro_pro630_f100.yaml'
    limits = dict(parameter.evaluate(LaunchContext()) for parameter in navigation._dwb_profile_parameters(overlay))
    assert limits['FollowPath.max_vel_x'] == limits['FollowPath.max_speed_xy'] == .15
    assert limits['FollowPath.max_vel_y'] == .10
    assert limits['FollowPath.acc_lim_y'] == .20
    scaled = dict(parameter.evaluate(LaunchContext()) for parameter in
                  navigation._dwb_profile_parameters(overlay, motion_scale=.5))
    for key, value in limits.items():
        assert scaled[key] == (value if key.endswith('_samples') else value / 2)
    parameters = navigation._dwb_profile_parameters(overlay, motion_scale=.5, bidirectional=True)
    loaded = dict(parameter.evaluate(LaunchContext()) for parameter in parameters)
    assert len(loaded) == len(parameters)
    assert loaded['FollowPath.min_vel_x'] == -loaded['FollowPath.max_vel_x'] == -.075
    assert loaded['FollowPath.vx_samples'] == 11
    assert loaded['FollowPath.vtheta_samples'] == 13
    for invalid in [0., -.1, 1.01, float('nan')]:
        with pytest.raises(ValueError, match='DWB motion scale'):
            navigation._dwb_profile_parameters(overlay, motion_scale=invalid)


def test_stretch_dwb_overlay_can_override_footprint_critic_and_speed():
    import importlib.util
    from pathlib import Path
    from launch import LaunchContext

    package = Path(__file__).resolve().parents[2] / 'robot_lab_navigation'
    spec = importlib.util.spec_from_file_location('robot_lab_navigation_launch_stretch',
                                                  package / 'launch/navigation.launch.py')
    navigation = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(navigation)
    overlay = package / 'config/robots/native_stretch.yaml'
    parameters = navigation._dwb_profile_parameters(overlay, ('critics', 'ObstacleFootprint.scale'))
    explicit = dict(parameter.evaluate(LaunchContext()) for parameter in parameters)
    assert 'ObstacleFootprint' in explicit['FollowPath.critics']
    assert 'BaseObstacle' not in explicit['FollowPath.critics']
    assert explicit['FollowPath.ObstacleFootprint.scale'] > 0
    assert explicit['FollowPath.max_speed_xy'] == .09


def test_rpp_latches_the_goal_position_by_default():
    """Isaac Bumperbot swung through goal B's heading for 70 s at 0.03-0.07 m
    from a 0.07 m tolerance (2026-12-06): RPP runs as GoalLatchingRPP."""
    import importlib.util
    import xml.etree.ElementTree as ET
    path = os.path.join(os.path.dirname(__file__), '..', '..', 'robot_lab_navigation', 'launch',
                        'navigation.launch.py')
    spec = importlib.util.spec_from_file_location('robot_lab_navigation_launch_latch', path)
    navigation = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(navigation)
    except Exception as exc:  # pragma: no cover - workspace not installed
        pytest.skip('navigation launch needs ROS: %s' % exc)
    latching = navigation.GOAL_LATCHING_RPP_PLUGIN
    assert navigation._rpp_plugin_overrides(navigation.RPP_PLUGIN, False, 'true') == {
        'FollowPath.plugin': latching}
    assert navigation._rpp_plugin_overrides(navigation.MPPI_PLUGIN, True, 'true') == {
        'Arrival.plugin': latching}
    assert navigation._rpp_plugin_overrides(navigation.RPP_PLUGIN, True, 'false') == {}
    assert navigation._rpp_plugin_overrides('dwb_core::DWBLocalPlanner', False, 'true') == {}
    # MPPI gets the latch only on request, through the generic wrapper.
    assert navigation._mppi_latch_overrides(navigation.MPPI_PLUGIN, 'false') == {}
    assert navigation._mppi_latch_overrides(navigation.MPPI_PLUGIN, 'true') == {
        'FollowPath.plugin': navigation.GOAL_LATCHING_PLUGIN,
        'FollowPath.inner_plugin': navigation.MPPI_PLUGIN}
    assert navigation._mppi_latch_overrides(navigation.RPP_PLUGIN, 'true') == {}
    plugins = ET.parse(os.path.join(os.path.dirname(__file__), '..', '..', 'robot_lab_controller',
                                    'goal_latching_rpp_plugin.xml'))
    declared = {c.get('name'): c.get('base_class_type') for c in plugins.getroot().iter('class')}
    assert declared == {latching: 'nav2_core::Controller',
                        navigation.GOAL_LATCHING_PLUGIN: 'nav2_core::Controller'}


def test_mppi_on_a_differential_base_gets_the_arrival_controller():
    """MPPI came within 0.05-0.19 m of 8 of 15 goals without settling (R7.7):
    a Regulated Pure Pursuit 'Arrival' controller finishes its approach."""
    import importlib.util
    path = os.path.join(os.path.dirname(__file__), '..', '..', 'robot_lab_navigation', 'launch',
                        'navigation.launch.py')
    spec = importlib.util.spec_from_file_location('robot_lab_navigation_launch_arrival', path)
    navigation = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(navigation)
    except Exception as exc:  # pragma: no cover - workspace not installed
        pytest.skip('navigation launch needs ROS: %s' % exc)
    mppi = navigation.MPPI_PLUGIN
    assert navigation._uses_arrival_controller(mppi, 'diff', '', 'auto')
    assert not navigation._uses_arrival_controller(mppi, 'diff', '', 'false')
    assert not navigation._uses_arrival_controller(mppi, 'omni', '', 'auto')
    assert not navigation._uses_arrival_controller(navigation.RPP_PLUGIN, 'diff', '', 'auto')
    assert not navigation._uses_arrival_controller(mppi, 'diff', '/robot_lab_follow_path', 'auto')
    config = os.path.join(os.path.dirname(path), '..', 'config')
    params = navigation._arrival_controller_parameters(
        os.path.join(config, 'controller_server.yaml'), os.path.join(config, 'robots', 'bumperbot.yaml'))
    assert params['controller_plugins'] == ['FollowPath', 'Arrival']
    assert params['Arrival.plugin'] == navigation.RPP_PLUGIN
    assert params['Arrival.use_rotate_to_heading'] is True
    # The robot's own speeds win over the base defaults.
    assert params['Arrival.desired_linear_vel'] == 0.3
    assert params['Arrival.rotate_to_heading_angular_vel'] == 0.15
    tree = os.path.join(os.path.dirname(path), '..', 'behavior_tree',
                        'arrival_navigation_w_replanning_and_recovery.xml')
    import xml.etree.ElementTree as ET
    follow = [node.get('controller_id') for node in ET.parse(tree).iter('FollowPath')]
    assert follow == ['FollowPath', 'Arrival']


@pytest.mark.integration
def test_forward_arc_robots_default_to_a_curvature_aware_planner():
    from launch.actions import IncludeLaunchDescription
    context, actions = _build(robot_model='unitree_go2', simulator='mujoco', mode='nav',
                              map_name='nav_obstacle', legged_policy='go2_himloco')
    navigation = [a for a in _walk(actions) if isinstance(a, IncludeLaunchDescription) and _text(
        context, a.launch_description_source._LaunchDescriptionSource__location).endswith(
            'navigation.launch.py')]
    arguments = {_text(context, k): _text(context, v) for k, v in navigation[0].launch_arguments}
    assert arguments['global_planner_plugin'] == 'nav2_smac_planner/SmacPlannerHybrid'
    # Where its controller can spin (the default go2_moe_cts), the mode's
    # default grid planner stays.
    context, actions = _build(robot_model='unitree_go2', simulator='isaac', mode='nav',
                              map_name='nav_obstacle')
    navigation = [a for a in _walk(actions) if isinstance(a, IncludeLaunchDescription) and _text(
        context, a.launch_description_source._LaunchDescriptionSource__location).endswith(
            'navigation.launch.py')]
    arguments = {_text(context, k): _text(context, v) for k, v in navigation[0].launch_arguments}
    assert arguments['global_planner_plugin'] == 'nav2_smac_planner/SmacPlanner2D'


@pytest.mark.integration
def test_a_get_up_policy_selects_the_walk_it_hands_back_to():
    from launch_ros.actions import Node
    recovery = '/workspace/molar/robot_lab_runtime/training/go2_get_up_roll_r2/policy'
    context, actions = _build(robot_model='unitree_go2', simulator='mujoco', mode='loc',
                              map_name='nav_empty', legged_recovery_policy=recovery)
    policy = next(a for a in _walk(actions) if isinstance(a, Node)
                  and a._Node__node_executable == 'legged-policy-controller')
    params = {k: str(v).split('\n')[0] for k, v in _parameters(context, policy).items()}
    assert params['policy'].endswith('go2_moe_cts') and params['recovery_policy'] == recovery
    # Without one, the get-up policy would be ignored: refuse instead.
    with pytest.raises(RuntimeError, match='needs a walk policy'):
        _build(robot_model='unitree_go2', simulator='mujoco', mode='loc', map_name='nav_empty',
               legged_policy='none', legged_recovery_policy=recovery)


def test_tiago_doorway_amcl_is_limited_to_the_two_room_lab():
    import yaml
    resolve = _localization_launch().amcl_overlays
    config = os.path.join(_BRINGUP, '..', 'robot_lab_localization', 'config')
    path, = resolve(config, 'asset_pal_tiago', 'mobile_fetch_lab_rooms')
    with open(path) as stream:
        params = yaml.safe_load(stream)['amcl']['ros__parameters']
    assert 0 < params['update_min_d'] < .055
    assert 0 < params['update_min_a'] < .05
    assert path not in resolve(config, 'asset_pal_tiago', 'mobile_fetch_lab_can')
    assert path not in resolve(config, 'asset_hello_stretch3', 'mobile_fetch_lab_rooms')
