"""Terrain localization launch wiring (V4 terrain navigation, 2026-12-18).

On a generated terrain in loc/nav modes the simulator's scan is renamed to
/scan_raw, terrain_localization republishes /scan and owns map -> odom, and
AMCL stops broadcasting its transform.  Other maps are unchanged.
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_legged_navigation_launch import _build, _text  # noqa: E402

_TERRAIN = os.path.join(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'),
                        'terrain', 'generated_hills', 'manifest.json')


def _parameters(context, node):
    flat = {}
    for entry in node._Node__parameters:
        if isinstance(entry, dict):
            for key, value in entry.items():
                key = key if isinstance(key, str) else _text(context, key)
                if isinstance(value, (list, tuple)) and all(isinstance(v, (bool, int, float)) for v in value):
                    flat[key] = list(value)                # a numeric list, e.g. initial_pose
                else:
                    flat[key] = value if isinstance(value, (bool, int, float)) else _text(context, value)
    return flat


def _walk(items):
    from launch.actions import GroupAction
    for item in items:
        yield item
        if isinstance(item, GroupAction):
            yield from _walk(item._GroupAction__actions)
        handler = getattr(item, '_RegisterEventHandler__event_handler', None)
        nested = getattr(handler, '_OnActionEventBase__actions_on_event', None)
        if isinstance(nested, (list, tuple)):
            yield from _walk(nested)


def _includes(context, every, name):
    from launch.actions import IncludeLaunchDescription
    return [a for a in every if isinstance(a, IncludeLaunchDescription) and _text(
        context, a.launch_description_source._LaunchDescriptionSource__location).endswith(name)]


def _navigation(context, every):
    return {_text(context, k): _text(context, v)
            for k, v in _includes(context, every, 'navigation.launch.py')[0].launch_arguments}


def _wiring(**overrides):
    from launch.actions import GroupAction
    from launch_ros.actions import Node, SetRemap
    context, actions = _build(**overrides)
    every = list(_walk(actions))
    nodes = [a for a in every if isinstance(a, Node)]
    terrain = [n for n in nodes if n._Node__node_executable == 'terrain_localization']
    remaps = [(_text(context, r._SetRemap__src), _text(context, r._SetRemap__dst))
              for g in every if isinstance(g, GroupAction) for r in g._GroupAction__actions
              if isinstance(r, SetRemap)]
    localization = _includes(context, every, 'global_localization.launch.py')
    amcl = {_text(context, k): _text(context, v) for k, v in localization[0].launch_arguments} if localization else {}
    return context, every, terrain, remaps, amcl


@pytest.mark.integration
@pytest.mark.skipif(not os.path.isfile(_TERRAIN), reason='generated_hills not generated on this host')
def test_generated_terrain_localizes_on_its_surface_in_nav():
    context, every, terrain, remaps, amcl = _wiring(robot_model='unitree_go2', simulator='mujoco', mode='nav',
                                                    map_name='generated_hills')
    assert len(terrain) == 1 and remaps == [('/scan', '/scan_raw')]
    params = _parameters(context, terrain[0])
    assert params['localize'] is True and params['level_scan'] is True
    assert params['terrain_manifest'].split('\n')[0].endswith('generated_hills/manifest.json')
    assert 'FL_foot' in params['robot_description']
    assert amcl['amcl_tf_broadcast'] == 'false'
    assert _navigation(context, every)['local_static_map'] == 'true'


@pytest.mark.integration
@pytest.mark.skipif(not os.path.isfile(_TERRAIN), reason='generated_hills not generated on this host')
def test_gazebo_renames_its_bridged_scan_instead_of_a_scoped_group():
    context, every, terrain, remaps, amcl = _wiring(robot_model='unitree_go2', simulator='gazebo', mode='nav',
                                                    map_name='generated_hills')
    assert len(terrain) == 1 and remaps == []
    assert _parameters(context, terrain[0])['level_scan'] is False
    assert _parameters(context, terrain[0])['beam_pitch_deg'] == 0.4
    gazebo = _includes(context, every, 'gazebo.launch.py')
    assert {_text(context, k): _text(context, v) for k, v in gazebo[0].launch_arguments}['scan_topic'] == '/scan_raw'


@pytest.mark.integration
@pytest.mark.skipif(not os.path.isfile(_TERRAIN), reason='generated_hills not generated on this host')
def test_filter_only_keeps_amcl_and_false_turns_it_off():
    context, _, terrain, remaps, amcl = _wiring(robot_model='unitree_go2', simulator='isaac', mode='nav',
                                                map_name='generated_hills', terrain_localization='filter')
    assert _parameters(context, terrain[0])['localize'] is False and amcl['amcl_tf_broadcast'] == 'true'
    _, _, terrain, remaps, amcl = _wiring(robot_model='unitree_go2', simulator='isaac', mode='nav',
                                          map_name='generated_hills', terrain_localization='false')
    assert terrain == [] and remaps == [] and amcl['amcl_tf_broadcast'] == 'true'


@pytest.mark.integration
def test_flat_maps_are_unchanged():
    context, every, terrain, remaps, amcl = _wiring(robot_model='unitree_go2', simulator='mujoco', mode='nav',
                                                    map_name='nav_obstacle')
    assert terrain == [] and remaps == [] and amcl['amcl_tf_broadcast'] == 'true'
    assert _navigation(context, every)['local_static_map'] == 'false'
