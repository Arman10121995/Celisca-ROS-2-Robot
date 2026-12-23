"""Declared Isaac joint armature for URDF articulations (isaac_joint_armature, 2026-12-21)."""
import math

import pytest


def test_isaac_joint_armature_names_configured_joints_only():
    pytest.importorskip('rclpy')
    from robot_lab_isaac.isaac_spawner import _isaac_joint_armature

    joints = {'FFJ2': dict(mode='position'), 'hand_lift': dict(mode='position')}
    assert _isaac_joint_armature(dict(joints=joints)) == {}
    assert _isaac_joint_armature(dict(joints=joints, isaac_joint_armature={'FFJ2': 2e-4})) == {'FFJ2': 2e-4}
    for value in ({'absent': 2e-4}, {'FFJ2': -1e-4}, {'FFJ2': math.nan}, {'FFJ2': True}, {'FFJ2': .1}, [2e-4]):
        with pytest.raises(ValueError, match='armature'):
            _isaac_joint_armature(dict(joints=joints, isaac_joint_armature=value))


def test_isaac_joint_armature_accepts_coupled_followers():
    pytest.importorskip('rclpy')
    from robot_lab_isaac.isaac_spawner import _isaac_joint_armature

    config = dict(joints={'left_knuckle': dict(mode='position')},
                  couplings={'right_knuckle': dict(joint='left_knuckle', multiplier=-1., offset=0.)},
                  isaac_joint_armature={'left_knuckle': .005, 'right_knuckle': .005})
    assert _isaac_joint_armature(config) == {'left_knuckle': .005, 'right_knuckle': .005}
