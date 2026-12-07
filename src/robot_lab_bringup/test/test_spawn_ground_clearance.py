"""Spawn clearance on raised ground (V9 terrain walking, 2026-12-07).

Every backend lifted a robot clear of z=0 only, so on a generated terrain's
0.95 m spawn pad a trunk-rooted quadruped started with its feet inside the
hill and flipped before it walked.
"""
import importlib.util
import sys
from pathlib import Path

import pytest

_LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'simulated_robot.launch.py'


def _launch_module(monkeypatch, lowest):
    spec = importlib.util.spec_from_file_location('robot_lab_simulated_robot_launch_ground', _LAUNCH)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    import robot_lab_utils.urdf_extent as extent
    monkeypatch.setattr(module, '_xacro_urdf', lambda path: '<robot name="r"/>')
    monkeypatch.setattr(extent, 'lowest_collision_z', lambda urdf, resolver: lowest)
    return module


def test_legs_below_the_root_are_cleared_above_raised_ground(monkeypatch):
    launch = _launch_module(monkeypatch, lowest=-.4)
    assert launch._clear_spawn_height('a1.xacro', 1.049, ground_z=.949) == pytest.approx(1.351)


def test_a_robot_rooted_at_its_footprint_keeps_its_configured_height(monkeypatch):
    launch = _launch_module(monkeypatch, lowest=0.)
    assert launch._clear_spawn_height('bumperbot.xacro', 1.049, ground_z=.949) == 1.049


def test_flat_ground_behaves_as_before(monkeypatch):
    launch = _launch_module(monkeypatch, lowest=-.4)
    assert launch._clear_spawn_height('a1.xacro', .1) == pytest.approx(.402)
