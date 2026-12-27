"""V7: AMCL starts at the configured start pose composed with the robot's travel since the node first saw it."""
import math

import pytest

from robot_lab_utils.gait_initial_pose import compose, relative_motion
from robot_lab_utils.map_archive import start_in_map


def test_a_backward_creep_moves_the_initial_pose_back_along_the_origin_heading():
    # lab_snake on 2026-12-06: map -> odom (0.1155, -0.0033, 0.293), odometry at (-0.103, 0, 0).
    x, y, yaw = compose((0.1155, -0.0033, 0.293), (-0.103, 0., 0.))
    assert (x, y) == pytest.approx((0.1155 - 0.103*math.cos(0.293), -0.0033 - 0.103*math.sin(0.293)))
    assert yaw == pytest.approx(0.293)


def test_heading_wraps():
    assert compose((0., 0., 3.), (1., 0., 0.5))[2] == pytest.approx(3.5 - 2*math.pi)
    assert compose((1., 2., 0.), (0., 0., 0.)) == pytest.approx((1., 2., 0.))


def test_an_odometry_frame_rotated_at_the_start_adds_no_turn():
    # Gazebo hexapod 2026-12-08: odom -> base starts at -90 deg; composing the start pose with it turned AMCL 90 deg.
    start = (-.5, -.5, 0.)
    assert compose(start, relative_motion((0., 0., -math.pi / 2), (0., 0., -math.pi / 2))) == pytest.approx(start)
    # 0.1 m along the robot's own heading in that rotated odometry frame is 0.1 m along the start heading.
    moved = compose(start, relative_motion((0., 0., -math.pi / 2), (0., -.1, -math.pi / 2)))
    assert moved == pytest.approx((-.4, -.5, 0.))


def test_relative_motion_inverts_compose():
    first, motion = (1., 2., .7), (.3, -.2, .4)
    assert relative_motion(first, compose(first, motion)) == pytest.approx(motion)


def test_a_saved_map_records_the_start_heading_and_not_only_the_odometry_origin():
    # Where odometry starts at heading 0 the record is map -> odom, as before.
    assert start_in_map((-.010, .011, -.0035), 0.) == pytest.approx([-.010, .011, -.0035])
    # Gazebo hexapod 2026-12-27: the robot starts at -90 deg in the odometry frame, so also in the map.
    assert start_in_map((.0105, -.010, -.0035), -math.pi / 2) == pytest.approx([.0105, -.010, -.0035 - math.pi / 2])


def test_the_saved_start_registers_a_turned_map_to_the_world():
    # As gait_simulator.launch.py: a point 0.5 m ahead of the start in the world is 0.5 m ahead of it in the map.
    start, spawn = start_in_map((.01, -.01, 0.), -math.pi / 2), (-1.5, 0., 0.)
    ahead = compose(start, relative_motion(spawn, (-1., 0., 0.)))
    assert ahead == pytest.approx((.01, -.51, -math.pi / 2))
