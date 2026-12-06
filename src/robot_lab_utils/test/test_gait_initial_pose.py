"""V7: AMCL starts at the odometry origin composed with the robot's travel since spawn."""
import math

import pytest

from robot_lab_utils.gait_initial_pose import compose


def test_a_backward_creep_moves_the_initial_pose_back_along_the_origin_heading():
    # lab_snake on 2026-12-06: map -> odom (0.1155, -0.0033, 0.293), odometry at (-0.103, 0, 0).
    x, y, yaw = compose((0.1155, -0.0033, 0.293), (-0.103, 0., 0.))
    assert (x, y) == pytest.approx((0.1155 - 0.103*math.cos(0.293), -0.0033 - 0.103*math.sin(0.293)))
    assert yaw == pytest.approx(0.293)


def test_heading_wraps():
    assert compose((0., 0., 3.), (1., 0., 0.5))[2] == pytest.approx(3.5 - 2*math.pi)
    assert compose((1., 2., 0.), (0., 0., 0.)) == pytest.approx((1., 2., 0.))
