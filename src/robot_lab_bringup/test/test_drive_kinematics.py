"""Wheel targets of the differential and four-wheel Ackermann drive models."""

import math
import os
import sys

import pytest

_HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_HERE, "..", "..", "robot_lab_utils"))

from robot_lab_utils.drive_kinematics import (  # noqa: E402
    AckermannDrive, DiffDrive, drive_from_config, parse_drive_config)

CAR = {
    "type": "ackermann",
    "left_steer_joint": "fl_steer", "right_steer_joint": "fr_steer",
    "steered_left_wheel_joint": "fl_wheel", "steered_right_wheel_joint": "fr_wheel",
    "left_wheel_joint": "rl_wheel", "right_wheel_joint": "rr_wheel",
    "wheel_radius": 0.05, "wheel_separation": 0.28, "wheelbase": 0.32,
    "max_steer": 0.5, "max_steer_rate": 2.0, "max_speed": 1.0, "max_accel": 1.5,
}


def _car(**overrides):
    config = dict(CAR)
    config.update(overrides)
    return AckermannDrive(config)


def _turning_centres(drive, targets):
    """Where each wheel's axis crosses the fixed axle's line (x = 0)."""
    half = drive.track / 2.0
    centres = []
    for joint, y in (("fl_steer", half), ("fr_steer", -half)):
        angle = targets.position[joint]
        # Axis through the wheel (steer_x, y) perpendicular to its heading.
        centres.append(y + drive.steer_x / math.tan(angle))
    return centres


def test_diff_drive_matches_the_bridges_formula():
    drive = drive_from_config({}, "l", "r", 0.033, 0.17)
    assert isinstance(drive, DiffDrive)
    targets = drive.targets(0.2, 1.0)
    assert targets.velocity["l"] == pytest.approx((0.2 - 0.085) / 0.033)
    assert targets.velocity["r"] == pytest.approx((0.2 + 0.085) / 0.033)
    assert targets.position == {}


def test_diff_drive_limits_speed_and_acceleration_and_reset():
    drive = drive_from_config({
        "max_speed": 0.8, "max_accel": 1.5,
        "max_angular_speed": 2.0, "max_angular_accel": 4.0,
    }, "l", "r", 0.06, 0.3)
    first = drive.targets(100.0, 100.0, dt=0.1)
    assert first.twist == pytest.approx((0.15, 0.4))
    for _ in range(20):
        last = drive.targets(100.0, 100.0, dt=0.1)
    assert last.twist == pytest.approx((0.8, 2.0))
    assert drive.body_twist(last.velocity["l"], last.velocity["r"]) == \
        pytest.approx(last.twist)
    decel = drive.targets(0.0, 0.0, dt=0.1)
    assert decel.twist == pytest.approx((0.65, 1.6))
    drive.reset()  # watchdog/reset must zero accumulated commands
    assert drive.targets(0.0, 0.0, dt=0.1).twist == (0.0, 0.0)


def test_diff_drive_rejects_invalid_limit_configuration():
    with pytest.raises(ValueError):
        drive_from_config({"max_speed": -1}, "l", "r")
    with pytest.raises(ValueError):
        drive_from_config({"max_accel": float("nan")}, "l", "r")


def test_straight_line_rolls_every_wheel_at_the_same_rate():
    targets = _car().targets(0.5, 0.0)
    for joint in ("fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel"):
        assert targets.velocity[joint] == pytest.approx(10.0)
    assert targets.position == {"fl_steer": 0.0, "fr_steer": 0.0}


@pytest.mark.parametrize("vx, wz", [(0.5, 0.4), (0.5, -0.4), (-0.3, 0.3), (0.4, -0.5)])
def test_ackermann_wheels_share_the_commanded_turning_centre(vx, wz):
    drive = _car()
    targets = drive.targets(vx, wz)
    radius = vx / wz
    for centre in _turning_centres(drive, targets):
        assert centre == pytest.approx(radius, rel=1e-9)
    assert targets.twist == pytest.approx((vx, wz))


def test_inner_front_wheel_steers_more_and_outer_wheels_roll_faster():
    targets = _car().targets(0.5, 0.5)  # left turn, R = 1 m
    assert targets.position["fl_steer"] > targets.position["fr_steer"] > 0
    assert targets.velocity["rr_wheel"] > targets.velocity["rl_wheel"]
    assert targets.velocity["fr_wheel"] > targets.velocity["fl_wheel"]
    # The steered wheels travel farther than the fixed ones on the same side.
    assert targets.velocity["fl_wheel"] > targets.velocity["rl_wheel"]


def test_rear_steering_turns_its_wheels_the_other_way():
    front = _car().targets(0.5, 0.5)
    rear = _car(steer_axle="rear").targets(0.5, 0.5)
    assert rear.position["fl_steer"] < 0 and rear.position["fr_steer"] < 0
    assert rear.twist == pytest.approx(front.twist)
    drive = _car(steer_axle="rear")
    for centre in _turning_centres(drive, rear):
        assert centre == pytest.approx(1.0)


def test_anti_ackermann_gives_the_outer_wheel_the_larger_angle():
    ackermann = _car().targets(0.5, 0.5).position
    anti = _car(steering_geometry="anti_ackermann").targets(0.5, 0.5).position
    assert anti["fl_steer"] == pytest.approx(ackermann["fr_steer"])
    assert anti["fr_steer"] == pytest.approx(ackermann["fl_steer"])
    assert anti["fr_steer"] > anti["fl_steer"]


def test_parallel_steering_sets_both_wheels_alike():
    targets = _car(steering_geometry="parallel").targets(0.5, 0.5)
    assert targets.position["fl_steer"] == pytest.approx(targets.position["fr_steer"])
    assert targets.position["fl_steer"] == pytest.approx(math.atan(0.32 * 1.0))


def test_curvature_is_clamped_to_full_lock():
    drive = _car()
    targets = drive.targets(0.2, 5.0)
    assert targets.twist[1] == pytest.approx(0.2 * drive.max_curvature)
    assert max(abs(a) for a in targets.position.values()) <= math.pi / 2
    assert drive.min_turning_radius == pytest.approx(0.32 / math.tan(0.5))


def test_no_turning_on_the_spot():
    drive = _car()
    drive.targets(0.5, 0.5)
    held = drive.targets(0.0, 1.0)
    assert all(rate == 0.0 for rate in held.velocity.values())
    assert held.position["fl_steer"] > 0  # the wheels stay where they were
    assert held.twist == (0.0, 0.0)


def test_rate_and_acceleration_limits_slew_toward_the_command():
    drive = _car()
    first = drive.targets(1.0, 1.0, dt=0.1)
    assert first.twist[0] == pytest.approx(0.15)  # 1.5 m/s^2 for 0.1 s
    centre = math.atan(0.32 * 1.0)
    for _ in range(50):
        last = drive.targets(1.0, 1.0, dt=0.1)
    assert last.twist == pytest.approx((1.0, 1.0))
    assert abs(math.atan(drive.steer_x * drive.curvature()) - centre) < 1e-9


def test_reverse_travel_keeps_the_geometry():
    drive = _car()
    targets = drive.targets(-0.4, 0.4)
    assert all(rate < 0 for rate in targets.velocity.values())
    assert targets.position["fl_steer"] < 0  # backing up while turning left
    assert targets.twist == pytest.approx((-0.4, 0.4))


def test_fixed_axle_odometry_inverts_the_targets():
    drive = _car()
    targets = drive.targets(0.4, 0.3)
    twist = drive.body_twist(targets.velocity["rl_wheel"], targets.velocity["rr_wheel"])
    assert twist == pytest.approx((0.4, 0.3))


def test_bad_configuration_is_refused():
    with pytest.raises(ValueError):
        _car(steer_axle="middle")
    with pytest.raises(ValueError):
        _car(steering_geometry="reverse")
    with pytest.raises(ValueError):
        drive_from_config({"type": "omnidirectional"})   # not a real alias
    assert parse_drive_config("") == {}
    assert parse_drive_config('{"type": "ackermann"}') == {"type": "ackermann"}


# --------------------------------------------------------------------------
# Four-wheel steering and mecanum bases
# --------------------------------------------------------------------------

FOUR_WHEEL = {
    "wheel_radius": 0.05, "wheel_separation": 0.32, "wheelbase": 0.32,
    "max_steer": math.pi / 2, "max_steer_rate": 2.5, "max_speed": 2.0,
    "max_accel": 1.5,
    "front_left_steer_joint": "fl_s", "front_right_steer_joint": "fr_s",
    "rear_left_steer_joint": "rl_s", "rear_right_steer_joint": "rr_s",
    "front_left_wheel_joint": "fl_w", "front_right_wheel_joint": "fr_w",
    "rear_left_wheel_joint": "rl_w", "rear_right_wheel_joint": "rr_w",
}


def _4ws(mode=None, **overrides):
    config = dict(FOUR_WHEEL, type="four_wheel_steer")
    if mode:
        config["steering_mode"] = mode
    config.update(overrides)
    return drive_from_config(config)


def _mecanum(**overrides):
    return drive_from_config(dict(FOUR_WHEEL, type="mecanum", **overrides))


@pytest.mark.parametrize("mode", ["ackermann", "in_phase", "crab", "pivot"])
def test_every_four_wheel_steering_mode_turns_on_the_spot(mode):
    """The point of four-wheel steering over a car: wz with no vx must work.

    A car cannot do this at all (test_no_turning_on_the_spot), so each mode
    has to realise a pure yaw some other way.
    """
    targets = _4ws(mode).targets(0.0, 1.0)
    assert targets.twist[0] == 0.0, "a zero-turn must not translate"
    assert any(abs(rate) > 1e-6 for rate in targets.velocity.values())
    # Every pattern uses rolling tangents for yaw, including pivot.
    assert len(set(round(a, 6) for a in targets.position.values())) > 1


def test_four_wheel_steering_zero_turns_do_not_translate():
    for mode in ("ackermann", "in_phase", "crab", "pivot"):
        drive = _4ws(mode)
        targets = drive.targets(0.0, 1.0)
        rates = [targets.velocity.get(j, 0.0) for j in drive.wheel_joints]
        vx, wz = drive.body_twist(rates)
        assert vx == pytest.approx(0.0, abs=1e-9), mode
        assert abs(wz) > 1e-6, mode


@pytest.mark.parametrize("mode", ["ackermann", "in_phase", "crab", "pivot"])
def test_four_wheel_odometry_uses_measured_steering_angles(mode):
    drive = _4ws(mode)
    for speed, yaw in ((0.0, 1.0), (0.4, 0.3), (0.4, 0.0)):
        targets = drive.targets(speed, yaw)
        twist = drive.measured_twist(
            [targets.velocity[j] for j in drive.wheel_joints], targets.position)
        assert twist[0] == pytest.approx(speed, abs=0.01)
        expected_yaw = 0.0 if speed and mode in ("crab", "in_phase") else yaw
        assert twist[2] == pytest.approx(expected_yaw, abs=0.01)
        expected_lateral = yaw * drive.wheelbase / 2 if speed and mode == "in_phase" else 0.0
        assert twist[1] == pytest.approx(expected_lateral, abs=1e-9)


def test_four_wheel_pivot_is_stationary_without_a_command():
    drive = _4ws("pivot")
    still = drive.targets(0.0, 0.0)
    assert all(rate == 0.0 for rate in still.velocity.values())
    forward = drive.targets(0.4, 0.0)
    assert all(rate > 0.0 for rate in forward.velocity.values())
    reverse = drive.targets(-0.4, 0.0)
    assert all(rate < 0.0 for rate in reverse.velocity.values())
    assert drive.targets(0.0, -1.0).velocity["fl_w"] > 0.0


def test_four_wheel_pure_yaw_respects_steer_limits_and_turn_direction():
    drive = _4ws("ackermann")
    for yaw in (-1.0, 1.0):
        targets = drive.targets(0.0, yaw)
        assert all(abs(angle) <= drive.max_steer
                   for angle in targets.position.values())
        rates = [targets.velocity[joint] for joint in drive.wheel_joints]
        vx, wz = drive.body_twist(rates)
        assert vx == pytest.approx(0.0, abs=1e-9)
        assert wz * yaw > 0.0


def test_four_wheel_steering_axle_phases_differ_between_the_two_patterns():
    """ackermann steers the axles oppositely; in_phase steers them alike."""
    ackermann = _4ws("ackermann").targets(1.0, 0.5).position
    in_phase = _4ws("in_phase").targets(1.0, 0.5).position
    assert ackermann["fl_s"] == pytest.approx(-ackermann["rl_s"])
    assert in_phase["fl_s"] == pytest.approx(in_phase["rl_s"])
    assert in_phase["fl_s"] == pytest.approx(in_phase["fr_s"])


def test_four_wheel_steering_crab_holds_all_four_wheels_parallel():
    targets = _4ws("crab").targets(1.0, 0.5)
    angles = set(round(a, 9) for a in targets.position.values())
    assert len(angles) == 1, "crab steering points every wheel the same way"


def test_four_wheel_steering_rejects_an_unknown_pattern():
    with pytest.raises(ValueError):
        _4ws("diagonal")


def test_mecanum_forward_and_strafe_use_different_wheel_patterns():
    """The whole point of rollers: lateral motion independent of forward.

    Solving each wheel independently from the twist - the obvious wrong
    implementation - produces the *same* pattern for both, and the base can
    then only ever drive in a straight line.
    """
    drive = _mecanum()
    forward = drive.targets(1.0, 0.0).velocity
    strafe = drive.targets(0.0, 0.0, vy=1.0).velocity
    assert forward != strafe
    # Forward is symmetric; strafe is antisymmetric across the base.
    assert forward["fl_w"] == pytest.approx(forward["fr_w"])
    assert strafe["fl_w"] == pytest.approx(-strafe["fr_w"])
    # Strafe right is the mirror of strafe left.
    left = drive.targets(0.0, 0.0, vy=-1.0).velocity
    assert all(left[j] == pytest.approx(-strafe[j]) for j in strafe)


def test_mecanum_pivots_without_translating():
    drive = _mecanum()
    targets = drive.targets(0.0, 1.0)
    assert sum(targets.velocity.values()) == pytest.approx(0.0, abs=1e-9)
    assert any(abs(rate) > 1e-6 for rate in targets.velocity.values())
    assert targets.velocity["fl_w"] == pytest.approx(targets.velocity["rl_w"])
    assert targets.velocity["fr_w"] == pytest.approx(targets.velocity["rr_w"])
    assert targets.velocity["fl_w"] == pytest.approx(-targets.velocity["fr_w"])
    assert drive.body_twist([targets.velocity[j] for j in drive.wheel_joints]) \
        == pytest.approx((0.0, 0.0, 1.0))


def test_mecanum_strafe_realises_the_commanded_lateral_speed():
    """Four independent roller-wheel rates reconstruct lateral travel."""
    drive = _mecanum()
    rates = [drive.targets(0.0, 0.0, vy=0.5).velocity[j]
             for j in drive.wheel_joints]
    vx, vy, wz = drive.body_twist(rates)
    assert vx == pytest.approx(0.0, abs=1e-9)
    assert vy == pytest.approx(0.5)
    assert wz == pytest.approx(0.0, abs=1e-9)


def test_mecanum_rejects_unmodelled_roller_angle():
    with pytest.raises(ValueError, match="45-degree"):
        _mecanum(roller_angle=0.5)


def test_mecanum_and_four_wheel_steering_come_from_the_drive_block():
    assert _4ws().kind == "four_wheel_steer"
    assert _mecanum().kind == "mecanum"
    # The documented aliases resolve to the same models.
    assert drive_from_config(dict(FOUR_WHEEL, type="4ws")).kind == "four_wheel_steer"
    assert drive_from_config(dict(FOUR_WHEEL, type="roller")).kind == "mecanum"
    for drive in (_4ws(), _mecanum()):
        assert len(drive.wheel_joints) == 4
    # Only the four-wheel-steered base has steering joints; mecanum rollers
    # are fixed to the hub, so the distinction has to survive the factory.
    assert len(_4ws().steer_joints) == 4
    assert tuple(_mecanum().steer_joints) == ()


def test_crab_honours_a_lateral_command_and_ackermann_does_not():
    crab = _4ws("crab")
    for lateral in (-0.3, 0.3):
        targets = crab.targets(0.0, 0.0, vy=lateral)
        assert all(abs(angle) == pytest.approx(math.pi / 2)
                   for angle in targets.position.values())
        measured = crab.measured_twist(
            [targets.velocity[j] for j in crab.wheel_joints], targets.position)
        assert measured == pytest.approx((0.0, lateral, 0.0), abs=1e-9)
    ackermann = _4ws("ackermann")
    lateral_only = ackermann.targets(0.0, 0.0, vy=0.3)
    assert all(rate == 0.0 for rate in lateral_only.velocity.values())


def test_reversing_a_sideways_crab_command_keeps_the_wheel_angle():
    """+90 deg rolling backwards equals -90 deg forwards: no 180 deg re-steer."""
    crab = _4ws("crab")
    for _ in range(100):   # settle at full left lock, moving left
        left = crab.targets(0.0, 0.0, dt=0.02, vy=0.3)
    assert all(angle == pytest.approx(math.pi / 2) for angle in left.position.values())
    for _ in range(40):   # decelerate through zero and drive right
        right = crab.targets(0.0, 0.0, dt=0.02, vy=-0.3)
        # The wheels never leave +90 deg (no stop to re-steer through 180 deg).
        assert all(angle == pytest.approx(math.pi / 2) for angle in right.position.values())
    assert all(rate < 0.0 for rate in right.velocity.values())
    measured = crab.measured_twist([right.velocity[j] for j in crab.wheel_joints], right.position)
    assert measured[1] < 0.0


def test_crab_lateral_command_is_clamped_to_the_steering_limit():
    """An unreachable lateral direction must not cause diagonal motion."""
    crab = drive_from_config({"type": "four_wheel_steer", "steering_mode": "crab",
                              "wheelbase": 0.32, "wheel_separation": 0.32,
                              "wheel_radius": 0.05, "max_steer": 0.5,
                              "front_left_steer_joint": "fl", "front_right_steer_joint": "fr",
                              "rear_left_steer_joint": "rl", "rear_right_steer_joint": "rr",
                              "front_left_wheel_joint": "flw", "front_right_wheel_joint": "frw",
                              "rear_left_wheel_joint": "rlw", "rear_right_wheel_joint": "rrw"})
    targets = crab.targets(0.0, 0.0, dt=1.0, vy=0.3)
    assert all(abs(a) <= 0.5 + 1e-9 for a in targets.position.values())
    assert all(a == pytest.approx(0.5, abs=1e-9) for a in targets.position.values())
    assert all(rate == 0.0 for rate in targets.velocity.values())


def test_in_phase_slides_sideways_without_opposing_axles():
    drive = drive_from_config({"type": "four_wheel_steer", "steering_mode": "in_phase",
                               "wheelbase": 0.32, "wheel_separation": 0.32,
                               "wheel_radius": 0.05, "max_steer": 0.785,
                               "front_left_steer_joint": "fl", "front_right_steer_joint": "fr",
                               "rear_left_steer_joint": "rl", "rear_right_steer_joint": "rr",
                               "front_left_wheel_joint": "flw", "front_right_wheel_joint": "frw",
                               "rear_left_wheel_joint": "rlw", "rear_right_wheel_joint": "rrw"})
    targets = drive.targets(0.0, 0.0, dt=1.0, vy=0.2)
    front = targets.position["fl"]
    rear = targets.position["rl"]
    assert front == pytest.approx(rear, abs=1e-6), \
        "in_phase keeps both axles the same way when sliding sideways"
    assert front != pytest.approx(0.0, abs=1e-6), "a lateral command must steer"


@pytest.mark.parametrize("mode,vx,vy,wz", [
    ("ackermann", 0.4, 0.0, 0.5), ("ackermann", -0.3, 0.0, 0.3),
    ("pivot", 0.0, 0.0, 1.0), ("pivot", 0.0, 0.0, -1.0),
    ("pivot", 0.4, 0.0, 0.5), ("crab", 0.0, 0.3, 0.0),
    ("crab", -0.2, 0.3, 0.0), ("in_phase", 0.0, -0.3, 0.0),
])
def test_four_wheel_contact_velocities_satisfy_rigid_body_motion(mode, vx, vy, wz):
    """Independent contact oracle: spinning wheel vectors must match v + w x r.

    Checking only a target/odometry round trip would allow both solvers to
    share the same incorrect slip model, as straight-wheel pivot once did.
    """
    drive = _4ws(mode)
    targets = drive.targets(vx, wz, vy=vy)
    contacts = (("fl_w", "fl_s", 0.16, 0.16),
                ("fr_w", "fr_s", 0.16, -0.16),
                ("rl_w", "rl_s", -0.16, 0.16),
                ("rr_w", "rr_s", -0.16, -0.16))
    for wheel, steer, x, y in contacts:
        speed = targets.velocity[wheel] * 0.05
        angle = targets.position[steer]
        assert speed * math.cos(angle) == pytest.approx(vx - wz * y, abs=1e-9)
        assert speed * math.sin(angle) == pytest.approx(vy + wz * x, abs=1e-9)


def test_four_wheel_inner_outer_angles_are_different_and_axles_opposite():
    angles = _4ws().targets(0.4, 0.5).position
    assert angles["fl_s"] > angles["fr_s"] > 0.0
    assert angles["fl_s"] == pytest.approx(-angles["rl_s"])
    assert angles["fr_s"] == pytest.approx(-angles["rr_s"])


def test_four_wheel_waits_for_steering_before_pure_lateral_motion():
    drive = _4ws("crab")
    first = drive.targets(0.0, 0.0, vy=0.3, dt=0.02)
    assert all(abs(a) <= 0.05 for a in first.position.values())
    assert all(rate == 0.0 for rate in first.velocity.values())
    for _ in range(40):
        targets = drive.targets(0.0, 0.0, vy=0.3, dt=0.02)
    assert any(abs(rate) > 1 for rate in targets.velocity.values())
    angles = dict(targets.position)
    drive.reset()
    stopped = drive.targets(0.0, 0.0, dt=0.02)
    assert stopped.position == angles
    assert all(rate == 0.0 for rate in stopped.velocity.values())


def test_four_wheel_nonfinite_commands_and_odometry_stop():
    drive = _4ws("crab")
    targets = drive.targets(float("nan"), float("inf"), vy=float("nan"))
    assert all(rate == 0.0 for rate in targets.velocity.values())
    assert drive.measured_twist([float("nan")] * 4, {}) == (0.0, 0.0, 0.0)


# --------------------------------------------------------------------------
# Swerve steering and twin-wheel corners (PR2 casters)
# --------------------------------------------------------------------------

TWINS = dict(front_left_twin_wheel_joint="fl_t", front_right_twin_wheel_joint="fr_t",
             rear_left_twin_wheel_joint="rl_t", rear_right_twin_wheel_joint="rr_t",
             twin_wheel_offset=0.04, max_steer=math.pi)
CORNERS = (("fl", 0.16, 0.16), ("fr", 0.16, -0.16), ("rl", -0.16, 0.16), ("rr", -0.16, -0.16))


def _run(drive, vx, wz, vy, steps, dt=0.02):
    """Step the drive and check every wheel against rigid-body motion.

    The oracle moves each wheel's own contact point, 0.04 m beside the
    steering axis, with the reported twist and the finite-difference steering rate.
    """
    before = dict(drive._angles)
    for _ in range(steps):
        targets = drive.targets(vx, wz, dt=dt, vy=vy)
        body, turn = targets.twist[0], targets.twist[1]
        for corner, x, y in CORNERS:
            angle = targets.position[corner + "_s"]
            rate = (angle - before[corner + "_s"]) / dt
            for name, side in (("_w", 0.04), ("_t", -0.04)):
                px, py = x - side * math.sin(angle), y + side * math.cos(angle)
                u = body - turn * py - rate * side * math.cos(angle)
                v = targets.lateral + turn * px - rate * side * math.sin(angle)
                rolling = u * math.cos(angle) + v * math.sin(angle)
                assert targets.velocity[corner + name] * 0.05 == pytest.approx(rolling, abs=1e-9)
                # The aligned gate allows 0.05 rad of side slip.
                assert abs(-u * math.sin(angle) + v * math.cos(angle)) <= 0.05 * (math.hypot(u, v) + 1e-9)
        before = dict(targets.position)
    return targets


@pytest.mark.parametrize("vx,vy,wz", [(0.3, 0.0, 0.0), (0.0, 0.3, 0.0), (0.0, 0.0, 0.6), (0.2, -0.1, 0.4),
                                      (-0.2, 0.2, -0.5)])
def test_swerve_translates_and_turns_at_once(vx, vy, wz):
    drive = _4ws("swerve", **TWINS)
    targets = _run(drive, vx, wz, vy, 200)
    assert targets.twist == pytest.approx((vx, wz)) and targets.lateral == pytest.approx(vy)
    assert len(targets.velocity) == 8
    rates = [targets.velocity[joint] for joint in drive.wheel_joints]
    assert drive.measured_twist(rates, targets.position) == pytest.approx((vx, vy, wz))


def test_swerve_keeps_moving_through_a_change_of_direction():
    drive = _4ws("swerve", **TWINS)
    _run(drive, 0.3, 0.0, 0.0, 100)
    # A reversal keeps the steering angles and rolls backwards.
    angles = dict(drive._angles)
    targets = _run(drive, -0.3, 0.0, 0.0, 100)
    assert targets.position == pytest.approx(angles) and targets.twist[0] == pytest.approx(-0.3)
    # Past 90 degrees no wheel flips by 180: a slow sweep of the travel
    # direction through 100 degrees never stops the wheels.
    _run(drive, 0.3, 0.0, 0.0, 100)
    for degrees in range(0, 101):
        direction = math.radians(degrees)
        targets = _run(drive, 0.3 * math.cos(direction), 0.0, 0.3 * math.sin(direction), 2)
        assert math.hypot(targets.twist[0], targets.lateral) > 0.25
    assert targets.position["fl_s"] == pytest.approx(math.radians(100), abs=0.05)


def test_twin_wheels_turn_a_standing_corner_without_scrubbing():
    drive = _4ws("swerve", **TWINS)
    targets = drive.targets(0.0, 0.0, dt=0.02, vy=0.3)
    assert targets.twist == (0.0, 0.0) and targets.lateral == 0.0
    for corner, _, _ in CORNERS:
        assert abs(targets.velocity[corner + "_w"]) == pytest.approx(0.04 * 2.5 / 0.05)
        assert targets.velocity[corner + "_t"] == pytest.approx(-targets.velocity[corner + "_w"])
    stopped = drive.targets(0.0, 0.0, dt=0.02)
    assert all(rate == 0.0 for rate in stopped.velocity.values())


def test_a_caster_rolling_backwards_does_not_swing_round_for_a_small_correction():
    def largest_step(max_steer):
        drive = _4ws("swerve", **dict(TWINS, max_steer=max_steer))
        # Turn through sideways to backwards: straight ahead now lies at 180 degrees.
        for degrees in range(0, 181, 2):
            direction = math.radians(degrees)
            _run(drive, 0.3 * math.cos(direction), 0.0, 0.3 * math.sin(direction), 5)
        before = dict(drive._angles)
        assert abs(before["fl_s"]) == pytest.approx(math.pi, abs=0.05)
        for wz in (0.03, -0.03):
            _run(drive, 0.25, wz, 0.0, 200)
        return max(abs(drive._angles[joint] - before[joint]) for joint in before)
    assert largest_step(math.pi) > 3.0
    assert largest_step(1.5 * math.pi) < 0.1


@pytest.mark.parametrize("slowdown", [1.0, 0.4])
def test_wheels_wait_for_the_measured_steering(slowdown):
    drive = _4ws("swerve", **TWINS)
    measured = {corner + "_s": 0.0 for corner, _, _ in CORNERS}
    waited = 0
    for _ in range(400):
        targets = drive.targets(0.0, 0.0, dt=0.02, vy=0.3, measured_steer=measured)
        for joint, angle in measured.items():
            corner = joint[:2]
            # The corner turns only as fast as its pair of wheels rolls it round.
            rate = (targets.velocity[corner + "_t"] - targets.velocity[corner + "_w"]) * 0.05 / 0.08
            measured[joint] = angle + rate * 0.02 * slowdown
        if targets.lateral == 0.0:
            waited += 1
            assert all(targets.velocity[c + "_t"] == pytest.approx(-targets.velocity[c + "_w"])
                       for c, _, _ in CORNERS)
    assert waited > 0.02 and targets.lateral == pytest.approx(0.3)
    assert [abs(angle) for angle in measured.values()] == pytest.approx([math.pi / 2] * 4, abs=0.02)
    # At rest a remaining lag does not roll the wheels.
    measured["fl_s"] += 0.05
    for _ in range(200):
        stopped = drive.targets(0.0, 0.0, dt=0.02, measured_steer=measured)
    assert all(rate == 0.0 for rate in stopped.velocity.values())


def test_a_moving_base_tolerates_a_steering_lag_that_would_hold_a_standing_one():
    drive = _4ws("swerve", **TWINS)
    lagging = {corner + "_s": 0.2 for corner, _, _ in CORNERS}
    assert drive.targets(0.3, 0.0, dt=0.02, measured_steer=lagging).twist == (0.0, 0.0)
    exact = {joint: 0.0 for joint in lagging}
    for _ in range(100):
        drive.targets(0.3, 0.0, dt=0.02, measured_steer=exact)
    assert drive.targets(0.3, 0.0, dt=0.02, measured_steer=lagging).twist[0] == pytest.approx(0.3)
    assert drive.targets(0.3, 0.0, dt=0.02, measured_steer={j: 0.5 for j in exact}).twist == (0.0, 0.0)


def test_twin_wheels_and_wide_steering_are_checked():
    with pytest.raises(ValueError, match="max_steer"):
        _4ws("swerve", **dict(TWINS, max_steer=1.6 * math.pi))
    with pytest.raises(ValueError, match="Twin wheels"):
        _4ws("swerve", front_left_twin_wheel_joint="fl_t", twin_wheel_offset=0.04)
    with pytest.raises(ValueError, match="Twin wheels"):
        _4ws("swerve", **dict(TWINS, twin_wheel_offset=0.0))
    with pytest.raises(ValueError, match="max_steer"):
        _4ws("crab", max_steer=math.pi)
