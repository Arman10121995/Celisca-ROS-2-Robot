"""Modes a robot profile can run, per simulator (robot_lab_utils.mode_capability).

The rules follow what was measured live on 2026-09-23: Bumperbot and Labbot
reach Nav2 goals in all four backends; every legged and humanoid profile
localizes where it stands in PyBullet and MuJoCo (the bridges cast its scan
and hold its joints), not in Isaac, whose hold does not keep them upright;
none of them walks on /cmd_vel, so none can map by moving or navigate.
Since 2026-10-12 a profile with a provisioned learned policy
(``legged_policy``) also localizes in Isaac, where the policy's PD drives
hold the stance (experimental; walking validation per backend pending).
Since 2026-10-13 such a profile maps and navigates where its policy runs
(MuJoCo, Isaac, since 2027-01-01 PyBullet, and Gazebo for descriptions with
ros2_control): the policy
walks on /cmd_vel and leg kinematic odometry replaces wheel odometry.  The
wheel-legged Go2W does not offer it (its wheeled feet break the stance
assumption of leg odometry).
"""
import os
import sys

import pytest
import yaml

_SRC = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(_SRC, "robot_lab_utils"))

from robot_lab_utils.mode_capability import missing_features  # noqa: E402

PROFILES = yaml.safe_load(open(os.path.join(
    _SRC, "robot_lab_robots", "config", "robots.yaml")))["robots"]
SIMULATORS = ("gazebo", "pybullet", "mujoco", "isaac")


def runnable(robot, simulator):
    profile = PROFILES[robot]
    return {mode for mode in profile.get("supported_modes", [])
            if not missing_features(profile, mode, simulator)}


@pytest.mark.parametrize("robot", ["bumperbot", "labbot"])
@pytest.mark.parametrize("simulator", SIMULATORS)
def test_wheeled_bases_run_every_mode_everywhere(robot, simulator):
    assert runnable(robot, simulator) == {"display", "loc", "slam", "3d_slam", "nav"}


@pytest.mark.parametrize("robot", [r for r in PROFILES
                                   if r.startswith(("unitree_", "berkeley_humanoid_lite"))])
def test_legged_and_humanoid_robots_localize_where_the_bridges_hold_them(robot):
    features = PROFILES[robot].get("features", [])
    policy = "legged_policy" in features
    walking = {"slam", "nav"} & set(PROFILES[robot].get("supported_modes", []))
    assert not walking or policy, "only a robot with a walking policy maps or navigates"
    for simulator in ("pybullet", "mujoco"):
        assert runnable(robot, simulator) == {"display", "loc"} | (walking if policy else set())
    assert runnable(robot, "isaac") == ({"display", "loc"} | walking if policy else {"display"})
    # Gazebo: the description's LiDAR and a ros2_control block for the
    # policy's effort PD controller (Go2 only so far).
    gazebo_policy = policy and {"ros2_control", "lidar_2d"} <= set(features)
    assert runnable(robot, "gazebo") == ({"display", "loc"} | walking if gazebo_policy else {"display"})


def test_walking_robots_map_and_navigate():
    for robot in ("unitree_go2", "unitree_a1", "unitree_b2", "unitree_g1_29dof"):
        assert {"slam", "nav"} <= runnable(robot, "mujoco") & runnable(robot, "pybullet")
    assert {"slam", "nav"} <= runnable("unitree_go2", "gazebo")
    assert not {"slam", "nav"} & runnable("unitree_go2w", "mujoco")


def test_provisioned_policies_are_the_profiles_marked_legged_policy():
    sys.path.insert(0, os.path.join(_SRC, "robot_lab_adapter"))
    try:
        from robot_lab_adapter.legged_policy import POLICY_PROFILES
    except ImportError as exc:  # pragma: no cover - numpy/onnx missing
        pytest.skip(str(exc))
    marked = {name for name, profile in PROFILES.items()
              if "legged_policy" in profile.get("features", [])}
    assert marked == set(POLICY_PROFILES.values())


def test_the_quadrotor_does_not_claim_flight():
    for simulator in SIMULATORS:
        assert not {"slam", "3d_slam", "nav"} & runnable("quadrotor_sitl", simulator)


def test_real_px4_flight_is_gazebo_only_and_does_not_claim_ground_navigation():
    assert runnable('px4_x500', 'gazebo') == {'display', 'flight'}
    for simulator in ('mujoco', 'pybullet', 'isaac'):
        assert runnable('px4_x500', simulator) == set()
    assert missing_features(PROFILES['bumperbot'], 'flight', 'gazebo') == ['flight_controller']


def test_sim_modes_requirements_are_added():
    profile = {"features": ["lidar_2d", "stands", "velocity_base"]}
    assert missing_features(profile, "3d_slam", "gazebo") == ["rgbd_camera"]
    assert missing_features(profile, "nav", "gazebo", {"required_features": ["gps"]}) == ["gps"]


def test_sensors_do_not_enable_unqualified_imported_backend_modes():
    profile = {'features': ['velocity_base', 'lidar_2d', 'rgbd_camera'],
               'supported_simulators': list(SIMULATORS),
               'supported_modes': ['display', 'loc', 'slam', '3d_slam', 'nav'],
               'supported_modes_by_simulator': {
                   'mujoco': ['display', 'loc', 'slam'], 'gazebo': ['display']}}
    assert not missing_features(profile, 'slam', 'mujoco')
    assert missing_features(profile, 'nav', 'mujoco') == ['qualified nav support in mujoco']
    assert missing_features(profile, 'slam', 'gazebo') == ['qualified slam support in gazebo']
    assert missing_features(profile, 'loc', 'isaac') == ['qualified loc support in isaac']
    assert not missing_features(profile, 'nav', None)
