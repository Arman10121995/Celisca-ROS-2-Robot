"""Leg kinematic odometry (robot_lab_algorithms.leg_odometry)."""
import math
import os

import numpy as np
import pytest

from robot_lab_algorithms.leg_odometry import (
    LegKinematics, LegOdometry, StatePairing, _axis_angle, heading_rate, quaternion_matrix, stance_velocity)

_SRC = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
G1 = os.path.join(_SRC, 'robot_lab_robots', 'unitree', 'g1_description', 'g1_29dof.urdf')

# A planar two-link leg on each side of a box base: hip pitch, knee pitch.
TOY = """<robot name="toy">
  <link name="base"/>
  %s
</robot>"""
LEG = """
  <joint name="{n}_hip" type="revolute"><parent link="base"/><child link="{n}_thigh"/>
    <origin xyz="{x} {y} 0" rpy="0 0 0"/><axis xyz="0 1 0"/></joint>
  <link name="{n}_thigh"/>
  <joint name="{n}_knee" type="revolute"><parent link="{n}_thigh"/><child link="{n}_calf"/>
    <origin xyz="0 0 -0.2" rpy="0 0 0"/><axis xyz="0 1 0"/></joint>
  <link name="{n}_calf"/>
  <joint name="{n}_foot_fixed" type="fixed"><parent link="{n}_calf"/><child link="{n}_foot"/>
    <origin xyz="0 0 -0.2" rpy="0 0 0"/></joint>
  <link name="{n}_foot"/>"""


def toy_robot():
    legs = ''.join(LEG.format(n=n, x=x, y=y) for n, x, y in
                   (('FL', 0.2, 0.1), ('FR', 0.2, -0.1), ('RL', -0.2, 0.1), ('RR', -0.2, -0.1)))
    return TOY % legs


def test_foot_positions_and_velocities_match_finite_differences():
    kinematics = LegKinematics(toy_robot())
    assert kinematics.base_link == 'base'
    assert sorted(kinematics.foot_links) == ['FL_foot', 'FR_foot', 'RL_foot', 'RR_foot']
    q = {'FL_hip': 0.3, 'FL_knee': -0.6}
    qd = {'FL_hip': 0.5, 'FL_knee': -1.0}
    p, v = kinematics.foot('FL_foot', q, qd)
    # Straight leg rotated 0.3 then 0.3 back at the knee: the foot is at
    # x = 0.2 - 0.2 sin(0.3) - 0.2 sin(-0.3) = 0.2.
    assert p == pytest.approx([0.2 - 0.2 * math.sin(0.3) - 0.2 * math.sin(-0.3), 0.1,
                               -0.2 * math.cos(0.3) - 0.2 * math.cos(-0.3)], abs=1e-9)
    eps = 1e-6
    q2 = {k: q[k] + qd[k] * eps for k in q}
    p2, _ = kinematics.foot('FL_foot', q2, qd)
    assert v == pytest.approx((p2 - p) / eps, abs=1e-5)


def test_stance_feet_give_the_base_velocity():
    rng = np.random.default_rng(0)
    v_base = np.array([0.3, -0.1, 0.0])
    omega = np.array([0.0, 0.0, 0.4])
    feet = {}
    for name, p in (('a', [0.2, 0.1, -0.3]), ('b', [-0.2, -0.1, -0.3]),
                    ('c', [0.2, -0.1, -0.24]), ('d', [-0.2, 0.1, -0.25])):
        p = np.array(p)
        stance = p[2] < -0.29
        v_rel = -(v_base + np.cross(omega, p)) if stance else rng.normal(size=3)
        feet[name] = (p, v_rel)
    velocity, stance = stance_velocity(feet, omega, np.eye(3), stance_height=0.02)
    assert stance == ['a', 'b']
    assert velocity == pytest.approx(v_base, abs=1e-12)


def test_swing_feet_close_to_the_ground_are_gated_out():
    """A shuffling trot: swing feet only 4 mm up, moving at about twice the body speed."""
    v_base = np.array([0.3, 0.0, 0.0])
    feet = {}
    for name, p, stance in (('FL', [0.2, 0.1, -0.300], True), ('RR', [-0.2, -0.1, -0.301], True),
                            ('FR', [0.2, -0.1, -0.297], False), ('RL', [-0.2, 0.1, -0.297], False)):
        p = np.array(p)
        v_rel = -v_base if stance else np.array([0.3, 0.0, 0.05])  # swing: forward relative to the body
        feet[name] = (p, v_rel)
    # Height alone counts all four feet and halves the speed.
    velocity, stance = stance_velocity(feet, np.zeros(3), np.eye(3), stance_height=0.02)
    assert len(stance) == 4 and velocity[0] < 0.1
    # With the previous estimate the swing feet fall outside the gate.
    velocity, stance = stance_velocity(feet, np.zeros(3), np.eye(3), previous=[0.28, 0.0, 0.0])
    assert stance == ['FL', 'RR']
    assert velocity == pytest.approx(v_base, abs=1e-12)


def test_tilt_decides_which_feet_touch():
    # Pitched nose-down 0.2 rad: in the base frame the front feet look higher
    # than they are; gravity alignment must still pick the front feet.
    pitch = 0.2
    orientation = np.array([[math.cos(pitch), 0, math.sin(pitch)], [0, 1, 0],
                            [-math.sin(pitch), 0, math.cos(pitch)]])
    feet = {'front': (np.array([0.3, 0, -0.30]), np.zeros(3)),
            'rear': (np.array([-0.3, 0, -0.33]), np.zeros(3))}
    _, stance = stance_velocity(feet, np.zeros(3), orientation, stance_height=0.02)
    assert stance == ['front']


def test_uphill_stance_feet_count_on_a_slope():
    # Trotting up a 15 degree grade, the trunk pitched with it (nose up): FL and RR stand, FR and RL are
    # 4 cm up. Under gravity the front feet stand 0.1 m above the rear ones, so a gravity height window
    # kept only RR; measured from the plane of the feet, both stance feet count.
    grade = math.radians(15.0)
    orientation = np.array([[math.cos(grade), 0, -math.sin(grade)], [0, 1, 0],
                            [math.sin(grade), 0, math.cos(grade)]])
    v_base = np.array([0.3, 0.0, 0.0])
    feet = {}
    for name, p, stance in (('FL', [0.19, 0.1, -0.30], True), ('RR', [-0.19, -0.1, -0.30], True),
                            ('FR', [0.19, -0.1, -0.26], False), ('RL', [-0.19, 0.1, -0.26], False)):
        feet[name] = (np.array(p), -v_base if stance else np.array([0.3, 0.0, 0.05]))
    assert (orientation @ feet['FL'][0])[2] - (orientation @ feet['RR'][0])[2] > 0.09
    velocity, stance = stance_velocity(feet, np.zeros(3), orientation, stance_height=0.03)
    assert stance == ['FL', 'RR']
    assert velocity == pytest.approx(v_base, abs=1e-12)


def test_odometry_integrates_a_walk_without_truth():
    """Feet planted in the world, base moving: the odometry follows the base."""
    kinematics = LegKinematics(toy_robot())
    odometry = LegOdometry(kinematics, stance_height=0.02, hold=0.0)     # full speed from the first step
    # Base moves forward at 0.25 m/s with all feet planted; solve the planar
    # two-link IK for each foot at every step.
    def ik(dx, dz):
        d = math.hypot(dx, dz)
        knee = -2.0 * math.acos(min(1.0, d / 0.4))
        hip = math.atan2(-dx, -dz) - knee / 2.0
        return hip, knee
    dt, speed = 0.02, 0.25
    previous = None
    for step in range(21):  # 0.4 s: the planted feet stay within reach
        t = step * dt
        q = {}
        for name, x in (('FL', 0.2), ('FR', 0.2), ('RL', -0.2), ('RR', -0.2)):
            foot_world_x = x + 0.05  # planted 5 cm ahead of the hip at t=0
            hip, knee = ik(foot_world_x - (x + speed * t), -0.35)
            q[name + '_hip'], q[name + '_knee'] = hip, knee
        qd = {k: (q[k] - previous[k]) / dt for k in q} if previous else {k: 0.0 for k in q}
        previous = q
        odometry.update(t, q, qd, np.eye(3), (0.0, 0.0, 0.0))
    assert odometry.velocity[0] == pytest.approx(speed, abs=1e-3)
    # Joint velocities are backward differences, so each step integrates the
    # velocity over the interval that just ended.
    assert odometry.x == pytest.approx(speed * 20 * dt, abs=1e-4)


@pytest.mark.skipif(not os.path.exists(G1), reason='G1 description not present')
def test_a_landing_foot_does_not_move_the_velocity_but_a_real_change_does():
    """When a foot lands, all joint speeds are briefly wrong (B2 on MuJoCo, 2026-12-27)."""
    odometry = LegOdometry(LegKinematics(toy_robot()))
    odometry.velocity = np.array([0.5, 0.0, 0.0])
    odometry.last_time = 0.0
    far, dt = np.array([-1.5, 0.0, 0.0]), 0.02
    assert odometry._holding(far, dt) and odometry._holding(far, dt)         # 0.04 s
    assert not odometry._holding(np.array([0.45, 0.0, 0.0]), dt)             # a foot agrees again
    assert odometry._holding(far, dt) and odometry._holding(far, dt)
    assert not odometry._holding(far, dt)                                    # 0.06 s: the robot really changed speed


def test_humanoid_feet_are_found_from_the_description():
    kinematics = LegKinematics(open(G1).read())
    assert kinematics.base_link == 'pelvis'
    assert sorted(kinematics.foot_links) == ['left_ankle_roll_link', 'right_ankle_roll_link']
    p, _ = kinematics.foot('left_ankle_roll_link', {}, {})
    assert p[2] < -0.6  # well below the pelvis at the zero pose
    radius, corners = kinematics.foot_balls['left_ankle_roll_link']
    assert radius == pytest.approx(0.005) and corners.shape == (4, 3)


@pytest.mark.skipif(not os.path.exists(G1), reason='G1 description not present')
def test_a_flat_foot_pivots_on_its_lowest_corner():
    """The ankle moves as the foot tips over its toe, while the toe stays: the base is measured from the toe."""
    odometry = LegOdometry(LegKinematics(open(G1).read()))
    foot, rate = 'left_ankle_roll_link', 0.5
    q = {'left_ankle_pitch_joint': 0.3}                        # toe down
    motion = {foot: odometry.kinematics.foot_motion(foot, q, {'left_ankle_pitch_joint': rate})}
    p, v, rotation, w = motion[foot]
    corners = odometry.kinematics.foot_balls[foot][1] @ rotation.T
    toe = corners[np.argmin(corners[:, 2])]
    assert toe[0] > 0.05
    base = odometry._rolling(motion, np.zeros(3), np.eye(3))[foot] - v
    contact = toe - np.array([0.0, 0.0, 0.005])
    assert base + v + np.cross(w, contact) == pytest.approx(np.zeros(3), abs=1e-9)


def test_heading_rate_is_the_derivative_of_the_yaw():
    """Not the gyro z, and not its vertical component either, once the body pitches and rolls."""
    rz, ry, rx = (lambda a: _axis_angle((0, 0, 1), a)), (lambda a: _axis_angle((0, 1, 0), a)), \
        (lambda a: _axis_angle((1, 0, 0), a))
    pose = lambda t: rz(0.4 * t) @ ry(0.3 + 0.5 * t) @ rx(0.2 - 0.8 * t)  # noqa: E731
    skew = pose(0.0).T @ (pose(1e-5) - pose(-1e-5)) / 2e-5
    gyro = np.array([skew[2, 1], skew[0, 2], skew[1, 0]])
    assert heading_rate(pose(0.0), gyro) == pytest.approx(0.4, abs=1e-5)
    assert abs(gyro[2] - 0.4) > 0.05 and abs((pose(0.0) @ gyro)[2] - 0.4) > 0.05


def test_quaternion_matrix_matches_a_yaw():
    yaw = 0.7
    assert quaternion_matrix(0, 0, math.sin(yaw / 2), math.cos(yaw / 2)) == pytest.approx(
        np.array([[math.cos(yaw), -math.sin(yaw), 0], [math.sin(yaw), math.cos(yaw), 0], [0, 0, 1]]))


def test_a_ball_foot_rolls_over_its_contact():
    """No slip: the ball centre advances by r times the leg's pitch, which point feet read as lost speed."""
    radius, speed, dt = 0.025, 0.25, 0.02
    ball = '<collision><geometry><sphere radius="%s"/></geometry></collision>' % radius
    urdf = toy_robot()
    for n in ('FL', 'FR', 'RL', 'RR'):
        urdf = urdf.replace('<link name="%s_foot"/>' % n, '<link name="%s_foot">%s</link>' % (n, ball))
    rolling, point = (LegOdometry(LegKinematics(text), hold=0.0)          # full speed from the first step
                      for text in (urdf, toy_robot()))
    assert rolling.kinematics.foot_balls['FL_foot'][0] == radius
    assert point.kinematics.foot_balls['FL_foot'][0] == 0.0

    def joints(dx, dz):  # the ball centre at dx from the hip once it has rolled there from dx at pitch 0
        pitch = 0.0
        for _ in range(50):
            x = dx + radius * pitch
            knee = -2.0 * math.acos(math.hypot(x, dz) / 0.4)
            hip = math.atan2(-x, -dz) - knee / 2.0
            pitch = hip + knee
        return hip, knee

    previous = None
    for step in range(21):
        q = {}
        for name in ('FL', 'FR', 'RL', 'RR'):
            q[name + '_hip'], q[name + '_knee'] = joints(0.05 - speed * step * dt, -0.35)
        qd = {k: (q[k] - previous[k]) / dt for k in q} if previous else {k: 0.0 for k in q}
        previous = q
        for odometry in (rolling, point):
            odometry.update(step * dt, q, qd, np.eye(3), (0.0, 0.0, 0.0))
    assert rolling.x == pytest.approx(speed * 20 * dt, rel=0.005)
    assert point.x < 0.95 * speed * 20 * dt


def test_joints_get_the_imu_sample_of_their_own_instant():
    """The simulators publish the joints before the IMU sample of the same time."""
    pairing, pairs = StatePairing(), []
    for i in range(5):
        pairs += pairing.add_joints(0.02 * i, i)
        pairs += pairing.add_imu(0.02 * i, i)
    assert pairs == [(i, i) for i in range(1, 5)]      # nothing can be said before the first IMU sample

    pairing, pairs = StatePairing(), []                 # the IMU first
    for i in range(5):
        pairs += pairing.add_imu(0.02 * i, i)
        pairs += pairing.add_joints(0.02 * i, i)
    assert pairs == [(i, i) for i in range(5)]


def test_the_nearest_imu_sample_is_taken():
    pairing = StatePairing()
    pairing.add_imu(0.0, 'a')
    assert pairing.add_joints(0.010, 'joints') == []
    assert pairing.add_imu(0.008, 'b') == []            # a newer one may still be nearer
    assert pairing.add_imu(0.016, 'c') == [('joints', 'b')]


def test_a_slow_or_reset_imu_does_not_hold_the_joints_back():
    pairing = StatePairing()
    pairing.add_imu(0.0, 'old')
    assert pairing.add_joints(0.02, 1) == []
    assert pairing.add_joints(0.04, 2) == [(1, 'old')]
    pairing.add_imu(0.0, 'reset')                       # the clock starts again
    assert pairing.add_joints(0.0, 3) == [(3, 'reset')]
