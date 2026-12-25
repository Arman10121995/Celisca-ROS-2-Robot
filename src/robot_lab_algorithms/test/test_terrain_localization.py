"""Terrain localization and ground-return filtering for planar scans (robot_lab_algorithms.terrain_localization)."""
import json
import math
import os
from pathlib import Path

import numpy as np
import pytest

from robot_lab_algorithms.terrain_localization import (
    Scanner, TerrainHeight, TerrainLocalizer, base_height, compose, ground_returns, inverse, match_pose,
    rotation_z, standing, tilt_matrix)


def ramp(grade_deg, size=40.0, samples=129):
    """A plane rising along +x at the given grade, as a raster in the TerrainHeight layout."""
    cell = size / samples
    xs = (np.arange(samples) + 0.5) * cell - size / 2.0
    heights = np.tile(np.tan(math.radians(grade_deg)) * (xs + size / 2.0), (samples, 1))
    return TerrainHeight(heights, size)


def pitch(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def test_height_is_bilinear_and_nan_off_the_raster():
    surface = ramp(10.0)
    assert surface(0.0, 3.0) == pytest.approx(20.0 * math.tan(math.radians(10.0)), abs=1e-9)
    assert surface(5.0, -7.0) - surface(4.0, -7.0) == pytest.approx(math.tan(math.radians(10.0)), abs=1e-9)
    assert np.isnan(surface(25.0, 0.0)) and np.isnan(surface(0.0, -19.99))


def test_flat_ground_keeps_every_return_above_the_clearance():
    flat = TerrainHeight(np.zeros((9, 9)), 40.0)
    # Scanner 0.45 m up, level: a level beam never meets level ground.
    ranges = np.full(360, 5.0)
    mask = ground_returns(ranges, -math.pi, 2 * math.pi / 360, (0, 0, 0.45), np.eye(3), flat, 0.25)
    assert not mask.any()


def test_rising_grade_returns_are_ground_and_obstacles_are_kept():
    grade = math.radians(15.0)
    surface = ramp(15.0)
    z0 = float(surface(0.0, 0.0))
    # Level scanner 0.45 m over the slope: forward along +x it meets the ground at 0.45 / tan(15 deg).
    hit = 0.45 / math.tan(grade)
    angle_min, increment = -math.pi, 2 * math.pi / 360
    ranges = np.full(360, math.inf)
    forward = 180                                  # angle 0
    ranges[forward] = hit
    ranges[forward + 90] = 3.0                     # +y: across the slope, a post 3 m away at scanner height
    ranges[forward - 90] = 0.05                    # under range_min
    mask = ground_returns(ranges, angle_min, increment, (0, 0, z0 + 0.45), np.eye(3), surface, 0.25,
                          range_min=0.12, range_max=12.0)
    assert mask[forward] and not mask[forward + 90] and not mask[forward - 90]
    assert not mask[np.isinf(ranges)].any()


def test_pitched_scanner_on_flat_ground_sees_the_ground():
    flat = TerrainHeight(np.zeros((9, 9)), 40.0)
    nose_down = pitch(math.radians(10.0))          # +x tilts toward -z
    hit = 0.45 / math.sin(math.radians(10.0))
    mask = ground_returns([hit, 3.0], 0.0, math.pi, (0, 0, 0.45), nose_down, flat, 0.25)
    assert mask[0] and not mask[1]                 # behind, the beam rises


def test_base_height_rests_the_lowest_contact_on_the_surface():
    surface = ramp(15.0)
    # Trunk pitched with the grade (nose up), feet 0.3 m below it, 0.19 m ahead and behind.
    rotation = pitch(-math.radians(15.0))
    feet = np.array([[0.19, 0.1, -0.3], [-0.19, 0.1, -0.3], [0.19, -0.1, -0.3], [-0.19, -0.1, -0.28]])
    z = base_height(surface, (0.0, 0.0), rotation, feet, radius=0.02)
    world = feet @ rotation.T
    gaps = z + world[:, 2] - 0.02 - surface(world[:, 0], world[:, 1])
    assert gaps.min() == pytest.approx(0.0, abs=1e-9)   # the supporting foot touches
    assert gaps[3] > 0.0                                # the lifted foot is clear
    # A footprint (no contacts given) sits on the ground at the base.
    assert base_height(surface, (2.0, 0.0), np.eye(3), [[0, 0, 0]]) == pytest.approx(float(surface(2.0, 0.0)))


def test_pitched_beams_meet_flat_ground_at_their_slant_range():
    from robot_lab_algorithms.terrain_localization import beam_directions
    flat = TerrainHeight(np.zeros((9, 9)), 40.0)
    pitch = math.radians(5.0)
    hit = 0.45 / math.sin(pitch)                   # a level scanner 0.45 m up, every beam 5 deg down
    mask = ground_returns([hit, 3.0], 0.0, math.pi / 2, (0, 0, 0.45), np.eye(3), flat, 0.01, pitch=pitch)
    assert mask.tolist() == [True, False]
    assert np.allclose(np.linalg.norm(beam_directions([0.0, 1.0], pitch), axis=1), 1.0)


def test_tilt_matrix_removes_only_yaw():
    rotation = rotation_z(1.2) @ pitch(0.2)
    assert np.allclose(tilt_matrix(rotation), pitch(0.2))


GENERATED = Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime')) / \
    'terrain' / 'generated_hills' / 'manifest.json'


@pytest.mark.skipif(not GENERATED.is_file(), reason='generated_hills not generated on this host')
def test_generated_terrain_matches_the_generator_surface():
    from robot_lab_utils.terrain_generator import build
    manifest = json.loads(GENERATED.read_text())
    _, _, heights = build(manifest['inputs'])
    surface = TerrainHeight.from_manifest(GENERATED)
    assert surface(0.0, 0.0) == pytest.approx(manifest['elevation']['spawn_m'], abs=1e-6)
    rng = np.random.default_rng(3)
    xs, ys = rng.uniform(-19, 19, 200), rng.uniform(-19, 19, 200)
    n, size = manifest['inputs']['samples'], manifest['inputs']['size_m']
    cell = size / n
    column, row = np.round((xs + size / 2) / cell - 0.5).astype(int), np.round((size / 2 - ys) / cell - 0.5).astype(int)
    centres_x, centres_y = (column + 0.5) * cell - size / 2, size / 2 - (row + 0.5) * cell
    assert np.allclose(surface(centres_x, centres_y), np.asarray(heights)[row, column], atol=1e-6)


def hills(size=40.0, samples=129):
    """Rolling hills, 2.8 m relief with 4-8 m features, as a raster in the TerrainHeight layout."""
    cell = size / samples
    c = (np.arange(samples) + 0.5) * cell - size / 2.0
    x, y = np.meshgrid(c, -c)
    return TerrainHeight(1.5 + 0.9 * np.sin(x / 1.1) * np.cos(y / 1.4) + 0.5 * np.sin((x + 2 * y) / 0.9), size)


def cast(surface, scanner, pose, angles, range_max=12.0):
    """Ranges of level beams from a base at ``pose`` resting on its contacts (march 1 cm, then bisect)."""
    rotation = rotation_z(pose[2])
    z = base_height(surface, pose[:2], rotation, scanner.contacts, scanner.radius)
    origin = np.array([pose[0], pose[1], z]) + rotation @ scanner.laser
    cx, cy = np.cos(pose[2] + angles), np.sin(pose[2] + angles)
    steps = np.arange(0.12, range_max, 0.01)

    def above(r):
        return origin[2] - surface(origin[0] + r * cx[:, None], origin[1] + r * cy[:, None])

    below = above(steps[None, :]) < 0
    first = np.where(below.any(axis=1), below.argmax(axis=1), -1)
    lo, hi = steps[np.maximum(first, 1) - 1], steps[np.maximum(first, 0)]
    for _ in range(25):
        mid = (lo + hi) / 2
        up = above(mid[:, None])[:, 0] > 0
        lo, hi = np.where(up, mid, lo), np.where(up, hi, mid)
    return np.where(first > 0, hi, math.inf)


SCANNER = Scanner(laser=(0.2, 0.0, 0.12), contacts=[[0.19, 0.1, -0.3], [-0.19, 0.1, -0.3],
                                                   [0.19, -0.1, -0.3], [-0.19, -0.1, -0.3]],
                  radius=0.02, level=True)


def test_terrain_match_recovers_an_offset_pose():
    surface = hills()
    truth = (3.0, 1.0, 0.4)
    angles = -math.pi + 2 * math.pi / 180 * np.arange(180)
    ranges = cast(surface, SCANNER, truth, angles)
    valid = np.isfinite(ranges)
    assert valid.sum() > 60
    predicted = (truth[0] + 0.15, truth[1] - 0.1, truth[2] + math.radians(1.5))
    pose, score, at_prediction = match_pose(surface, SCANNER, np.eye(3), predicted, ranges[valid], angles[valid],
                                            step=0.025, yaw_step=math.radians(0.5))
    assert math.hypot(pose[0] - truth[0], pose[1] - truth[1]) < 0.04
    assert abs(pose[2] - truth[2]) < math.radians(0.6)
    assert score < 0.01 < at_prediction


def test_localizer_corrects_drift_and_holds_odometry_on_flat_ground():
    surface = hills()
    angles = -math.pi + 2 * math.pi / 180 * np.arange(180)
    start = (3.0, 1.0, 0.0)
    localizer = TerrainLocalizer(surface, initial=start)
    # Odometry reads 10 % short along +x: after a few scans the estimate follows truth, not odometry.
    for k in range(1, 9):
        truth = (start[0] + 0.25 * k, start[1], 0.0)
        odom = (0.9 * 0.25 * k, 0.0, 0.0)
        ranges = cast(surface, SCANNER, truth, angles)
        valid = np.isfinite(ranges)
        estimate = localizer.update(odom, SCANNER, np.eye(3), ranges[valid], angles[valid])
    assert localizer.matched >= 6
    assert abs(estimate[0] - truth[0]) < 0.05 and abs(start[0] + odom[0] - truth[0]) == pytest.approx(0.2)
    # Flat ground: every pose fits alike, so the odometry carries the estimate.
    flat = TerrainLocalizer(TerrainHeight(np.zeros((9, 9)), 40.0), initial=(0.0, 0.0, 0.0))
    level = Scanner(laser=(0.2, 0.0, 0.12), level=True)
    ranges = np.full(36, 5.0)                      # level beams over level ground never return; any reading
    angles = np.linspace(-math.pi, math.pi, 36, endpoint=False)
    flat.update((0.0, 0.0, 0.0), level, np.eye(3), ranges, angles)       # anchors odometry at the initial pose
    assert flat.update((1.0, 0.5, 0.2), level, np.eye(3), ranges, angles) == pytest.approx((1.0, 0.5, 0.2))
    assert flat.skipped == 2 and flat.matched == 0


def test_planar_pose_algebra():
    a, b = (1.0, 2.0, 0.5), (0.3, -0.4, -1.1)
    assert compose(compose(a, b), inverse(b)) == pytest.approx(a)
    assert compose(a, inverse(a)) == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)


FEET = np.array([[0.2, 0.15, 0.0], [0.2, -0.15, 0.0], [-0.2, 0.15, 0.0], [-0.2, -0.15, 0.0]])


def feet_on(surface, pose):
    """The feet of a level body standing on the surface at a pose, in the base frame."""
    feet = FEET.copy()
    world = feet @ rotation_z(pose[2]).T
    feet[:, 2] = surface(pose[0] + world[:, 0], pose[1] + world[:, 1])
    feet[:, 2] -= feet[:, 2].mean() + 0.3
    return feet


def test_standing_needs_four_feet_in_one_plane():
    assert standing(FEET, np.eye(3)) and not standing(FEET[:3], np.eye(3))
    lifted = FEET + np.array([[0, 0, 0.08], [0, 0, 0], [0, 0, 0], [0, 0, 0.08]])
    assert not standing(lifted, np.eye(3))


def test_feet_correct_odometry_that_reads_short():
    samples, size = 201, 40.0
    axis = (np.arange(samples) + 0.5) * size / samples - size / 2.0
    gx, gy = np.meshgrid(axis, -axis)
    surface = TerrainHeight(2.0 + 0.6 * np.sin(gx / 1.5) + 0.6 * np.cos(gy / 1.3), size)
    localizer = TerrainLocalizer(surface, (0.0, 0.0, 0.0))
    for k in range(200):
        truth = (0.05 * k, 1.0 * math.sin(0.02 * k), 0.0)
        odom = (0.92 * truth[0], truth[1], 0.0)          # 8 % short
        estimate = localizer.update_feet(odom, feet_on(surface, truth), np.eye(3))
    assert localizer.foot_updates > 100
    drift = math.hypot(odom[0] - truth[0], odom[1] - truth[1])
    assert drift > 0.75
    assert math.hypot(estimate[0] - truth[0], estimate[1] - truth[1]) < 0.5 * drift


def test_feet_leave_the_estimate_alone_on_level_ground():
    flat = TerrainHeight(np.zeros((9, 9)), 40.0)
    localizer = TerrainLocalizer(flat, (0.0, 0.0, 0.0))
    for k in range(40):
        estimate = localizer.update_feet((0.05 * k, 0.0, 0.0), FEET, np.eye(3))
    assert estimate == pytest.approx((1.95, 0.0, 0.0), abs=1e-9)


def test_a_lifted_sole_is_seen_only_at_the_tighter_flatness():
    """Two flat soles: the plane through all eight corners absorbs about half of a 5 cm heel lift."""
    corners = np.array([[-0.05, 0.025], [-0.05, -0.025], [0.12, 0.03], [0.12, -0.03]])
    sole = lambda y, x, z: np.column_stack([corners + (x, y), np.full(4, z)])  # noqa: E731
    down = np.vstack([sole(0.1, 0.1, -0.75), sole(-0.1, -0.1, -0.75)])
    toe_off = down.copy()
    toe_off[4:, 2] += 0.05 * (corners[:, 0] < 0)               # the rear foot's heel is up
    assert standing(down, np.eye(3), 0.02)
    assert standing(toe_off, np.eye(3)) and not standing(toe_off, np.eye(3), 0.02)
