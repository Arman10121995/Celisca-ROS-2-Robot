"""V9: scan-to-map agreement separates the right pose from a wrong one."""
import math

import numpy as np
import pytest

from robot_lab_algorithms.localization_health import LocalizationHealth, match_fraction
from robot_lab_algorithms.scan_matching import OccupancyMap


def room(size=100, resolution=.05):
    grid = np.zeros((size, size), dtype=np.int16)
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 100
    grid[30:40, 60] = 100                      # an inner wall, so the room is not symmetric
    return OccupancyMap(grid.ravel(), size, size, resolution, (0., 0.))


def wall_points_seen_from(pose, resolution=.05, size=100):
    cells = [(i, 0) for i in range(size)] + [(i, size-1) for i in range(size)] + \
            [(0, j) for j in range(size)] + [(size-1, j) for j in range(size)] + [(60, r) for r in range(30, 40)]
    world = (np.array(cells, dtype=float)+.5)*resolution
    c, s = math.cos(pose[2]), math.sin(pose[2])
    local = world-pose[:2]
    return local @ np.array([[c, -s], [s, c]])


def test_the_true_pose_matches_and_wrong_poses_do_not():
    occupancy, pose = room(), np.array([2.0, 2.5, .4])
    points = wall_points_seen_from(pose)
    assert match_fraction(occupancy, pose, points) == pytest.approx(1.)
    assert match_fraction(occupancy, pose+[.5, 0, 0], points) < .5
    assert match_fraction(occupancy, pose+[0, 0, math.radians(30)], points) < .5


def test_too_few_beams_give_no_verdict_and_the_window_averages():
    occupancy = room()
    assert match_fraction(occupancy, np.zeros(3), np.zeros((5, 2))) is None
    health = LocalizationHealth(threshold=.5, window_s=2.)
    for t, value in ((0., .9), (1., .1), (2.5, .2)):
        health.add(t, value)
    state = health.state()
    assert state['samples'] == 2 and state['score'] == pytest.approx(.15) and state['healthy'] is False
    with pytest.raises(ValueError):
        LocalizationHealth(threshold=1.5)


def test_relocalize_recovers_a_wrong_estimate_and_keeps_a_good_one():
    from robot_lab_algorithms.localization_health import relocalize
    occupancy, truth = room(), np.array([2.0, 2.5, .4])
    points = wall_points_seen_from(truth)
    for wrong in (truth + [.6, -.4, 0.], truth + [.2, .1, math.radians(80)]):
        found, report = relocalize(occupancy, wrong, points)
        assert found is not None, report
        assert np.hypot(*(found[:2] - truth[:2])) < .1 and abs(math.remainder(found[2] - truth[2], 2*math.pi)) < .05
    found, report = relocalize(occupancy, truth, points)
    assert found is None and report['current'] == pytest.approx(1.)
    # A shift larger than the travel since the last healthy score explains is refused.
    found, report = relocalize(occupancy, truth + [.6, -.4, 0.], points, max_shift=.4)
    assert found is None and report['shift_m'] > .4 and 'travel' in report['reason']


def test_a_correction_is_carried_along_odometry_since_its_scan():
    from robot_lab_algorithms.localization_health import carry_forward
    found = np.array([1., 2., math.pi / 2])
    # Odometry, in its own frame, went 1 m ahead and turned 30 deg after the scan.
    then = np.array([5., -3., math.radians(-40)])
    ahead = then + [math.cos(then[2]), math.sin(then[2]), math.radians(30)]
    carried = carry_forward(found, then, ahead)
    assert carried == pytest.approx([1., 3., math.radians(120)])
    assert carry_forward(found, then, then) == pytest.approx(found)
