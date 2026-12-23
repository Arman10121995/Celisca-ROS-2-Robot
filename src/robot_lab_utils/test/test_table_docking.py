"""Ray intersections against the actual F100 support dimensions."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from robot_lab_utils.table_docking import table_pose


MOUNT = ((.17891, 0., .22928), (1., 0., 0., 0.))


def scene(drop=False, forward=.02, side=.006, angle=.02):
    # Generate rays in the world frame, including the offset of the laser.
    heading = math.pi/2 if drop else 0.
    goal = dict(x=.45, y=1.515, yaw=heading) if drop else dict(x=.89, y=0., yaw=heading)
    center, size = ((0., 2.2), (1., .6)) if drop else ((1.6, 0.), (.6, 1.))
    table = SimpleNamespace(shape='box', name='table', position=center, size=size,
                            quaternion=(1., 0., 0., 0.))
    x, y = (goal['x'] + side, goal['y'] - forward) if drop else (goal['x'] - forward, side)
    yaw = heading + angle
    origin = np.array([x + .17891 * math.cos(yaw), y + .17891 * math.sin(yaw)])
    angles = np.arange(640) * math.tau/640 - math.pi + yaw
    rays = np.column_stack((np.cos(angles), np.sin(angles)))
    bounds = np.array(center) + np.array([-.5, .5])[:, None] * np.array(size)
    with np.errstate(divide='ignore'):
        intersections = (bounds[:, None, :] - origin) / rays
    near = intersections.min(axis=0).max(axis=1)
    far = intersections.max(axis=0).min(axis=1)
    scan = SimpleNamespace(angle_increment=math.tau/640, angle_min=-math.pi,
                           range_min=.1, range_max=15.,
                           ranges=np.where((near > 0) & (near <= far), near, np.inf))
    return scan, table, goal, (x, y, yaw)


@pytest.mark.parametrize('drop', [True, False])
@pytest.mark.parametrize('forward,side,angle', [(.115, 0., .05), (.015, .008, -.04), (.0, 0., 0.)])
def test_local_pose_from_table_edge(drop, forward, side, angle):
    scan, table, goal, actual = scene(drop, forward, side, angle)
    fit = table_pose(scan, MOUNT, table, goal)
    assert fit['pose'][:2] == pytest.approx(actual[:2], abs=.004)
    assert fit['pose'][2] == pytest.approx(actual[2], abs=1e-6)
    assert fit['beams'] >= 100


def test_reject_partial_wrong_width_and_missing_edges():
    for error in ('occlusion', 'width', 'missing', 'short return'):
        scan, table, goal, _ = scene()
        if error == 'width':
            table.size = (.6, .8)
        elif error == 'occlusion':
            scan.ranges[315:330] = .12
        elif error == 'short return':
            scan.ranges[320] = np.nan
        else:
            scan.ranges[:] = np.inf
        with pytest.raises(ValueError, match='complete'):
            table_pose(scan, MOUNT, table, goal)


@pytest.mark.parametrize('drop', [True, False])
def test_run_up_and_reverse_remain_inside_the_selected_lane(drop):
    for distance in np.linspace(.0, .72, 31):
        scan, table, goal, actual = scene(drop, distance, .004, .02)
        fit = table_pose(scan, MOUNT, table, goal, radius=.85)
        assert fit['pose'][:2] == pytest.approx(actual[:2], abs=.009)
    with pytest.raises(ValueError, match='complete'):
        table_pose(scan, MOUNT, table, goal)
    goal['y' if not drop else 'x'] += .22
    with pytest.raises(ValueError, match='complete'):
        table_pose(scan, MOUNT, table, goal, radius=.85)


def test_handoff_turn_cannot_lock_while_the_laser_is_beyond_the_corner():
    scan, table, goal, _ = scene(drop=True, forward=.65, side=.039, angle=-.52)
    # Isolate a clean front face, as with a range jump to the side face.
    rays = scan.angle_min + np.arange(640) * scan.angle_increment + goal['yaw'] - .52
    y0 = goal['y'] - .65 + MOUNT[0][0] * math.sin(goal['yaw'] - .52)
    front = table.position[1] - table.size[1]/2
    with np.errstate(invalid='ignore'):
        scan.ranges[np.abs(y0 + np.sin(rays)*scan.ranges - front) > .001] = np.inf
    assert table_pose(scan, MOUNT, table, goal, radius=.85)['beams'] >= 30
    with pytest.raises(ValueError, match='complete'):
        table_pose(scan, MOUNT, table, goal, radius=.85, require_frontal=True)
    scan, table, goal, actual = scene(drop=True, forward=.65, side=.039, angle=.04)
    fit = table_pose(scan, MOUNT, table, goal, radius=.85, require_frontal=True)
    assert fit['pose'][:2] == pytest.approx(actual[:2], abs=.009)
