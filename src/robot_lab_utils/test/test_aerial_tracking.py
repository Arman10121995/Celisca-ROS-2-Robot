"""Moving-obstacle tracking, prediction and time conflicts (R5.11)."""
import math

import numpy as np
import pytest

from robot_lab_utils import aerial_tracking as at


def box_points(centre, half=.3, step=.1):
    axis = np.arange(-half, half + 1e-9, step)
    gx, gy, gz = np.meshgrid(axis, axis, axis)
    return np.column_stack([gx.ravel(), gy.ravel(), gz.ravel()]) + np.asarray(centre)


def test_clusters_separate_objects_and_ignore_the_floor():
    floor = np.column_stack([np.random.RandomState(0).uniform(-5, 5, (2000, 2)), np.zeros(2000)])
    points = np.vstack([box_points((0, 0, 1.5)), box_points((3, 0, 1.5)), floor])
    clusters = at.cluster_points(points, floor_z=0.)
    assert len(clusters) == 2
    centres = sorted(c[0][0] for c in clusters)
    assert centres[0] == pytest.approx(0, abs=.05) and centres[1] == pytest.approx(3, abs=.05)


def test_a_crossing_box_is_tracked_as_moving_with_its_velocity():
    tracker = at.Tracker()
    for k in range(8):
        t = k * .2
        clusters = at.cluster_points(np.vstack([box_points((-2 + 1. * t, 1, 1.5)), box_points((4, 4, 1.5))]))
        tracker.update(clusters, t)
    moving = tracker.moving()
    assert len(moving) == 1
    assert moving[0].velocity[0] == pytest.approx(1., abs=.15) and abs(moving[0].velocity[1]) < .15
    assert len(tracker.tracks) == 2                                   # the static box is tracked, not moving


def slab_points(x0, x1, y0, y1, z0=.3, z1=1.5, step=.2):
    gx, gy, gz = np.meshgrid(np.arange(x0, x1 + 1e-9, step), np.arange(y0, y1 + 1e-9, step), np.arange(z0, z1 + 1e-9, step))
    return np.column_stack([gx.ravel(), gy.ravel(), gz.ravel()])


def test_a_crossing_car_is_tracked_as_moving():
    # A 4.2 x 1.8 m car driving +y at 4 m/s, seen at 10 Hz: larger than a person, but rigid (V5 vehicles).
    tracker = at.Tracker()
    for k in range(10):
        t, y = k * .1, -6. + 4. * k * .1
        tracker.update(at.cluster_points(slab_points(2.1, 3.9, y - 2.1, y + 2.1), voxel=.3, min_points=3), t)
    (car,) = tracker.moving()
    assert at.MAX_OBJECT_RADIUS < car.radius <= at.MAX_VEHICLE_RADIUS
    assert car.velocity[1] == pytest.approx(4., abs=.6) and abs(car.velocity[0]) < .3


def test_scenery_coming_into_view_is_not_a_moving_vehicle():
    # A long wall revealed as the view sweeps along it: its far end stays, the seen end advances 1 m/s.
    tracker = at.Tracker()
    for k in range(15):
        t = k * .1
        tracker.update(at.cluster_points(slab_points(0., .4, -3., -1. + 1. * t), voxel=.3, min_points=3), t)
    assert tracker.tracks and tracker.tracks[0].speed >= at.MOVING_SPEED
    assert tracker.tracks[0].radius > at.MAX_OBJECT_RADIUS and tracker.moving() == []


def test_lost_tracks_expire():
    tracker = at.Tracker()
    tracker.update(at.cluster_points(box_points((0, 0, 1))), 0.)
    for k in range(1, at.MAX_MISSES + 2):
        tracker.update([], k * .2)
    assert tracker.tracks == []


def make_track(position, velocity, radius=.4):
    track = at.Track(np.asarray(position, float), radius, 0.)
    track.x[3:] = velocity
    track.frames = at.MIN_FRAMES
    return track


def test_time_conflict_finds_the_crossing_time():
    # Drone flies +x at 0.4 m/s from (0,0,2); an obstacle moves -y at 1 m/s and crosses x = 0.8 at t = 2 s.
    track = make_track((.8, 2., 2.), (0., -1., 0.))
    conflict = at.time_conflict((0, 0, 2), [(6, 0, 2)], .4, [track], radius=.5)
    assert conflict is not None and 0.8 < conflict[0] <= 2.0          # within radius before the crossing at 2 s
    behind = make_track((-3., 0., 2.), (0., 1., 0.))                 # moving away behind the drone
    assert at.time_conflict((0, 0, 2), [(6, 0, 2)], .4, [behind], radius=.5) is None


def test_swept_capsules_block_the_corridor_and_the_planner_detours():
    from robot_lab_utils.aerial_planning import plan
    track = make_track((3., -1.5, 2.), (0., 1., 0.), radius=.5)    # sweeps y -1.5 .. 1.5 at x = 3 over 3 s
    predicted = at.PredictedObstacles([track], horizon=3.)
    assert predicted.clearance((3., 0., 2.)) < 0
    assert not predicted.segment_clear((0., 0., 2.), (6., 0., 2.), radius=.7)

    class Open:
        def clearance(self, position):
            return math.inf

    from robot_lab_utils.observed_aerial_scene import ObservedScene
    scene = ObservedScene(Open(), predicted)
    route, details = plan(scene, (0., 0., 2.), (6., 0., 2.), radius=.7, timeout=20.)
    assert details['method'] != 'direct checked segment'
    for a, b in zip(route[:-1], route[1:]):
        assert predicted.segment_clear(a, b, radius=.7)


def test_tracks_are_columns_from_ground_to_head():
    # A walker 1.8 m tall: the drone passing 0.3 m over the head conflicts; 2 m over it does not.
    points = np.vstack([box_points((0., 0., z), half=.15, step=.1) for z in np.arange(.15, 1.8, .3)])
    (centre, radius, count, low, high, box), = at.cluster_points(points, voxel=.15, min_points=3)
    assert low < .1 and high > 1.75 and radius < .35
    track = at.Track(centre, radius, 0., low, high)
    track.frames = at.MIN_FRAMES
    track.x[3:] = (0., 1., 0.)
    predicted = at.PredictedObstacles([track], horizon=2.)
    assert predicted.clearance((0., 1., 2.1)) < .7                    # just over the head: blocked
    assert predicted.clearance((0., 1., 3.9)) > .7                    # well above: clear
    crossing = at.Track(np.array([0., -1.5, centre[2]]), radius, 0., low, high)
    crossing.frames = at.MIN_FRAMES
    crossing.x[3:] = (0., 1., 0.)                                   # reaches y = 0 at t = 1.5 s
    assert at.time_conflict((-.6, 0., 2.1), [(2., 0., 2.1)], .4, [crossing], radius=.5) is not None
    assert at.time_conflict((-.6, 0., 4.), [(2., 0., 4.)], .4, [crossing], radius=.5) is None


def test_moving_tracks_coast_out_of_view_with_growing_uncertainty():
    tracker = at.Tracker()
    for k in range(6):
        tracker.update(at.cluster_points(box_points((0., -3. + .2 * k, 1.))), k * .2)      # 1 m/s along +y
    (track,) = tracker.moving()
    radius = track.effective_radius
    for k in range(6, 6 + 10):                                         # 2 s unseen: still tracked
        tracker.update([], k * .2)
    assert tracker.moving() == [track] and track.effective_radius > radius + .4
    assert track.position[1] == pytest.approx(-3. + 1. * 3.0, abs=.4)  # coasted on its velocity
    for k in range(16, 16 + int(at.COAST_S / .2) + 2):
        tracker.update([], k * .2)
    assert tracker.tracks == []                                        # dropped after COAST_S unseen


def test_swept_memory_removes_a_walkers_trail_but_keeps_other_obstacles():
    tracker, memory = at.Tracker(), at.SweptMemory()
    for k in range(30):                                       # a person walks y = -3 .. 3 at 1 m/s
        t = k * .2
        tracker.update(at.cluster_points(box_points((0, -3 + t, 1.)), voxel=.3, min_points=3), t)
        memory.record(tracker.moving(), now=t)
    assert memory.version > 0
    trail = np.vstack([box_points((0, y, 1.)) for y in np.arange(-2., 2.5, .5)])   # the map's ghost wall
    pillar = box_points((3, 0, 1.))
    kept, removed = at.remove_swept(np.vstack([trail, pillar]), memory.snapshot()[1])
    assert removed >= .9 * len(trail)
    assert len(kept) >= len(pillar) and np.all(np.abs(kept[:, 0] - 3) < .5)


def test_swept_memory_forgets_and_is_bounded():
    memory = at.SweptMemory(memory_s=10., max_columns=5)
    track = type('T', (), dict(position=np.array([0., 0., 1.]), radius=.3, z_low=0., z_high=1.8))()
    for k in range(10):
        track.position = np.array([k * 1., 0., 1.])
        memory.record([track], now=k)
    assert len(memory.columns) == 5                           # the newest five
    memory.record([], now=30.)
    assert not memory.columns
    assert at.remove_swept(np.zeros((0, 3)), [])[1] == 0


def test_time_conflict_checks_a_hovering_drone():
    track = at.Track(np.array([-3., 0., 1.]), .3, 0., 0., 1.8)
    track.x[3:] = (1.5, 0., 0.)                               # walking at the drone at 1.5 m/s
    track.frames = at.MIN_FRAMES
    assert track.moving()
    conflict = at.time_conflict((0., 0., 1.2), [], 0., [track])
    assert conflict is not None and 1. < conflict[0] < 2.


def test_a_partly_seen_walker_on_the_ground_is_assumed_person_height():
    tracker = at.Tracker(ground_z=0.)
    tracker.update([(np.array([0., 0., .7]), .3, 3, .5, .9)], 0.)       # only the legs/torso in view
    tracker.update([(np.array([3., 3., 6.]), .3, 3, 5.8, 6.2)], 0.)     # an object in the air: unchanged
    grounded, airborne = sorted(tracker.tracks, key=lambda t: t.position[2])
    assert grounded.z_low == 0. and grounded.z_high == at.MIN_STANDING_HEIGHT_M
    assert airborne.z_low == pytest.approx(5.8) and airborne.z_high == pytest.approx(6.2)


def test_walkway_lines_extend_beyond_where_a_group_was_seen():
    # V5 traffic 2026-12-08: a group seen walking away (-y) along x = -3 between y = -2 and -8 later came
    # back across the route at y = 0; the walkway must reach y = 0 although nobody was seen there.
    memory = at.WalkwayMemory()
    group = [make_track((-3. + dx, -2., 1.), (0., -1., 0.), radius=.3) for dx in (-.9, 0., .9)]
    for k in range(13):
        for track in group:
            track.x[1] = -2. - .5 * k
        memory.record(group, now=k * .5)
    assert 1 <= len(memory.lines) <= 3                 # one line per lane, not one per sighting
    columns = memory.columns()
    near = [c for c in columns if abs(c[1]) < .3 and abs(c[0] + 3.) < 1.]
    assert near and all(c[2] >= .6 for c in near) and all(c[3] < 1. < c[4] for c in near)
    assert max(c[1] for c in columns) == pytest.approx(-3. + at.WALKWAY_EXTEND_M, abs=.6)


def test_walkway_lines_follow_observed_travel_not_a_swinging_velocity():
    # A merged group's Kalman velocity swung sideways; the line follows where the track actually went.
    memory = at.WalkwayMemory()
    track = make_track((0., 0., 1.), (1., 1., 0.))     # velocity says 45 deg
    for k in range(6):
        track.x[:2] = (0., .3 * k)                     # it walks straight along +y
        memory.record([track], now=k * .3)
    (line,) = memory.lines.values()
    assert abs(math.cos(line['heading'])) < .05        # along y
    jumpy = make_track((5., 0., 1.), (0., 1., 0.))
    for k, x in enumerate((5., 5.6, 5., 5.6, 5.)):      # sideways jumps: not a straight path
        jumpy.x[:2] = (x, .3 * k)
        memory.record([jumpy], now=10. + k * .3)
    assert len(memory.lines) == 1


def test_walkway_lines_ignore_coasting_and_slow_tracks():
    memory = at.WalkwayMemory()
    coasting = make_track((0., 0., 1.), (1., 0., 0.))
    coasting.stamp, coasting.seen = 5., 3.             # unseen for 2 s: its velocity is a prediction
    memory.record([coasting, make_track((0., 4., 1.), (.1, 0., 0.))], now=5.)
    assert memory.lines == {} and memory.columns() == []


def test_a_car_half_in_view_is_tracked_as_moving():
    # The camera at the origin looks +x (36 deg half view); a 4.2 m car drives +y at 4 m/s with its side
    # face at x = 4.1 and is cut by the view's side for most of the window: only its leading end is its own
    # (2026-12-08). The camera sees the face, not the car's width.
    view = dict(origin=(0., 0.), heading=0., half_fov=math.radians(36.), max_range=8.)
    edge = 4.1 * math.tan(view['half_fov'])                   # y of the view's side at the face
    tracker, flags = at.Tracker(), []
    for k in range(10):
        t, front = k * .2, -4. + 4. * k * .2                     # leading end at y = front, moving +y
        low, high = max(front - 4.2, -edge), min(front, edge)
        if high - low < .6:
            continue
        points = slab_points(4.1, 4.4, low, high)
        tracker.update(at.cluster_points(points, voxel=.3, min_points=3, view=view), t)
        flags.append(any(track.moving() for track in tracker.tracks))
    assert len(tracker.tracks) == 1 and tracker.tracks[0].radius > at.MAX_OBJECT_RADIUS
    assert sum(flags) >= 3                                       # moving while it crosses the view


def test_scenery_revealed_at_the_side_of_a_turning_view_is_not_moving():
    # The drone yaws, so a long static wall comes into view from its far end; that end stays put.
    tracker = at.Tracker()
    for k in range(15):
        heading = math.radians(-50. + 3. * k)
        view = dict(origin=(0., 0.), heading=heading, half_fov=math.radians(36.), max_range=8.)
        edge_y = 4. * math.tan(heading + view['half_fov'])      # wall at x = 4 is seen up to the view's side
        points = slab_points(3.8, 4.2, -3., min(edge_y, 3.))
        tracker.update(at.cluster_points(points, voxel=.3, min_points=3, view=view), k * .1)
    big = [t for t in tracker.tracks if t.radius > at.MAX_OBJECT_RADIUS]
    assert big and not any(t.moving() for t in big)
