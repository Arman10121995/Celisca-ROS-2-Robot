"""Actor poses for the non-Gazebo backends match Gazebo's trajectory library."""
import math

import pytest

from robot_lab_utils.actor_motion import ActorTrack, actor_tracks, extract_actors

# ignition-common4 TrajectoryInfo / PoseAnimation output (t, x, y, yaw) for
# these waypoints, from a C++ program linked against the installed library.
WALK = [(0, [0, -6, 0, 0, 0, 1.5708]), (6, [0, 6, 0, 0, 0, 1.5708]), (7, [0, 6, 0, 0, 0, 4.7124]),
        (13, [0, -6, 0, 0, 0, 4.7124]), (14, [0, -6, 0, 0, 0, 1.5708])]
WALK_REFERENCE = [
    (0, 0.000000, -6.000000, 1.570800),
    (1, 0.000000, -4.555560, 1.352630),
    (2, 0.000000, -2.444440, 1.221730),
    (3, 0.000000, 0.000000, 1.178100),
    (4, 0.000000, 2.444440, 1.221730),
    (5, 0.000000, 4.555560, 1.352630),
    (6, 0.000000, 6.000000, 1.570800),
    (7, 0.000000, 6.000000, -1.570790),
    (8, 0.000000, 4.555560, -1.352620),
    (9, 0.000000, 2.444440, -1.221720),
    (10, 0.000000, 0.000000, -1.178090),
    (11, 0.000000, -2.444440, -1.221720),
    (12, 0.000000, -4.555560, -1.352620),
    (13, 0.000000, -6.000000, -1.570790),
    (14, 0.000000, -6.000000, 1.570800),
]
TENSED = [(0, [-5, -6.5, 0, 0, 0, 0]), (4, [-1, -6, 0, 0, 0, .4]), (12, [5, -6.5, 0, 0, 0, 0]),
          (13, [5, -6.5, 0, 0, 0, 3.14159]), (25, [-5, -6.5, 0, 0, 0, 3.14159]), (26, [-5, -6.5, 0, 0, 0, 0])]
TENSED_REFERENCE = [
    (0, -5.000000, -6.500000, 0.000000),
    (1.3, -4.049350, -6.349980, -0.103697),
    (2.6, -2.533090, -6.126940, 0.178150),
    (3.9, -1.089700, -6.000820, 0.398427),
    (5.2, -0.296350, -6.027030, 0.349483),
    (6.5, 0.767578, -6.104220, 0.215193),
    (7.8, 1.984660, -6.210540, 0.052612),
    (9.1, 3.190130, -6.324740, -0.082369),
    (10.4, 4.219200, -6.425600, -0.133862),
    (11.7, 4.907100, -6.491860, -0.045976),
    (13, 5.000000, -6.500000, 3.141590),
    (14.3, 4.408510, -6.500000, -2.989860),
    (15.6, 3.458480, -6.500000, -2.875000),
    (16.9, 2.249080, -6.500000, -2.797000),
    (18.2, 0.879481, -6.500000, -2.755880),
    (19.5, -0.551143, -6.500000, -2.751620),
    (20.8, -1.943630, -6.500000, -2.784240),
    (22.1, -3.198790, -6.500000, -2.853730),
    (23.4, -4.217480, -6.500000, -2.960080),
    (24.7, -4.900520, -6.500000, -3.103310),
    (26, -5.000000, -6.500000, 0.000000),
]


def track(waypoints, tension=0., delay=0., loop=True, origin=(0.,) * 6):
    return ActorTrack(dict(trajectories=[dict(tension=tension, waypoints=waypoints)], delay_start=delay,
                           loop=loop, origin=list(origin), half_height=.85))


def angle(a, b):
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


@pytest.mark.parametrize('waypoints,tension,reference', [(WALK, 0., WALK_REFERENCE),
                                                         (TENSED, .3, TENSED_REFERENCE)])
def test_matches_gazebo(waypoints, tension, reference):
    actor = track(waypoints, tension)
    for t, x, y, yaw in reference:
        px, py, pz, pyaw = actor.pose(t)
        assert math.hypot(px - x, py - y) < 1e-4 and angle(pyaw, yaw) < 1e-4, t
        assert pz == .85


def test_delay_loop_and_hold():
    looped = track(WALK, delay=2.)
    assert looped.pose(1.9) is None
    assert looped.pose(2. + 3.) == pytest.approx(looped.pose(2. + 14. + 3.))
    held = track(WALK, loop=False)
    assert held.pose(40.)[:2] == pytest.approx((0., -6.))


def test_actor_origin_rotates_and_moves_the_path():
    actor = track(WALK, origin=(1., 2., 0., 0., 0., math.pi / 2))
    x, y, _, yaw = actor.pose(0.)
    assert (x, y) == pytest.approx((7., 2.), abs=1e-4)      # (0, -6) turned 90 degrees, then moved
    assert angle(yaw, math.pi) < 1e-3


def test_extracts_waypoint_actors_only(tmp_path):
    world = tmp_path / 'w.world'
    world.write_text('''<sdf version="1.9"><world name="w">
      <actor name="walker_0"><pose>0 0 0 0 0 0</pose><skin><filename>walk.dae</filename></skin>
        <script><loop>false</loop><delay_start>1.5</delay_start><trajectory id="0" type="walk" tension="1">
          <waypoint><time>0</time><pose>0 0 0 0 0 0</pose></waypoint>
          <waypoint><time>2</time><pose>2 0 0 0 0 0</pose></waypoint></trajectory></script></actor>
      <actor name="car_1"><script><trajectory id="0" type="d">
          <waypoint><time>0</time><pose>0 0 0 0 0 0</pose></waypoint>
          <waypoint><time>1</time><pose>1 0 0 0 0 0</pose></waypoint></trajectory></script></actor>
      <actor name="moving_box"><animation name="m"><script><trajectory id="0" type="sin">
          <control><time>0</time><pose>0 0 0 0 0 0</pose></control></trajectory></script></animation></actor>
    </world></sdf>''')
    walker, car = extract_actors(str(world))
    assert (walker['kind'], walker['shape'], walker['size'], walker['loop'], walker['delay_start']) == \
        ('person', 'cylinder', [.25, 1.7], False, 1.5)
    assert walker['trajectories'][0]['tension'] == 1.
    assert (car['kind'], car['shape']) == ('vehicle', 'box')
    tracks = actor_tracks(str(world))
    assert len(tracks) == 2 and tracks[0].pose(1.5 + 1.)[:2] == pytest.approx((1., 0.))
    assert actor_tracks(str(tmp_path / 'missing.world')) == []
