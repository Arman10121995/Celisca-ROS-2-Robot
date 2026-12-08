from robot_lab_utils.fleet_landing_gate import landing_wait

EXITS = {'L0': dict(x=2.1, y=0.0), 'L1': dict(x=2.1, y=0.0)}
CAR = (2.8, 5.2, -1.2, 1.2)
LANDING = dict(x=1.75, y=0.0)
AWAY = dict(x=-2.0, y=1.0)


def wait(me, goal, others, my_floor='L0', goal_floor='L0'):
    return landing_wait(EXITS, CAR, me, my_floor, goal, goal_floor, others)


def test_a_lone_robot_or_a_goal_elsewhere_is_never_held():
    assert wait(AWAY, LANDING, {}) is None
    assert wait(AWAY, dict(x=-1.0, y=2.0), {'molar': (dict(x=3.9, y=0.0), 'L0')}) is None


def test_entering_a_landing_waits_for_the_car_and_every_landing():
    assert 'in the car' in wait(AWAY, LANDING, {'molar': (dict(x=3.9, y=0.0), 'L1')})
    # The passenger waiting at the L1 landing holds the lift system for the L0 robot too.
    assert 'L1 landing' in wait(AWAY, LANDING, {'molar': (dict(x=2.1, y=0.0), 'L1')})
    assert wait(AWAY, LANDING, {'molar': (dict(x=1.5, y=-2.5), 'L0')}) is None     # parked off the lane


def test_whoever_holds_the_lift_can_always_leave():
    bravo_waiting = {'bravo': (dict(x=1.75, y=0.0), 'L0')}
    assert wait(dict(x=3.9, y=0.0), dict(x=2.1, y=0.0), bravo_waiting) is None      # in the car
    assert wait(dict(x=2.1, y=0.0), LANDING, bravo_waiting, 'L1', 'L1') is None      # already at a landing


def test_missing_rows_are_ignored():
    assert wait(None, LANDING, {'molar': (dict(x=3.9, y=0.0), 'L0')}) is None
    assert wait(AWAY, LANDING, {'molar': (None, 'L0')}) is None


def test_a_replanned_path_skips_the_start_point_and_the_vertex_the_robot_stands_on():
    from robot_lab_utils.fleet_landing_gate import leading_reached
    here = (2.04, -0.02, 3.12)
    # RMF's interpolated start, the L1 landing vertex, then the lane toward the lift.
    path = [(2.04, -0.02, 3.12), (2.1, 0.0, 3.14), (1.75, 0.0, 3.14), (1.75, 0.0, 0.0)]
    floors = [None, 'L1', 'L1', 'L1']
    assert leading_reached(path, floors, here, 'L1') == 2
    assert leading_reached(path, floors, here, 'L0') == 1          # the vertex is on another floor
    assert leading_reached(path, floors, here, 'L1', keep={1}) == 1  # a lift turn is still driven
    assert leading_reached(path, floors, None, 'L1') == 0
    assert leading_reached(path[:2], floors[:2], here, 'L1') == 1    # the final waypoint is always driven
    assert leading_reached(path, floors, (0.0, 0.0, 0.0), 'L1') == 0
