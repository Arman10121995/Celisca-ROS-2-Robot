"""One robot at a time in a lift's landings and car (V7, 2026-12-07).

A facility lift is boarded and left through the same landing lane on each
floor. With two robots, RMF parked the one waiting for the lift on that lane,
and the passenger arriving in the car could not get out (4 deadlocks in 4
runs, docs/status/evidence/v7-lift-turns-2026-12-07). The gate treats the car
and every floor's landing zone (within ``radius`` of the floor's exit pose) as
one resource: a member may enter a landing zone only while no other member is
in the car or in any landing zone. Members already inside, or in the car, are
never held, so whoever holds the lift can always leave. A held member waits
where it is, outside every zone.
"""
import math

LANDING_RADIUS_M = 1.5
DEFAULT_CAR_AREA = (2.8, 5.2, -1.2, 1.2)


def in_area(area, row):
    x0, x1, y0, y1 = area
    return x0 <= row['x'] <= x1 and y0 <= row['y'] <= y1


def in_landing(exits, floor, row, radius=LANDING_RADIUS_M):
    exit_pose = exits.get(floor)
    return exit_pose is not None and math.hypot(row['x'] - exit_pose['x'], row['y'] - exit_pose['y']) <= radius


def landing_wait(exits, car_area, me, my_floor, goal, goal_floor, others, radius=LANDING_RADIUS_M):
    """Why ``me`` must not start toward ``goal`` yet, or None.

    ``exits`` is {floor: exit pose}; ``me``/``goal`` and each ``others``
    value are {'x', 'y'} rows; ``others`` is {name: (row, floor)}.
    """
    if me is None or in_area(car_area, me) or in_landing(exits, my_floor, me, radius):
        return None                      # already holding the lift system: always free to leave
    if not in_landing(exits, goal_floor, goal, radius):
        return None                      # not entering a landing zone
    for name, (row, floor) in sorted(others.items()):
        if row is None:
            continue
        if in_area(car_area, row):
            return 'Waiting off the lift landing: %s is in the car' % name
        if in_landing(exits, floor, row, radius):
            return 'Waiting off the lift landing: %s is at the %s landing' % (name, floor)
    return None


START_SKIP_M = .2


def leading_reached(positions, floors, position, robot_floor, keep=(), radius=START_SKIP_M):
    """How many of a new RMF path's first waypoints the robot already stands on.

    RMF starts a replanned path with the robot's own position (an interpolated
    waypoint without a graph index) and then the vertex it stands on. Driving
    to that vertex again turned MOLAR about on the narrow L1 landing, and the
    scan guard stopped it against the lift wall (2026-12-08). Leading
    waypoints within ``radius`` of ``position`` on the robot's floor count as
    reached; ``keep`` holds indices that must still be driven (lift turns).
    The last waypoint is always driven.
    """
    if position is None:
        return 0
    count = 0
    for index, (point, floor) in enumerate(zip(positions[:-1], floors[:-1])):
        if (index in keep or floor not in (None, robot_floor)
                or math.hypot(point[0] - position[0], point[1] - position[1]) >= radius):
            break
        count += 1
    return count
