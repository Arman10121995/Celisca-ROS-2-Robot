"""Scripted SDF actors as moving bodies for every backend (R6.2, V2/V9).

Gazebo animates an ``<actor>`` from its ``<script><trajectory><waypoint>``
list; robot_lab::ActorColliders moves a collision stand-in along the same
pose. MuJoCo, PyBullet and Isaac know nothing of actors, so a walking
person in a world was invisible to their robots. This module reads the
actors of a world and gives each one's pose at a simulation time, so a
backend only has to move a body: a MuJoCo mocap body, a PyBullet or Isaac
kinematic body.

The pose follows ign-gazebo6 (``ActorTrajectoryAt`` with
``common::TrajectoryInfo``): trajectories run back to back after
``delay_start``, loop or hold at the end, and within one trajectory the
position is the ignition-math Hermite spline through the waypoints with
Catmull-Rom tangents scaled by ``1 - tension``, and the heading is its
rotation spline (squad). Both match ignition-common4 to numerical precision,
including the spline's overshoot past a waypoint where an actor pauses.

The stand-in shapes are the ones gazebo.launch.py gives Gazebo's colliders.
No ROS or simulator dependency.
"""
import math
import xml.etree.ElementTree as ET

# (half-height, ('box', [sx, sy, sz]) | ('cylinder', [radius, length]), mass)
# The lab's traffic vehicles are a 4.4 x 1.8 x 1.5 m box skin with the root
# on the ground; people are about 1.7 m tall and 0.5 m across.
COLLIDERS = {
    'vehicle': (.75, ('box', [4.4, 1.8, 1.5]), 1500.),
    'person': (.85, ('cylinder', [.25, 1.7]), 80.),
    'other': (.5, ('cylinder', [.3, 1.]), 50.),
}


def actor_kind(actor):
    """'vehicle', 'person' or 'other' from an <actor> element's skin and name."""
    skin = (actor.findtext('skin/filename') or '').lower()
    name = (actor.get('name') or '').lower()
    if 'vehicle' in skin or name.startswith(('vehicle', 'car', 'truck', 'bus')):
        return 'vehicle'
    if any(word in skin for word in ('walk', 'person', 'human', 'stand', 'talk', 'run')) or \
            name.startswith(('person', 'walker', 'actor', 'pedestrian')):
        return 'person'
    return 'other'


def collider_geometry_sdf(kind):
    """The SDF <geometry> body of a kind's stand-in."""
    shape, size = COLLIDERS[kind][1]
    if shape == 'box':
        return '<box><size>%g %g %g</size></box>' % tuple(size)
    return '<cylinder><radius>%g</radius><length>%g</length></cylinder>' % tuple(size)


def _pose(text):
    values = [float(v) for v in (text or '').split()] + [0.] * 6
    return values[:6]


def extract_actors(world_path):
    """Waypoint-scripted actors of a world, in file order.

    Each is a dict: name, kind, half_height, shape ('box' | 'cylinder'),
    size, mass, origin [x, y, z, roll, pitch, yaw] (the actor's <pose>),
    loop, delay_start and trajectories, each {'tension', 'waypoints':
    [(time, [x, y, z, roll, pitch, yaw]), ...]} sorted by time. Classic
    <animation><script><control> actors are left out: Fortress does not move
    them either.
    """
    root = ET.parse(world_path).getroot()
    world = root.find('world')
    if world is None:
        world = root
    actors = []
    for actor in world.findall('actor'):
        script = actor.find('script')
        if script is None or script.find('trajectory/waypoint') is None:
            continue
        trajectories = []
        for trajectory in script.findall('trajectory'):
            # Gazebo keys waypoints by whole milliseconds; a repeated time keeps the last.
            points = {}
            for waypoint in trajectory.findall('waypoint'):
                points[int(float(waypoint.findtext('time') or 0.) * 1000)] = _pose(waypoint.findtext('pose'))
            trajectories.append(dict(tension=float(trajectory.get('tension') or 0.),
                                     waypoints=[(ms / 1000., pose) for ms, pose in sorted(points.items())]))
        kind = actor_kind(actor)
        half, (shape, size), mass = COLLIDERS[kind]
        loop = (script.findtext('loop') or 'true').strip().lower() not in ('false', '0')
        actors.append(dict(name=actor.get('name', 'actor'), kind=kind, half_height=half, shape=shape,
                           size=list(size), mass=mass, origin=_pose(actor.findtext('pose')), loop=loop,
                           delay_start=float(script.findtext('delay_start') or 0.),
                           trajectories=trajectories))
    return actors


def _tangents(points, tension):
    """ignition::math::Spline::RecalcTangents (Catmull-Rom scaled by 1 - tension)."""
    n, scale = len(points), .5 * (1. - tension)
    diff = lambda a, b: [scale * (u - v) for u, v in zip(a, b)]  # noqa: E731
    if points[0] == points[-1]:
        first = diff(points[1], points[n - 2])
        tangents = [first] + [None] * (n - 2) + [first]
    else:
        tangents = [diff(points[1], points[0])] + [None] * (n - 2) + [diff(points[-1], points[-2])]
    for i in range(1, n - 1):
        tangents[i] = diff(points[i + 1], points[i - 1])
    return tangents


def _q_yaw(yaw):
    return (math.cos(yaw / 2.), 0., 0., math.sin(yaw / 2.))


def _q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def _q_inverse(q):
    norm = sum(v * v for v in q)
    return (q[0] / norm, -q[1] / norm, -q[2] / norm, -q[3] / norm)


def _q_log(q):
    if abs(q[0]) < 1.:
        angle = math.acos(q[0])
        sine = math.sin(angle)
        if abs(sine) >= 1e-3:
            return (0., *(angle / sine * v for v in q[1:]))
    return (0., *q[1:])


def _q_exp(q):
    angle = math.sqrt(sum(v * v for v in q[1:]))
    sine = math.sin(angle)
    scale = sine / angle if abs(sine) >= 1e-3 else 1.
    return (math.cos(angle), *(scale * v for v in q[1:]))


def _q_slerp(t, p, q, shortest=False):
    cosine = sum(u * v for u, v in zip(p, q))
    if cosine < 0. and shortest:
        cosine, q = -cosine, tuple(-v for v in q)
    if abs(cosine) < 1. - 1e-3:
        sine = math.sqrt(1. - cosine * cosine)
        angle = math.atan2(sine, cosine)
        a, b = math.sin((1. - t) * angle) / sine, math.sin(t * angle) / sine
        return tuple(a * u + b * v for u, v in zip(p, q))
    mixed = [(1. - t) * u + t * v for u, v in zip(p, q)]
    norm = math.sqrt(sum(v * v for v in mixed))
    return tuple(v / norm for v in mixed)


def _rotation_tangents(points):
    """ignition::math::RotationSpline::RecalcTangents (Shoemake squad)."""
    n, closed = len(points), points[0] == points[-1]
    tangents = []
    for i, p in enumerate(points):
        inverse = _q_inverse(p)
        log = lambda q: _q_log(_q_mul(inverse, q))  # noqa: E731
        if i == 0:
            part1, part2 = log(points[1]), log(points[n - 2] if closed else p)
        elif i == n - 1:
            part1, part2 = log(points[1] if closed else p), log(points[i - 1])
        else:
            part1, part2 = log(points[i + 1]), log(points[i - 1])
        tangents.append(_q_mul(p, _q_exp(tuple(-.25 * (u + v) for u, v in zip(part1, part2)))))
    return tangents


def _hermite(p0, p1, m0, m1, s):
    s2, s3 = s * s, s * s * s
    a, b, c, d = 2 * s3 - 3 * s2 + 1, -2 * s3 + 3 * s2, s3 - 2 * s2 + s, s3 - s2
    return [a * u + b * v + c * w + d * x for u, v, w, x in zip(p0, p1, m0, m1)]


class _Segment:
    def __init__(self, trajectory):
        self.times = [t - trajectory['waypoints'][0][0] for t, _ in trajectory['waypoints']]
        self.points = [pose[:3] for _, pose in trajectory['waypoints']]
        self.yaws = [pose[5] for _, pose in trajectory['waypoints']]
        self.duration = self.times[-1]
        self.tangents = _tangents(self.points, trajectory['tension']) if len(self.points) >= 2 else None
        self.rotations = [_q_yaw(yaw) for yaw in self.yaws]
        self.spins = _rotation_tangents(self.rotations) if len(self.points) >= 2 else None

    def at(self, tau):
        if self.tangents is None or self.duration <= 0.:
            return self.points[0], self.yaws[0]
        tau = min(max(tau, 0.), self.duration)
        i = max(k for k in range(len(self.times) - 1) if self.times[k] <= tau)
        span = self.times[i + 1] - self.times[i]
        s = (tau - self.times[i]) / span if span > 0. else 0.
        position = _hermite(self.points[i], self.points[i + 1], self.tangents[i], self.tangents[i + 1], s)
        # Quaternion::Squad(t, p, a, b, q, shortest path)
        rotation = _q_slerp(2. * s * (1. - s),
                            _q_slerp(s, self.rotations[i], self.rotations[i + 1], True),
                            _q_slerp(s, self.spins[i], self.spins[i + 1]))
        w, x, y, z = rotation
        return position, math.atan2(2. * (w * z + x * y), 1. - 2. * (y * y + z * z))


class ActorTrack:
    """The pose of one actor's stand-in over simulation time."""

    def __init__(self, actor):
        self.actor = actor
        self.segments = [_Segment(t) for t in actor['trajectories'] if t['waypoints']]
        self.starts, start = [], actor['delay_start']
        for segment in self.segments:
            self.starts.append(start)
            start += segment.duration
        self.end = start

    def pose(self, t):
        """(x, y, z, yaw) of the stand-in's centre at time t, or None before delay_start.

        z is the stand-in's half height: like Gazebo's collider it stays on the
        ground at its authored height rather than following the waypoint z.
        """
        if not self.segments or t < self.starts[0]:
            return None
        if self.actor['loop'] and self.end > self.starts[0]:
            period = self.end - self.starts[0]
            if t > self.end:
                t = self.starts[0] + (t - self.starts[0]) % period
        t = min(t, self.end)
        index = max(i for i, start in enumerate(self.starts) if start <= t)
        (x, y, _), yaw = self.segments[index].at(t - self.starts[index])
        ox, oy, _, _, _, oyaw = self.actor['origin']
        c, s = math.cos(oyaw), math.sin(oyaw)
        return (ox + c * x - s * y, oy + s * x + c * y, self.actor['half_height'],
                math.atan2(math.sin(oyaw + yaw), math.cos(oyaw + yaw)))


def actor_tracks(world_path):
    """ActorTrack per waypoint actor of a world file; [] for none or no file."""
    import os
    if not world_path or not os.path.isfile(str(world_path)) or \
            os.path.splitext(str(world_path))[1].lower() not in ('.world', '.sdf'):
        return []
    return [ActorTrack(actor) for actor in extract_actors(str(world_path))]
