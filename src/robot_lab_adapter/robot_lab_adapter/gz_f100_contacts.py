"""Read exact pad/payload contact pairs from Harmonic's stock Featherstone engine."""
from collections import deque
import math
import time

from robot_lab_utils.urdf_contact import pad_centers

SIDES = ('left', 'right')


def normal_force(contact):
    # Gazebo Physics 7 Featherstone supplies the world normal times the
    # applied impulse divided by the simulation step. It omits friction.
    total = 0.
    for wrench in contact.wrench:
        force = wrench.body_1_wrench.force
        magnitude = math.hypot(force.x, force.y, force.z)
        if not math.isfinite(magnitude):
            return 0.
        total += magnitude
    return total if math.isfinite(total) else 0.


class PadFrames:
    """Join two pressure samples and a moving frame at the exact same Gazebo tick."""

    def __init__(self, pads):
        self.links = {side: pad['collision'].split('::')[-2] for side, pad in pads.items()}
        self.model = pads['left']['collision'].split('::')[0]
        self.names = {self.model, *self.links.values()}
        self.clear()

    def clear(self):
        # Independent transport callbacks can arrive in either order. The
        # queues retain only short histories of numbers, never full scenes.
        self.history = {key: deque(maxlen=80) for key in (*SIDES, 'poses')}

    def receive(self, message):
        frames = {}
        for pose in message.pose:
            if pose.name not in self.names:
                continue
            p, q = pose.position, pose.orientation
            xyz, quat = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
            if (pose.name in frames or not all(map(math.isfinite, xyz))
                    or not .99 <= math.hypot(*quat) <= 1.01):
                return
            frames[pose.name] = (xyz, quat)
        if frames.keys() == self.names:
            self.add('poses', message.header.stamp, frames)

    def add(self, key, stamp, data):
        self.history[key].append((stamp.sec * 10**9 + stamp.nsec, time.monotonic(), data))

    def latest(self, now, sim, forces):
        from scipy.spatial.transform import Rotation

        if not all(self.history.values()) or not any(all(loads.values()) for loads in forces.values()):
            return {}
        live = {k: {t: value for t, received, value in queue.copy()
                    if now - received < .35 and abs(t * 1e-9 - sim) < .075}
                for k, queue in self.history.items()}
        stamp = max(live['left'].keys() & live['right'].keys() & live['poses'].keys(), default=None)
        if stamp is None:
            return {}
        frames = live['poses'][stamp]
        base, orientation = frames[self.model]
        inverse = Rotation.from_quat(orientation).inv()
        points = []
        for side, link in self.links.items():
            offset, local = frames[link]
            to_link = Rotation.from_quat(local).inv()
            for name, load, point in live[side][stamp]:
                if all(forces[name].values()):
                    model_point = inverse.apply([v - b for v, b in zip(point, base)])
                    points.append((name, side, load, to_link.apply(model_point - offset)))
        centers = pad_centers(points)
        return dict(pad_center_m=centers, pad_center_stamp_s=stamp * 1e-9) if centers else {}


class PadNormalForces:
    """Independent exact collisions, with a bounded lifetime for held contact data."""

    def __init__(self, transport, world, pads, payload_collisions):
        from gz.msgs10.contacts_pb2 import Contacts

        if set(pads) != set(SIDES) or len({pad['collision'] for pad in pads.values()}) != len(SIDES):
            raise ValueError('Two distinct scoped pad collisions are required')
        self.payloads = {collision: name for name, collision in payload_collisions.items()}
        self.samples = {}
        self.frames = PadFrames(pads)
        self.topics = []
        self.transport = transport
        for side in SIDES:
            pad = pads[side]
            topic = f'/world/{world}/{pad["topic_suffix"]}'
            if not transport.subscribe(Contacts, topic, self.reader(side, pad['collision'])):
                self.close()
                raise RuntimeError(f'Cannot subscribe to Gazebo pad contacts on {topic}')
            self.topics.append(topic)

    def reader(self, side, pad_collision):
        def receive(message):
            stamp = message.header.stamp
            measured, points, incomplete = {}, [], set()
            for contact in message.contact:
                first, second = contact.collision1.name, contact.collision2.name
                if pad_collision not in (first, second):
                    continue
                name = self.payloads.get(second if first == pad_collision else first)
                if name is not None:
                    load = normal_force(contact)
                    measured[name] = measured.get(name, 0.) + load
                    if load <= 0.:
                        continue
                    positions = getattr(contact, 'position', ())
                    if len(positions) != len(contact.wrench):
                        incomplete.add(name)
                        continue
                    for p, wrench in zip(positions, contact.wrench):
                        f = wrench.body_1_wrench.force
                        if not all(map(math.isfinite, (p.x, p.y, p.z))):
                            incomplete.add(name)
                        else:
                            points.append((name, math.hypot(f.x, f.y, f.z), (p.x, p.y, p.z)))
            if points:
                self.frames.add(side, stamp, [pt for pt in points if pt[0] not in incomplete])
            self.samples[side] = time.monotonic(), stamp.sec + stamp.nsec * 1e-9, measured
        return receive

    def read(self, sim):
        # Contact sensors send no packet on a no-contact tick. Old impulses
        # must expire against the independent, advancing simulation clock.
        now = time.monotonic()
        forces = {name: dict.fromkeys(SIDES, 0.) for name in self.payloads.values()}
        for side, (received, when, measured) in self.samples.copy().items():
            if now - received < .35 and abs(when - sim) < .075:
                for name, load in measured.items():
                    if math.isfinite(load):
                        forces[name][side] = load
        paired = self.frames.latest(now, sim, forces)
        return {'sim_time_s': sim, 'normal_force_n': forces, **paired}

    def clear(self):
        self.samples.clear()
        self.frames.clear()

    def close(self):
        for topic in self.topics:
            self.transport.unsubscribe(topic)
