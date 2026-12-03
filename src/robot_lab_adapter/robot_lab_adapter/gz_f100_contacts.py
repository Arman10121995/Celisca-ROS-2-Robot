"""Read exact pad/payload contact pairs from Harmonic's stock Featherstone engine."""
import math
import time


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


class PadNormalForces:
    """Independent exact collisions, with a bounded lifetime for held contact data."""

    def __init__(self, transport, world, pads, payload_collisions):
        from gz.msgs10.contacts_pb2 import Contacts

        if set(pads) != set(SIDES) or len({pad['collision'] for pad in pads.values()}) != len(SIDES):
            raise ValueError('Two distinct scoped pad collisions are required')
        self.payloads = {collision: name for name, collision in payload_collisions.items()}
        self.samples = {}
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
            measured = {}
            for contact in message.contact:
                first, second = contact.collision1.name, contact.collision2.name
                if pad_collision not in (first, second):
                    continue
                name = self.payloads.get(second if first == pad_collision else first)
                if name is not None:
                    measured[name] = measured.get(name, 0.) + normal_force(contact)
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
        return {'sim_time_s': sim, 'normal_force_n': forces}

    def clear(self):
        self.samples.clear()

    def close(self):
        for topic in self.topics:
            self.transport.unsubscribe(topic)
