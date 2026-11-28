"""Supported short-block fixture for the mounted Harmonic F100 development test."""
import math
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


BLOCK = 'f100_short_block'
PICKUP = 'f100_pickup_cradle'
DELIVERY = 'f100_delivery_support'
FLANGE = 'pro630_link6'
WORLD = 'f100_mounted'


def pose_publisher(model, links=False):
    plugin = ET.SubElement(model, 'plugin', filename='gz-sim-pose-publisher-system',
                           name='gz::sim::systems::PosePublisher')
    for name, value in (('publish_link_pose', str(links).lower()), ('publish_model_pose', 'true'),
                        ('use_pose_vector_msg', 'true'), ('update_frequency', '50')):
        ET.SubElement(plugin, name).text = value


def box(name, center, orientation, dimensions, mass=None):
    sdf = ET.Element('sdf', version='1.11')
    model = ET.SubElement(sdf, 'model', name=name)
    ET.SubElement(model, 'static').text = str(mass is None).lower()
    angles = orientation.as_euler('xyz')
    ET.SubElement(model, 'pose').text = ' '.join(format(v, '.10g') for v in (*center, *angles))
    link = ET.SubElement(model, 'link', name='link')
    collision = ET.SubElement(link, 'collision', name='box')
    geometry = ET.SubElement(ET.SubElement(collision, 'geometry'), 'box')
    ET.SubElement(geometry, 'size').text = ' '.join(str(v) for v in dimensions)
    if name == DELIVERY:
        sensor = ET.SubElement(link, 'sensor', name='support', type='contact')
        ET.SubElement(sensor, 'always_on').text = 'true'
        ET.SubElement(sensor, 'update_rate').text = '50'
        ET.SubElement(ET.SubElement(sensor, 'contact'), 'collision').text = 'box'
    if mass is not None:
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass').text = str(mass)
        inertia = ET.SubElement(inertial, 'inertia')
        x, y, z = dimensions
        for axis, bounds in (('ixx', (y, z)), ('iyy', (x, z)), ('izz', (x, y))):
            ET.SubElement(inertia, axis).text = str(mass * sum(v * v for v in bounds) / 12)
        pose_publisher(model)
    return ET.tostring(sdf, encoding='unicode')


def pose(message):
    p, q = message.position, message.orientation
    position, quaternion = [p.x, p.y, p.z], [q.x, q.y, q.z, q.w]
    if not all(map(math.isfinite, position + quaternion)) or math.hypot(*quaternion) < .5:
        return None
    return np.asarray(position), Rotation.from_quat(quaternion)


def stamp(message):
    return message.header.stamp.sec + message.header.stamp.nsec * 1e-9


def contact_force(message, accepts_pair):
    forces = []
    for contact in message.contact:
        pair = contact.collision1.name, contact.collision2.name
        if accepts_pair(pair):
            for wrench in contact.wrench:
                force = wrench.body_1_wrench.force
                forces.append(math.hypot(force.x, force.y, force.z))
    return sum(force for force in forces if math.isfinite(force))


class MountedGraspFixture:
    def __init__(self, node, model, contact_suffixes, shaft, body_pose):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.contacts_pb2 import Contacts
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
        from gz.msgs10.pose_v_pb2 import Pose_V

        self.node, self.model, self.shaft = node, model, shaft
        self.robot = self.flange = self.block = self.delivery_contact = None
        self.forces = {}
        self.checkpoints = {}
        self.body_pose = body_pose
        self.boolean, self.entity, self.factory_v = Boolean, Entity, EntityFactory_V
        for topic, kind, callback in (
                (f'/model/{model}/pose', Pose_V, self.robot_pose),
                (f'/model/{BLOCK}/pose', Pose_V, self.block_pose),
                (f'/world/{WORLD}/model/{DELIVERY}/link/link/sensor/support/contact', Contacts, self.delivery_force),
                *((f'/world/{WORLD}/{suffix}', Contacts, self.reader(side, suffix))
                  for side, topics in contact_suffixes.items() for suffix in topics)):
            if not node.subscribe(kind, topic, callback):
                raise RuntimeError('Unable to subscribe to ' + topic)

    def robot_pose(self, message):
        for item in message.pose:
            if item.name not in (self.model, self.model + '::' + FLANGE):
                continue
            current = pose(item)
            if current is not None:
                if item.name == self.model:
                    self.robot = stamp(item), current
                else:
                    self.flange = stamp(item), current

    def block_pose(self, message):
        for item in message.pose:
            current = pose(item) if item.name == BLOCK else None
            if current is not None:
                self.block = stamp(item), current

    def reader(self, side, suffix):
        finger = f'{self.model}::pro630_gripper_{side}1::'
        payload = f'{BLOCK}::link::box'

        def pair_matches(pair):
            a, b = pair
            return (a == payload and b.startswith(finger)) or (b == payload and a.startswith(finger))

        def read(message):
            self.forces[side, suffix] = stamp(message), contact_force(message, pair_matches)
        return read

    def delivery_force(self, message):
        expected = {f'{BLOCK}::link::box', f'{DELIVERY}::link::box'}
        self.delivery_contact = stamp(message), contact_force(message, lambda pair: set(pair) == expected)

    def observation(self, sim):
        current = self.block
        position = current[1][0].tolist() if current is not None and abs(current[0]-sim) < .12 else None
        by_side = dict(left=0., right=0.)
        for (side, _), (when, force) in self.forces.copy().items():
            if abs(when-sim) < .075:
                by_side[side] += force
        support = self.delivery_contact
        support_force = support[1] if support is not None and abs(support[0]-sim) < .075 else 0.
        return dict(position=position, finger_link_force_n=by_side, support_force_n=support_force)

    def create(self, *models):
        message = self.factory_v()
        for model in models:
            message.data.add(sdf=model)
        success, response = self.node.request(f'/world/{WORLD}/create_multiple/blocking', message,
                                              self.factory_v, self.boolean, 2000)
        if not success or not response.data:
            raise RuntimeError('Gazebo failed to insert the supported grasp fixture')

    def remove_cradle(self):
        message = self.entity(name=PICKUP, type=self.entity.MODEL)
        success, response = self.node.request(f'/world/{WORLD}/remove/blocking', message, self.entity, self.boolean, 2000)
        if not success or not response.data:
            raise RuntimeError('Gazebo failed to remove the pickup cradle')

    def commands(self, elapsed, sim, measured):
        data = self.observation(sim)
        if elapsed >= 4.5 and 'placed' not in self.checkpoints:
            if self.robot is None or self.flange is None or min(self.robot[0], self.flange[0]) < sim-.12:
                raise RuntimeError('The mounted flange pose is missing or stale')
            if measured[self.shaft][0] < .55:
                raise RuntimeError('The shaft did not settle open before block insertion')
            p, root = self.robot[1]
            flange_p, flange_r = self.flange[1]
            rotation = root * flange_r
            center = p + root.apply(flange_p) + rotation.apply([.187, .0001, .00022])
            alignment = rotation * Rotation.from_euler('xyz', [3.14043, -.377635, 1.574318])
            cradle = center + alignment.apply([0., .026, -.0305])
            self.create(box(PICKUP, cradle, alignment, (.018, .025, .020)),
                        box(BLOCK, center, alignment, (.04, .09, .04), .04))
            self.checkpoints['placed'] = dict(position=center.tolist(), orientation=alignment.as_quat().tolist())
        if elapsed >= 9. and 'unsupported' not in self.checkpoints:
            if data['position'] is None or min(data['finger_link_force_n'].values()) < .20:
                raise RuntimeError('Both finger links must load the selected block before removing its support')
            self.remove_cradle()
            self.checkpoints['unsupported'] = data
        if elapsed >= 11.5 and 'held' not in self.checkpoints:
            held = self.checkpoints['unsupported']['position']
            if (data['position'] is None or math.dist(held, data['position']) > .008
                    or min(data['finger_link_force_n'].values()) < .20):
                raise RuntimeError('The loaded block did not stay between both fingers after support removal')
            self.checkpoints['held'] = dict(data, body=self.body_pose()[:3])
        if elapsed >= 17. and 'delivered' not in self.checkpoints:
            if data['position'] is None or min(data['finger_link_force_n'].values()) < .20:
                raise RuntimeError('The block lost physical finger contact during the loaded drive')
            initial = self.checkpoints['held']
            movement = np.asarray(self.body_pose()[:3]) - initial['body']
            object_movement = np.asarray(data['position']) - initial['position']
            if np.linalg.norm(movement[:2]) < .12 or np.linalg.norm(object_movement-movement) > .02:
                raise RuntimeError('The independent body and payload did not move together under load')
            center, rotation = self.block[1]
            corners = [[x, y, z] for x in (-.02, .02) for y in (-.045, .045) for z in (-.02, .02)]
            z = center[2] + rotation.apply(corners)[:, 2].min()
            self.create(box(DELIVERY, [*center[:2], z-.025], Rotation.identity(), (.13, .15, .04)))
            self.checkpoints['delivered'] = dict(data, body=self.body_pose()[:3], support_top_m=z-.005)
        return (.58 if elapsed < 6. or elapsed >= 19. else .45,
                .06 if 12. <= elapsed < 16. else 0., 0.)

    def result(self, trace):
        carried = [row['payload'] for row in trace if 12.5 <= row['sim_s'] <= 16.]
        if len(carried) < 30 or any(row['position'] is None or min(row['finger_link_force_n'].values()) < .20
                                   for row in carried):
            return dict(passed=False, stages=self.checkpoints, samples=len(trace),
                        error='Sustained bilateral contact was not observed throughout the loaded drive')
        release = [row['payload'] for row in trace if 23. <= row['sim_s'] <= 25. and row['payload']['position'] is not None]
        delivered = self.checkpoints['delivered']
        if len(release) >= 20:
            reference = release[0]['position']
            drift = max(math.dist(reference, row['position']) for row in release)
            fingertips = max(max(row['finger_link_force_n'].values()) for row in release)
            support_force = min(row['support_force_n'] for row in release)
            if (drift < .005 and fingertips < .10 and support_force > .05
                    and .015 < reference[2]-delivered['support_top_m'] < .043
                    and math.dist(reference[:2], delivered['position'][:2]) < .025):
                return dict(passed=True, stages=self.checkpoints, release_drift_m=drift, release_position=reference,
                            samples=len(trace), latest_finger_link_force_n=fingertips,
                            minimum_release_support_force_n=support_force,
                            minimum_carry_finger_link_force_n=min(min(row['finger_link_force_n'].values())
                                                                 for row in carried))
        return dict(passed=False, stages=self.checkpoints, samples=len(trace),
                    error='The object did not meet the supported release and finger-unload checks')
