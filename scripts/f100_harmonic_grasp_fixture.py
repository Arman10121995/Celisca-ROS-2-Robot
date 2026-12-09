"""Supported short-block fixture for the mounted Harmonic F100 development test."""
import math
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from robot_lab_adapter.gz_f100_contacts import PadNormalForces, normal_force


BLOCK = 'f100_short_block'
PICKUP = 'f100_pickup_cradle'
DELIVERY = 'f100_delivery_support'
FLANGE = 'pro630_link6'
WORLD = 'f100_mounted'
BLOCK_POSE = '/robot_lab/f100_fixture/block_odometry'


class FlangeOffset:
    """Source flange transform from the observed mounted arm joints."""

    def __init__(self, description):
        joints = {joint.find('child').get('link'): joint for joint in ET.parse(description).findall('joint')}
        link, chain = FLANGE, []
        while link != 'base_footprint':
            joint = joints[link]
            origin = joint.find('origin')
            xyz = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            rotation = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy', '0 0 0'), sep=' '))
            axis = None
            if joint.get('type') == 'revolute':
                axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
                axis /= np.linalg.norm(axis)
            elif joint.get('type') != 'fixed':
                raise ValueError('Unexpected joint on the source F100 flange chain')
            chain.append((joint.get('name'), xyz, rotation, axis))
            link = joint.find('parent').get('link')
        self.chain = tuple(reversed(chain))

    def resolve(self, body, measured):
        position, rotation = np.asarray(body[:3]), Rotation.from_quat(body[3:])
        for name, xyz, origin, axis in self.chain:
            position = position + rotation.apply(xyz)
            rotation *= origin
            if axis is not None:
                rotation *= Rotation.from_rotvec(axis * measured[name][0])
        return position, rotation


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
        plugin = ET.SubElement(model, 'plugin', filename='gz-sim-odometry-publisher-system',
                               name='gz::sim::systems::OdometryPublisher')
        for key, value in (('odom_topic', BLOCK_POSE), ('odom_publish_frequency', '50'), ('dimensions', '3')):
            ET.SubElement(plugin, key).text = value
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
    return sum(normal_force(contact) for contact in message.contact
               if accepts_pair((contact.collision1.name, contact.collision2.name)))


class MountedGraspFixture:
    def __init__(self, node, model, contact_suffixes, shaft, body_pose, description, pad_sensors=None,
                 *, closed_angle=.45):
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.contacts_pb2 import Contacts
        from gz.msgs10.entity_pb2 import Entity
        from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
        from gz.msgs10.odometry_pb2 import Odometry

        self.node, self.model, self.shaft = node, model, shaft
        self.closed_angle = closed_angle
        self.flange = FlangeOffset(description)
        self.block = self.delivery_contact = None
        self.forces = {}
        self.pad_load = (PadNormalForces(node, WORLD, pad_sensors, {BLOCK: f'{BLOCK}::link::box'})
                         if pad_sensors else None)
        self.force_field = 'pad_normal_force_n' if self.pad_load else 'finger_link_force_n'
        pad_topics = {spec['topic_suffix'] for spec in (pad_sensors or {}).values()}
        self.checkpoints = {}
        self.body_pose = body_pose
        self.boolean, self.entity, self.factory_v = Boolean, Entity, EntityFactory_V
        for topic, kind, callback in (
                (BLOCK_POSE, Odometry, self.block_pose),
                (f'/world/{WORLD}/model/{DELIVERY}/link/link/sensor/support/contact', Contacts, self.delivery_force),
                *((f'/world/{WORLD}/{suffix}', Contacts, self.reader(side, suffix))
                  for side, topics in contact_suffixes.items() for suffix in topics if suffix not in pad_topics)):
            if not node.subscribe(kind, topic, callback):
                raise RuntimeError('Unable to subscribe to ' + topic)

    def block_pose(self, message):
        current = pose(message.pose)
        if current is not None:
            self.block = stamp(message), current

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

    def observation(self, sim, measured):
        current = self.block
        position = current[1][0].tolist() if current is not None and abs(current[0]-sim) < .12 else None
        offset = None
        if position is not None:
            flange_p, flange_r = self.flange.resolve(self.body_pose(), measured)
            offset = flange_r.inv().apply(np.asarray(position) - flange_p).tolist()
        by_side = dict(left=0., right=0.)
        for (side, _), (when, force) in self.forces.copy().items():
            if abs(when-sim) < .075:
                by_side[side] += force
        support = self.delivery_contact
        support_force = support[1] if support is not None and abs(support[0]-sim) < .075 else 0.
        result = dict(position=position, offset_from_flange=offset, finger_link_force_n=by_side,
                      support_force_n=support_force)
        if self.pad_load:
            pads = self.pad_load.read(sim)['normal_force_n'][BLOCK]
            result['pad_normal_force_n'] = pads
            for side, force in pads.items():
                by_side[side] += force
        return result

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

    def commands(self, elapsed, sim, measured, *, base_stopped=True):
        data = self.observation(sim, measured)
        if elapsed >= 4.5 and 'placed' not in self.checkpoints:
            if measured[self.shaft][0] < .55:
                raise RuntimeError('The shaft did not settle open before block insertion')
            p, rotation = self.flange.resolve(self.body_pose(), measured)
            center = p + rotation.apply([.187, .0001, .00022])
            alignment = rotation * Rotation.from_euler('xyz', [3.14043, -.377635, 1.574318])
            cradle = center + alignment.apply([0., .026, -.0305])
            self.create(box(PICKUP, cradle, alignment, (.018, .025, .020)),
                        box(BLOCK, center, alignment, (.04, .09, .04), .04))
            self.checkpoints['placed'] = dict(position=center.tolist(), orientation=alignment.as_quat().tolist())
        if elapsed >= 9. and 'unsupported' not in self.checkpoints:
            if data['position'] is None or min(data[self.force_field].values()) < .20:
                raise RuntimeError(f'Both sides must load the selected block before support removal ({self.force_field})')
            self.remove_cradle()
            self.checkpoints['unsupported'] = data
        if elapsed >= 11.5 and 'held' not in self.checkpoints:
            held = self.checkpoints['unsupported']['position']
            if (data['position'] is None or math.dist(held, data['position']) > .008
                    or min(data[self.force_field].values()) < .20):
                raise RuntimeError('The loaded block did not stay between both fingers after support removal')
            self.checkpoints['held'] = dict(data, body=self.body_pose()[:3])
        if elapsed >= 19. and 'delivered' not in self.checkpoints and not base_stopped:
            raise RuntimeError('The chassis did not settle before the release window')
        if elapsed >= 17. and 'delivered' not in self.checkpoints and base_stopped:
            if data['position'] is None or min(data[self.force_field].values()) < .20:
                raise RuntimeError('The block lost physical finger contact during the loaded drive')
            initial = self.checkpoints['held']
            travel = math.dist(self.body_pose()[:2], initial['body'][:2])
            drift = math.dist(data['offset_from_flange'], initial['offset_from_flange'])
            if travel < .12 or drift > .02:
                raise RuntimeError('The independent body and payload did not move together under load')
            center, rotation = self.block[1]
            corners = [[x, y, z] for x in (-.02, .02) for y in (-.045, .045) for z in (-.02, .02)]
            z = center[2] + rotation.apply(corners)[:, 2].min()
            self.create(box(DELIVERY, [*center[:2], z-.025], Rotation.identity(), (.13, .15, .04)))
            self.checkpoints['delivered'] = dict(data, body=self.body_pose()[:3], support_top_m=z-.005,
                                                drive_travel_m=travel, flange_relative_drift_m=drift)
        return (.58 if elapsed < 6. or elapsed >= 19. else self.closed_angle,
                .06 if 12. <= elapsed < 16. else 0., 0.)

    def result(self, trace):
        carried = [row['payload'] for row in trace if 12.5 <= row['sim_s'] <= 16.]
        held = self.checkpoints['held']['offset_from_flange']
        if len(carried) < 30 or any(row['position'] is None or min(row[self.force_field].values()) < .20
                                   or math.dist(held, row['offset_from_flange']) > .02 for row in carried):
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
                result = dict(passed=True, stages=self.checkpoints, release_drift_m=drift, release_position=reference,
                              samples=len(trace), latest_finger_link_force_n=fingertips,
                              minimum_release_support_force_n=support_force,
                              maximum_carry_flange_drift_m=max(math.dist(held, row['offset_from_flange']) for row in carried),
                              minimum_carry_finger_link_force_n=min(min(row['finger_link_force_n'].values())
                                                                   for row in carried))
                if self.pad_load:
                    result['minimum_carry_pad_normal_force_n'] = min(min(row[self.force_field].values()) for row in carried)
                return result
        return dict(passed=False, stages=self.checkpoints, samples=len(trace),
                    error='The object did not meet the supported release and finger-unload checks')
