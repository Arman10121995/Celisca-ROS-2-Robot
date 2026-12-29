"""Fixed-base simulation controls for the existing local Fetch and Ginger imports."""
import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET

from .urdf_lab_servos import lab_servo_articulation


REVISION = '24b61c71c07e831a55c5bac1e8d3e2ee83ff9b99'
# Pin the importer output, allowing only relocation of its absolute mesh prefix.
IMPORTS = {
    'fetch': ('asset_fetch', 'urdfs/robots/fetch/robots/fetch.urdf',
              '950f6bda7dfcd084de903ac575988b3ca2a37d298718c75a5af6c8293b2ac97f'),
    'ginger': ('asset_ginger_robot_gingerurdf', 'urdfs/robots/ginger_robot/gingerurdf.urdf',
               '97360b04e2608b34a59958358cb723830bf3ce036e691bce7d9fc0a6c0d1f32b'),
}
ROLLS = ('upperarm_roll_joint', 'forearm_roll_joint', 'wrist_roll_joint')
WHEELS = ('r_wheel_joint', 'l_wheel_joint')


def ginger_limits():
    """Symmetric lab travel (rad) and torque (Nm). The import declares neither."""
    limits = {'Knee': (.06, 240.), 'Back_Z': (.10, 160.), 'Back_X': (.10, 160.),
              'Back_Y': (.15, 120.), 'Neck_X': (.25, 5.), 'Neck_Z': (.25, 5.), 'Head_Y': (.45, 5.)}
    for side in ('Left_', 'Right_'):
        for part, axes, travel, torque in [('Shoulder', 'XY', .65, 40.),
                                            ('Elbow', 'ZX', .55, 20.), ('Wrist', 'ZXY', .35, 5.)]:
            for axis in axes:
                limits[side + part + '_' + axis] = (travel, torque)
        for digit in range(1, 6):
            for segment in range(1, 3 if digit == 1 else 4):
                limits[f'{side}{digit}_{segment}'] = (.25, .25)
    return limits


def _restore_zero_inertias(root):
    """Approximate missing inertia from source mass and collision mesh extents.

    The pinned Ginger model uses aligned binary STL meshes with unit scale.
    Keep the source mass, centre of mass and all nonzero inertia tensors.
    """
    import numpy as np

    for link in root.findall('link'):
        inertia = link.find('inertial/inertia')
        if inertia is None or any(float(v) != 0. for v in inertia.attrib.values()):
            continue
        mesh = link.find('collision/geometry/mesh')
        if (mesh is None or mesh.get('scale', '1 1 1') != '1 1 1'
                or any(link.find(tag + '/origin').get('rpy', '0 0 0') != '0 0 0'
                       for tag in ('collision', 'inertial'))):
            raise ValueError('Expected an aligned Ginger collision mesh')
        raw = Path(mesh.get('filename')).read_bytes()
        count = int.from_bytes(raw[80:84], 'little')
        if not count or len(raw) != 84 + 50 * count:
            raise ValueError('Invalid binary Ginger STL')
        vertices = np.ndarray((count, 3, 3), dtype='<f4', buffer=raw, offset=96,
                              strides=(50, 12, 4))
        extent = np.ptp(vertices.reshape(-1, 3).astype(float), axis=0)
        mass = float(link.find('inertial/mass').get('value'))
        if not (np.isfinite(extent).all() and (extent > 0.).all() and np.isfinite(mass) and mass > 0.):
            raise ValueError('Invalid dimensions or mass for Ginger inertia')
        x, y, z = extent**2 * mass / 12.
        for axis, value in zip(('ixx', 'iyy', 'izz'), (y + z, x + z, x + y)):
            inertia.set(axis, format(value, '.12g'))


def ginger_description(text):
    """Apply lab limits only to this exact set of unranged source joints."""
    root = ET.fromstring(text)
    limits = ginger_limits()
    _restore_zero_inertias(root)
    for joint in root.findall('joint'):
        pair = limits.pop(joint.get('name'), None)
        if pair is None or joint.get('type') != 'continuous' or joint.find('limit') is not None:
            raise ValueError('Unexpected Ginger joint or limits: ' + str(joint.get('name')))
        travel, torque = pair
        joint.set('type', 'revolute')
        ET.SubElement(joint, 'limit', lower=str(-travel), upper=str(travel), effort=str(torque),
                      velocity='0.1' if travel <= .15 else '0.25')
    if limits:
        raise ValueError('Missing Ginger joints: ' + ', '.join(sorted(limits)))
    return ET.tostring(root, encoding='unicode')


def bench_model(kind, model):
    """Return a local URDF and bounded controller. Never write into source folders."""
    model = Path(model).resolve(strict=True)
    raw = model.read_bytes()
    if hashlib.sha256(raw.replace(str(model.parent).encode(), b'$MODEL')).hexdigest() != IMPORTS[kind][2]:
        raise ValueError('Unrecognized normalized URDF for ' + kind)
    text = raw.decode()
    for mesh in ET.fromstring(text).iter('mesh'):
        path = Path(mesh.get('filename')).resolve(strict=True)
        if not path.is_file() or path.parent != model.parent:
            raise ValueError('Expected an installed mesh beside the URDF')
    if kind == 'ginger':
        text = ginger_description(text)
        servo = lab_servo_articulation(text)
        # On the welded base, restore the normal direct parent/child
        # collision filtering for the knee. Keep all scenery contacts.
        servo['mujoco_base_contact_exclusions'] = ['Knee_Link']
        servo['pybullet_added_link_inertia'] = {
            name: .001 for name, spec in servo['joints'].items() if spec['effort'] < 1.}
        fingers = [name for name, spec in servo['joints'].items() if spec['effort'] < 1.]
        servo['isaac_joint_armature'] = {name: .001 for name in fingers}
        servo['isaac_position_gain_scale'] = {name: 4. for name in fingers}
        # Stabilize the tiny distal inertias on the 2 ms simulation step.
        servo['mujoco_joint_armature'] = {
            name: .001 if spec['effort'] < 1. else .01 for name, spec in servo['joints'].items()}
    else:
        servo = lab_servo_articulation(text, rate_joints=ROLLS, idle_joints=WHEELS,
                                       home={'torso_lift_joint': .10, 'elbow_flex_joint': -.55,
                                             'shoulder_lift_joint': .35, 'wrist_flex_joint': .2})
        servo['mujoco_base_contact_exclusions'] = ['torso_lift_link']
        # The three unloaded rolls saturated or crept on MuJoCo. Model
        # reflected inertia and soften only their speed feedback there.
        servo['mujoco_joint_armature'] = dict(zip(ROLLS, (1., .06, .02)))
        servo['mujoco_rate_damping_scale'] = dict(zip(ROLLS, (1. / 3., 1. / 14., 1. / 14.)))
        servo['isaac_joint_armature'] = {name: .01 for name in ROLLS}
        servo['isaac_rate_damping_scale'] = {name: 4. for name in ROLLS}
        servo['isaac_zero_rate_brake'] = list(ROLLS)
    servo.update(fixed_base=True, fixed_base_height=.15, spawn_at_home=True)
    return text, servo
