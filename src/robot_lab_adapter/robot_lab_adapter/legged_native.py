"""Training plants from native MuJoCo models (R3.6/R12).

Robots that only exist as a Menagerie MJCF train on that model instead of a
URDF import. ``native_plant`` keeps its bodies, inertias, joint damping and
contacts, and replaces the actuators by the template's in-step PD actuators.
The provisioner installs the same text, so MuJoCo Display runs the plant the
policy was trained on. ``locked_urdf`` prepares a URDF robot whose policy
moves only some of its joints.
"""
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

IMU_SITE = 'lab_imu'
SENSORS = dict(linvel='lab_imu_linvel', gyro='lab_imu_gyro', imu_site=IMU_SITE)


def _absolute_assets(root, directory):
    """File references of *root* made absolute, so that the text loads from anywhere."""
    compiler = root.find('compiler')
    options = dict(compiler.attrib) if compiler is not None else {}
    common = options.get('assetdir', '')
    folders = dict(mesh=options.get('meshdir', common), texture=options.get('texturedir', common),
                   hfield=options.get('meshdir', common))
    asset = root.find('asset')
    for element in asset if asset is not None else []:
        if element.get('file') and element.tag in folders:
            element.set('file', str((directory/folders[element.tag]/element.get('file')).resolve()))
    for key in ('meshdir', 'texturedir', 'assetdir'):
        if compiler is not None:
            compiler.attrib.pop(key, None)


def _matrix(rpy):
    (cr, sr), (cp, sp), (cy, sy) = ((math.cos(angle), math.sin(angle)) for angle in rpy)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]])


def _rpy(matrix):
    pitch = math.asin(max(-1., min(1., -matrix[2, 0])))
    if abs(math.cos(pitch)) < 1e-9:
        return (0., pitch, math.atan2(-matrix[0, 1], matrix[1, 1]))
    return (math.atan2(matrix[2, 1], matrix[2, 2]), pitch, math.atan2(matrix[1, 0], matrix[0, 0]))


def locked_urdf(urdf, moving, angles=None, colliding=None):
    """The URDF with every joint outside *moving* fixed, at its angle in *angles* or at zero.

    *colliding* is a pattern of link names; the other links then do not collide.
    """
    angles = dict(angles or {})
    root = ET.fromstring(urdf)
    joints = {joint.get('name'): joint for joint in root.findall('joint') if joint.get('type') != 'fixed'}
    unknown = (set(moving) | set(angles)) - set(joints)
    if unknown or set(moving) & set(angles):
        raise ValueError('Not joints to move or lock: %s' % ', '.join(sorted(unknown or set(moving) & set(angles))))
    for name, joint in joints.items():
        if name in moving:
            continue
        angle = float(angles.get(name, 0.))
        if angle:
            if joint.get('type') not in ('revolute', 'continuous'):
                raise ValueError('Only a turning joint locks at an angle: ' + name)
            axis = np.array([float(value) for value in joint.find('axis').get('xyz').split()])
            x, y, z = axis/np.linalg.norm(axis)
            cross = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
            turn = np.eye(3) + math.sin(angle)*cross + (1. - math.cos(angle))*cross@cross
            origin = joint.find('origin')
            if origin is None:
                origin = ET.SubElement(joint, 'origin', xyz='0 0 0')
            rpy = [float(value) for value in origin.get('rpy', '0 0 0').split()]
            origin.set('rpy', ' '.join('%.12g' % value for value in _rpy(_matrix(rpy)@turn)))
        joint.set('type', 'fixed')
        for tag in ('axis', 'limit', 'dynamics', 'mimic', 'safety_controller', 'calibration'):
            for element in joint.findall(tag):
                joint.remove(element)
    if colliding is not None:
        links = [link for link in root.findall('link') if re.search(colliding, link.get('name'))]
        if not any(link.find('collision') is not None for link in links):
            raise ValueError('No link collides that matches %r' % colliding)
        for link in root.findall('link'):
            for collision in [] if link in links else link.findall('collision'):
                link.remove(collision)
    return ET.tostring(root, encoding='unicode')


def native_plant(path, contract, colliding=None):
    """MJCF text of the robot at *path* with the contract's PD actuators and an IMU at the base frame.

    *colliding* is a pattern of geom classes; the other geoms then do not collide.
    """
    from robot_lab_mujoco.joint_pd import JointPDCommand

    from .legged_policy import mujoco_pd_config
    path = Path(path)
    root = ET.parse(path).getroot()
    if root.find('include') is not None:
        raise ValueError('A native plant must be one file: %s' % path)
    _absolute_assets(root, path.parent)
    for tag in ('actuator', 'keyframe', 'option', 'sensor', 'statistic', 'visual'):
        for element in root.findall(tag):
            root.remove(element)
    world = root.find('worldbody')
    for parent in list(world.iter()):
        for light in parent.findall('light'):
            parent.remove(light)
    if world.findall('geom'):
        raise ValueError('The selected world owns the floor: %s' % path)
    bodies = [body for body in world.findall('body')
              if body.find('freejoint') is not None or body.find("joint[@type='free']") is not None]
    if len(bodies) != 1:
        raise ValueError('Expected one free robot body: %s' % path)
    if colliding is not None:
        matched = 0
        for geom in world.iter('geom'):
            if re.search(colliding, geom.get('class', '')):
                matched += 1
            else:
                geom.set('contype', '0')
                geom.set('conaffinity', '0')
        if not matched:
            raise ValueError('No geom class matches %r' % colliding)
    ET.SubElement(bodies[0], 'site', name=IMU_SITE, pos='0 0 0')
    sensor = ET.SubElement(root, 'sensor')
    ET.SubElement(sensor, 'velocimeter', name=SENSORS['linvel'], site=IMU_SITE)
    ET.SubElement(sensor, 'gyro', name=SENSORS['gyro'], site=IMU_SITE)
    ET.SubElement(root, 'option', timestep='%g' % contract.dt, integrator='implicitfast')
    return JointPDCommand(mujoco_pd_config(contract)).add_actuators(ET.tostring(root, encoding='unicode'))
