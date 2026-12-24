"""Training plants from native MuJoCo models (R3.6/R12).

Robots that only exist as a Menagerie MJCF train on that model instead of a
URDF import. ``native_plant`` keeps its bodies, inertias, joint damping and
contacts, and replaces the actuators by the template's in-step PD actuators.
The provisioner installs the same text, so MuJoCo Display runs the plant the
policy was trained on.
"""
import re
import xml.etree.ElementTree as ET
from pathlib import Path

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
