"""Franka Emika Robot (FER, the Panda) arm URDF from franka_description's own data (R5.8 arm transport, 2026-12-21).

franka_description (Apache-2.0) builds its URDF with xacro macros (robots/common/franka_arm.xacro, utils.xacro) from
per-robot YAML: kinematics.yaml (joint origins, and joint8, the flange), joint_limits.yaml, inertials.yaml and
dynamics.yaml. The lab reads that YAML as data and writes the same chain the macro writes with hand:=false and
with_sc:=false: world -> fer_link0 (fixed), fer_joint1..7 revolute about z, fer_link8 the flange 0.107 m along
fer_link7. Visual meshes are the source's visual/*.dae, collision meshes its collision/*.stl. Of the dynamics only
the standard URDF damping and friction are written (the macro's extra D, K, mu and motor attributes are not URDF).
The arm is given no gripper: hand_arm mounts a hand on fer_link8.
"""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

PREFIX = 'fer_'
JOINTS = tuple(PREFIX+'joint%d' % i for i in range(1, 8))
FLANGE = PREFIX+'link8'
# The 'ready' group state of franka_description (robots/common/group_definition.xacro).
READY = dict(zip(JOINTS, (0., -math.pi/4, 0., -3*math.pi/4, 0., math.pi/2, math.pi/4)))


def _origin(element, spec):
    ET.SubElement(element, 'origin', xyz='%s %s %s' % (spec['x'], spec['y'], spec['z']),
                  rpy='%s %s %s' % (spec['roll'], spec['pitch'], spec['yaw']))


def _mesh(link, tag, filename):
    element = ET.SubElement(link, tag, name=link.get('name')+'_'+tag)
    ET.SubElement(ET.SubElement(element, 'geometry'), 'mesh', filename=str(filename))


def fer_description(source_root, name='fer'):
    """franka_description checkout -> FER arm URDF text, welded to world, absolute mesh paths."""
    root = Path(source_root)
    data = {kind: yaml.safe_load((root/'robots/fer'/(kind+'.yaml')).read_text())
            for kind in ('kinematics', 'joint_limits', 'inertials', 'dynamics')}
    robot = ET.Element('robot', name=name)
    ET.SubElement(robot, 'link', name='world')
    joint = ET.SubElement(robot, 'joint', name=PREFIX+'world_joint', type='fixed')
    ET.SubElement(joint, 'parent', link='world'); ET.SubElement(joint, 'child', link=PREFIX+'link0')
    ET.SubElement(joint, 'origin', xyz='0 0 0', rpy='0 0 0')
    for index in range(8):
        link_name = 'link%d' % index
        link = ET.SubElement(robot, 'link', name=PREFIX+link_name)
        for tag, folder, suffix in (('visual', 'visual', '.dae'), ('collision', 'collision', '.stl')):
            mesh = (root/'meshes/robots/fer'/folder/(link_name+suffix)).resolve(strict=True)
            _mesh(link, tag, mesh)
        spec = data['inertials'][link_name]
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'origin', xyz=str(spec['origin']['xyz']), rpy=str(spec['origin']['rpy']))
        ET.SubElement(inertial, 'mass', value=str(spec['mass']))
        inertia = spec['inertia']
        ET.SubElement(inertial, 'inertia', **{'i'+k: str(inertia[k]) for k in ('xx', 'xy', 'xz', 'yy', 'yz', 'zz')})
        if index == 0:
            continue
        joint_name = 'joint%d' % index
        joint = ET.SubElement(robot, 'joint', name=PREFIX+joint_name, type='revolute')
        _origin(joint, data['kinematics'][joint_name]['kinematic'])
        ET.SubElement(joint, 'parent', link=PREFIX+'link%d' % (index-1)); ET.SubElement(joint, 'child', link=PREFIX+link_name)
        ET.SubElement(joint, 'axis', xyz='0 0 1')
        limit = data['joint_limits'][joint_name]['limit']
        ET.SubElement(joint, 'limit', **{k: str(limit[k]) for k in ('lower', 'upper', 'effort', 'velocity')})
        dynamic = data['dynamics'][joint_name]['dynamic']
        ET.SubElement(joint, 'dynamics', damping=str(dynamic['damping']), friction=str(dynamic['friction']))
    ET.SubElement(robot, 'link', name=FLANGE)
    joint = ET.SubElement(robot, 'joint', name=PREFIX+'joint8', type='fixed')
    _origin(joint, data['kinematics']['joint8']['kinematic'])
    ET.SubElement(joint, 'parent', link=PREFIX+'link7'); ET.SubElement(joint, 'child', link=FLANGE)
    return ET.tostring(robot, encoding='unicode')
