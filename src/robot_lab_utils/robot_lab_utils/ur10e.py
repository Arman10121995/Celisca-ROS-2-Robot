"""Universal Robots UR10e arm URDF from ur_description's own data (R5.8 arm transport, 2026-12-23).

Universal_Robots_ROS2_Description (BSD-3-Clause; its UR10e meshes are not among the ones under UR's graphical
documentation terms) builds its URDF with a xacro macro (urdf/ur_macro.xacro) from per-robot YAML in config/ur10e:
default_kinematics.yaml (joint origins), joint_limits.yaml, physical_parameters.yaml and visual_parameters.yaml. The
lab reads that YAML as data and writes the same chain: world -> base_link (fixed), base_link_inertia half a turn about
z, six revolute joints about z, then the massless flange and tool0 frames, tool0 z pointing out of the flange. Visual
meshes are the source's visual/*.dae, collision meshes its collision/*.stl, with the macro's mesh origins. The macro's
control tags, safety controllers and unused ft_frame and base frames are left out. The arm is given no gripper:
hand_arm mounts a hand on tool0. It carries the hands above the FER's 3 kg payload (UR10e: 12.5 kg).
"""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

JOINTS = ('shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint')
FLANGE = 'tool0'
# Lab home: upper arm upright, forearm level and forward, the flange straight down. The source's own initial
# positions (config/initial_positions.yaml) stretch the arm straight up, where a flange-down approach is singular.
HOME = dict(zip(JOINTS, (0., -math.pi/2, math.pi/2, -math.pi/2, -math.pi/2, 0.)))
# Body names of the kinematic, inertial and visual data, base to flange, and the joint that moves each.
BODIES = ('shoulder', 'upper_arm', 'forearm', 'wrist_1', 'wrist_2', 'wrist_3')


class _Loader(yaml.SafeLoader):
    """SafeLoader plus the source's '!degrees' scalar, read as radians."""


_Loader.add_constructor('!degrees', lambda loader, node: math.radians(float(loader.construct_scalar(node))))


def _joint(robot, name, kind, parent, child, xyz=(0., 0., 0.), rpy=(0., 0., 0.)):
    joint = ET.SubElement(robot, 'joint', name=name, type=kind)
    ET.SubElement(joint, 'parent', link=parent); ET.SubElement(joint, 'child', link=child)
    ET.SubElement(joint, 'origin', xyz='%.12g %.12g %.12g' % tuple(xyz), rpy='%.12g %.12g %.12g' % tuple(rpy))
    return joint


def _mesh_origins(physical, visual):
    """The macro's mesh origin (xyz, rpy) of every link."""
    offsets, half = physical['offsets'], math.pi/2
    wrist_3 = visual['wrist_3']
    last = [float(v) for v in wrist_3['visual_offset_xyz'].split()] if 'visual_offset_xyz' in wrist_3 \
        else [0., 0., wrist_3['visual_offset']]
    return dict(base=((0., 0., 0.), (0., 0., math.pi)), shoulder=((0., 0., 0.), (0., 0., math.pi)),
                upper_arm=((0., 0., offsets['shoulder_offset']), (half, 0., -half)),
                forearm=((0., 0., offsets['elbow_offset']), (half, 0., -half)),
                wrist_1=((0., 0., visual['wrist_1']['visual_offset']), (half, 0., 0.)),
                wrist_2=((0., 0., visual['wrist_2']['visual_offset']), (0., 0., 0.)),
                wrist_3=(last, (half, 0., 0.)))


def _link(robot, root, name, body, visual, origin):
    link = ET.SubElement(robot, 'link', name=name)
    for tag in ('visual', 'collision'):
        mesh = visual[body][tag]['mesh']
        if mesh['package'] != 'ur_description':
            raise ValueError('UR10e mesh of another package: '+mesh['package'])
        element = ET.SubElement(link, tag, name=name+'_'+tag)
        ET.SubElement(element, 'origin', xyz='%.12g %.12g %.12g' % tuple(origin[0]), rpy='%.12g %.12g %.12g' % tuple(origin[1]))
        ET.SubElement(ET.SubElement(element, 'geometry'), 'mesh', filename=str((root/mesh['path']).resolve(strict=True)))
    return link


def _inertial(link, mass, xyz, rpy, tensor):
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'origin', xyz='%.12g %.12g %.12g' % tuple(xyz), rpy='%.12g %.12g %.12g' % tuple(rpy))
    ET.SubElement(inertial, 'mass', value='%.12g' % mass)
    ET.SubElement(inertial, 'inertia', **{k: '%.12g' % tensor[k] for k in ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz')})


def ur10e_description(source_root, name='ur10e'):
    """Universal_Robots_ROS2_Description checkout -> UR10e URDF text, welded to world, absolute mesh paths."""
    root = Path(source_root)
    data = {kind: yaml.load((root/'config/ur10e'/(kind+'.yaml')).read_text(), Loader=_Loader)  # a SafeLoader
            for kind in ('default_kinematics', 'joint_limits', 'physical_parameters', 'visual_parameters')}
    kinematics, limits = data['default_kinematics']['kinematics'], data['joint_limits']['joint_limits']
    physical, visual = data['physical_parameters'], data['visual_parameters']['mesh_files']
    inertia = physical['inertia_parameters']
    origins = _mesh_origins(physical, visual)
    robot = ET.Element('robot', name=name)
    ET.SubElement(robot, 'link', name='world')
    ET.SubElement(robot, 'link', name='base_link')
    _joint(robot, 'base_joint', 'fixed', 'world', 'base_link')
    base = _link(robot, root, 'base_link_inertia', 'base', visual, origins['base'])
    # The macro's cylinder_inertial of the base.
    mass, radius, length = inertia['base_mass'], inertia['links']['base']['radius'], inertia['links']['base']['length']
    across = .0833333*mass*(3*radius*radius+length*length)
    _inertial(base, mass, (0., 0., 0.), (0., 0., 0.),
              dict(ixx=across, ixy=0., ixz=0., iyy=across, iyz=0., izz=.5*mass*radius*radius))
    _joint(robot, 'base_link-base_link_inertia', 'fixed', 'base_link', 'base_link_inertia', rpy=(0., 0., math.pi))
    parent = 'base_link_inertia'
    for body, joint_name in zip(BODIES, JOINTS):
        link = _link(robot, root, body+'_link', body, visual, origins[body])
        cog, turn = inertia['center_of_mass'][body+'_cog'], inertia['rotation'][body]
        _inertial(link, inertia[body+'_mass'], [cog[k] for k in 'xyz'], [turn[k] for k in ('roll', 'pitch', 'yaw')],
                  inertia['tensor'][body])
        origin, limit = kinematics[body], limits[joint_name]
        joint = _joint(robot, joint_name, 'revolute', parent, body+'_link', [origin[k] for k in 'xyz'],
                       [origin[k] for k in ('roll', 'pitch', 'yaw')])
        ET.SubElement(joint, 'axis', xyz='0 0 1')
        ET.SubElement(joint, 'limit', lower='%.12g' % limit['min_position'], upper='%.12g' % limit['max_position'],
                      effort='%.12g' % limit['max_effort'], velocity='%.12g' % limit['max_velocity'])
        ET.SubElement(joint, 'dynamics', damping='0', friction='0')
        parent = body+'_link'
    ET.SubElement(robot, 'link', name='flange')
    _joint(robot, 'wrist_3-flange', 'fixed', parent, 'flange', rpy=(0., -math.pi/2, -math.pi/2))
    ET.SubElement(robot, 'link', name=FLANGE)
    _joint(robot, 'flange-tool0', 'fixed', 'flange', FLANGE, rpy=(math.pi/2, 0., math.pi/2))
    return ET.tostring(robot, encoding='unicode')
