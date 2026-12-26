"""Robotiq 2F-140 gripper for the lab bench lift and the arm mount, on the URDF backends (R5.7, 2026-12-26).

The source is ROS-Industrial's robotiq_2f_140_gripper_visualization (BSD-2-Clause): nested xacro macros over plain links
and joints. The lab reads them as data, without running xacro: named macros are expanded with their parameters and the
few arithmetic expressions in joint origins are evaluated by a reader that knows numbers, pi, + - * / and nothing else.
Links, joints, limits, inertias and meshes are kept; the transmission is left out. The source fixes a box pad without
mass to each inner finger, and those boxes become part of the inner finger links (PyBullet gives a link without an
inertial 1 kg). One motor drives the gripper through five source mimic joints, and those with multiplier -1 are written
about the opposite axis, as for the 2F-85 (robotiq_bench).
"""
import ast
import math
import operator
import re
import xml.etree.ElementTree as ET

from robot_lab_utils import hand_bench
from robot_lab_utils.hand_bench import LIFT  # noqa: F401
from robot_lab_utils.robotiq_bench import unit_mimic

PREFIX = 'robotiq_140_'
KNUCKLE = PREFIX+'finger_joint'
FINGER_JOINTS = (KNUCKLE,)
FOLLOWERS = tuple(PREFIX+name+'_joint' for name in (
    'right_outer_knuckle', 'left_inner_knuckle', 'right_inner_knuckle', 'left_inner_finger', 'right_inner_finger'))
PADS = tuple(PREFIX+side+'_inner_finger' for side in ('left', 'right'))
PACKAGE = 'package://robotiq_2f_140_gripper_visualization/'
XACRO = '{http://ros.org/wiki/xacro}'
GRIPPER, SKIPPED = 'robotiq_arg2f_140', ('robotiq_arg2f_transmission',)
# Source frame: fingers along the root's +z, opening along y. Mounted fingers down and opening along world y.
MOUNT_RPY = (math.pi, 0., 0.)
MOUNT_XYZ = (.032, 0., 0.)
# Knuckle servo effort. The knuckle-to-pad lever is about 0.1 m, so this is about 40 N at a pad, inside the 2F-140's
# published 10-125 N grip force (the source declares 1000 Nm).
FINGER_EFFORT = 4.
HAND_FRICTION = 1.
GRIP = (KNUCKLE,)
GEAR_ERP = .9
# The 2F-85's joint armature (robotiq_bench): the two grippers share the drive, and the source declares none.
ISAAC_ARMATURE = {name: .005 if name in (KNUCKLE, PREFIX+'right_outer_knuckle_joint') else .001
                  for name in (KNUCKLE, *FOLLOWERS)}
HAND = hand_bench.Hand(label='Robotiq 2F-140', finger_joints=FINGER_JOINTS, root_link=PREFIX+'robotiq_arg2f_base_link',
                       grip=GRIP, mount_xyz=MOUNT_XYZ, mount_rpy=MOUNT_RPY, effort=FINGER_EFFORT, friction=HAND_FRICTION,
                       couplings=tuple((name, KNUCKLE) for name in FOLLOWERS), gear_erp=GEAR_ERP)
identifier = HAND.identifier
# Gripper root under the arm adapter plate (hand_arm): the base mesh reaches 2.7 mm behind the root, and 1 mm stays free.
ARM_MOUNT_XYZ = (0., 0., -.0037)

OPERATORS = {ast.Add: operator.add, ast.Sub: operator.sub, ast.Mult: operator.mul, ast.Div: operator.truediv}


def _number(node, names):
    if isinstance(node, ast.Constant) and type(node.value) in (int, float):
        return float(node.value)
    if isinstance(node, ast.Name) and node.id in names:
        return float(names[node.id])
    if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub):
        return -_number(node.operand, names)
    if isinstance(node, ast.BinOp) and type(node.op) in OPERATORS:
        return OPERATORS[type(node.op)](_number(node.left, names), _number(node.right, names))
    raise ValueError('The Robotiq macro uses an expression the lab reader does not know')


def _substitute(text, parameters):
    """*text* with every ${...} replaced: a parameter's own text, or the value of an arithmetic expression."""
    def value(match):
        expression = match.group(1).strip()
        if expression in parameters:
            return parameters[expression]
        try:
            tree = ast.parse(expression, mode='eval')
        except SyntaxError as error:
            raise ValueError('The Robotiq macro uses an expression the lab reader does not know') from error
        return '%.12g' % _number(tree.body, dict(parameters, pi=math.pi))
    return re.sub(r'\$\{([^}]*)\}', value, text)


def _expand(macros, name, parameters, depth=0):
    """Plain link and joint elements of the macro *name* called with *parameters*."""
    if name not in macros or depth > 8:
        raise ValueError('The Robotiq description calls an unknown macro: '+name)
    macro, elements = macros[name], []
    if set(macro.get('params', '').split()) != set(parameters):
        raise ValueError('Unexpected parameters for the Robotiq macro '+name)
    for element in macro:
        if element.tag.startswith(XACRO):
            called = element.tag[len(XACRO):]
            if called not in SKIPPED:
                elements += _expand(macros, called, {k: _substitute(v, parameters) for k, v in element.attrib.items()}, depth+1)
        elif element.tag in ('link', 'joint'):
            copy = ET.fromstring(ET.tostring(element))
            for node in copy.iter():
                for key, value in node.attrib.items():
                    node.set(key, _substitute(value, parameters))
            elements.append(copy)
        else:
            raise ValueError('Unexpected element in the Robotiq macro %s: %s' % (name, element.tag))
    return elements


def _fold_pads(elements):
    """Move each massless pad's boxes onto the inner finger the source fixes it to."""
    links = {e.get('name'): e for e in elements if e.tag == 'link'}
    for finger in PADS:
        pad = links[finger+'_pad']
        joint = next(e for e in elements if e.tag == 'joint' and e.find('child').get('link') == pad.get('name'))
        origin = joint.find('origin')
        if joint.get('type') != 'fixed' or joint.find('parent').get('link') != finger or pad.find('inertial') is not None \
                or [float(v) for v in origin.get('rpy').split()] != [0., 0., 0.]:
            raise ValueError('Unexpected Robotiq finger pad: '+pad.get('name'))
        for shape in pad:
            if [float(v) for v in shape.find('origin').get('xyz').split()] != [0., 0., 0.]:
                raise ValueError('Unexpected Robotiq finger pad: '+pad.get('name'))
            shape.find('origin').set('xyz', origin.get('xyz'))
            links[finger].append(shape)
        elements.remove(pad); elements.remove(joint)


def source_urdf(macro_text):
    """Text of the 2F-140 macro file and of the file it includes, one after the other -> plain URDF text, mesh paths
    relative to robotiq_2f_140_gripper_visualization."""
    macros = {}
    for document in re.split(r'<\?xml[^>]*\?>', macro_text):
        if document.strip():
            macros.update((m.get('name'), m) for m in ET.fromstring(document.strip()).findall(XACRO+'macro'))
    if GRIPPER not in macros:
        raise ValueError('Expected the %s macro' % GRIPPER)
    elements = _expand(macros, GRIPPER, dict(prefix=PREFIX))
    _fold_pads(elements)
    robot = ET.Element('robot', name='robotiq_2f_140')
    for element in elements:
        for mesh in element.iter('mesh'):
            if not mesh.get('filename').startswith(PACKAGE):
                raise ValueError('Unexpected Robotiq mesh path: '+mesh.get('filename'))
            mesh.set('filename', mesh.get('filename')[len(PACKAGE):])
        for number, visual in enumerate(element.findall('visual')):
            visual.find('material').set('name', '%s_%d' % (element.get('name'), number))
        for collision in element.findall('collision'):
            for material in collision.findall('material'):
                collision.remove(material)
        if element.tag == 'joint' and element.find('mimic') is not None:
            unit_mimic(element, KNUCKLE)
        robot.append(element)
    return ET.tostring(robot, encoding='unicode')


def bench_description(source, mesh_root, name='asset_robotiq140_bench'):
    """Source macro texts -> bench URDF text with absolute mesh paths (mesh_root: the source package directory)."""
    return hand_bench.bench_description(HAND, source_urdf(source), mesh_root, name)


def articulation(description):
    """robot_lab.urdf_articulation.v1 contract over the bench lift and the gripper's one motor."""
    return dict(hand_bench.articulation(HAND, description), isaac_joint_armature=dict(ISAAC_ARMATURE))
