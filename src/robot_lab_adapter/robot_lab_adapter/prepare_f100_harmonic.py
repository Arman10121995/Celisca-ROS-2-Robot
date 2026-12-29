#!/usr/bin/env python3
"""Prepare the installed F100 mobile model for a Harmonic development launch."""
import argparse
from copy import deepcopy
from hashlib import sha256
import json
import math
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import yaml


NATIVE_ARM_GAINS = {
    'pro630_joint1_to_base': (25., .5),
    'pro630_joint2_to_joint1': (70., 1.2),
    'pro630_joint3_to_joint2': (40., .45),
    # A loaded wrist deflected 0.0101 rad during can closure. Increase
    # pitch stiffness and damping together, retaining the URDF torque cap.
    'pro630_joint4_to_joint3': (14., .08),
    'pro630_joint5_to_joint4': (5., .035),
    'pro630_joint6_to_joint5': (2., .025),
    'pro630_gripper_controller': (6., .10),
}

F100_PAYLOADS = {
    'mobile_fetch_lab_f100': ('fetch_block', 'box'),
    'mobile_fetch_lab_f100_walled': ('fetch_block', 'box'),
    'mobile_fetch_lab_f100_can_walled': ('fetch_can', 'cylinder'),
}
F100_FETCH_WORLDS = frozenset(F100_PAYLOADS)
HARMONIC_DISPLAY_WORLDS = F100_FETCH_WORLDS | {'empty_world', 'nav_empty'}


def element(parent, tag, text):
    child = ET.SubElement(parent, tag)
    child.text = str(text)
    return child


def enforce_physical_inertia(urdf):
    """Repair small triangle-inequality violations while retaining the tensor trace."""
    axes = 'xyz'
    changes = {}
    for link in urdf.findall('link'):
        entry = link.find('inertial/inertia')
        if entry is None:
            continue
        tensor = np.array([[float(entry.get('i' + ''.join(sorted((a, b))))) for b in axes] for a in axes])
        original, vectors = np.linalg.eigh(tensor)
        if original[0] <= 0.:
            raise ValueError(f"Non-positive inertial tensor on {link.get('name')}")
        if original[2] <= sum(original[:2]):
            continue
        trace = sum(original)
        adjustment = (original[2] - sum(original[:2]) + 1e-6 * trace) / 2.
        if adjustment > .01 * trace:
            raise ValueError(f"Inertia correction exceeds 1% on {link.get('name')}")
        repaired = original + [adjustment / 2., adjustment / 2., -adjustment]
        corrected = (vectors * repaired) @ vectors.T
        for i, a in enumerate(axes):
            for j in range(i, len(axes)):
                entry.set('i' + a + axes[j], format(corrected[i, j], '.14g'))
        changes[link.get('name')] = dict(original_kg_m2=original.tolist(), corrected_kg_m2=repaired.tolist())
    return changes


def add_native_arm_controllers(model, articulation):
    joints = articulation['joints']
    if joints.keys() != NATIVE_ARM_GAINS.keys():
        raise ValueError('The Harmonic position gains require the reviewed F100 arm joints.')
    for name, contract in joints.items():
        kp, kd = NATIVE_ARM_GAINS[name]
        controller = ET.SubElement(model, 'plugin', filename='gz-sim-joint-position-controller-system',
                                   name='gz::sim::systems::JointPositionController')
        parameters = dict(joint_name=name, p_gain=kp, d_gain=kd, i_gain=0.,
                          cmd_min=-contract['effort'], cmd_max=contract['effort'],
                          position_cmd_min=contract['lower'], position_cmd_max=contract['upper'],
                          initial_position=articulation['home'][name], use_velocity_commands='false')
        for key, value in parameters.items():
            element(controller, key, value)


def split_pad(model, finger, collision):
    """Give the source CAD pad its own Bullet collider with the same rigid-body inertia."""
    name = finger.get('name') + '_pad'
    pad = ET.SubElement(model, 'link', name=name)
    element(pad, 'pose', '0 0 0 0 0 0').set('relative_to', finger.get('name'))
    inertial = finger.find('inertial')
    pad_inertial = deepcopy(inertial)
    # Coincident inertial frames make the two scaled tensors sum to the original.
    for path in ('mass', 'inertia/ixx', 'inertia/iyy', 'inertia/izz',
                 'inertia/ixy', 'inertia/ixz', 'inertia/iyz'):
        original = inertial.find(path)
        value = float(original.text)
        share = .05 * value
        original.text = str(value - share)
        pad_inertial.find(path).text = str(share)
    pad.append(pad_inertial)
    finger.remove(collision)
    pad.append(collision)
    joint = ET.SubElement(model, 'joint', name=name + '_fixed', type='fixed')
    element(joint, 'parent', finger.get('name'))
    element(joint, 'child', name)
    return pad


def add_finger_contact_sensors(model, split_pads=False):
    """Bind every contact sensor and record the dedicated pad collision scopes."""
    topics = {}
    pads = {}
    for side in ('left', 'right'):
        link_name = f'pro630_gripper_{side}1'
        link = model.find(f"link[@name='{link_name}']")
        shapes = link.findall('collision')
        pad_shapes = [shape for shape in shapes if '_pad_contact_' in shape.get('name')]
        if len(shapes) != 3 or len(pad_shapes) != 1:
            raise ValueError(f'Expected the source mount, finger and pad collisions on {link_name}.')
        topics[side] = []
        for index, shape in enumerate(shapes, start=1):
            collision = shape.get('name')
            is_pad = split_pads and shape is pad_shapes[0]
            owner = split_pad(model, link, shape) if is_pad else link
            owner_name = owner.get('name')
            model_name = model.get('name')
            sensor_name = f'f100_{side}_contact_{index}'
            sensor = ET.SubElement(owner, 'sensor', name=sensor_name, type='contact')
            element(sensor, 'always_on', 'true')
            element(sensor, 'update_rate', 100)
            element(ET.SubElement(sensor, 'contact'), 'collision', collision)
            topic = f'model/{model_name}/link/{owner_name}/sensor/{sensor_name}/contact'
            topics[side].append(topic)
            if is_pad:
                pads[side] = {'topic_suffix': topic, 'collision': f'{model_name}::{owner_name}::{collision}'}
    return topics, pads


def prepare(source_urdf, output, arm_control='effort', *, split_pads=False):
    if split_pads and arm_control != 'native':
        raise ValueError('Dedicated contact pads require native arm control.')
    source_urdf = source_urdf.resolve(strict=True)
    source = source_urdf.read_bytes()
    asset = json.loads(source_urdf.with_name('integration.json').read_text())
    if sha256(source).hexdigest() != asset['description_sha256']:
        raise ValueError('The installed URDF does not match the F100 integration receipt.')
    articulation = asset['articulation']
    leader, = articulation['grip_joints']
    links = articulation['couplings']
    powered = articulation['joints']
    if (len(links) != 5 or leader not in powered or set(links) & set(powered)
            or any(p['joint'] != leader or not p['mechanical'] or not p['passive'] for p in links.values())):
        raise ValueError('The F100 requires one powered shaft and five passive followers.')

    urdf = ET.fromstring(source)
    restored_inertia = enforce_physical_inertia(urdf)
    system = urdf.find('ros2_control')
    system.find('hardware/plugin').text = 'gz_ros2_control/GazeboSimSystem'
    for joint_name in (*powered, *links):
        joint = ET.SubElement(system, 'joint', name=joint_name)
        for state in ('position', 'velocity', 'effort'):
            ET.SubElement(joint, 'state_interface', name=state)
        if joint_name in powered and arm_control == 'effort':
            channel = ET.SubElement(joint, 'command_interface', name='effort')
            cap = powered[joint_name]['effort']
            for name, value in (('min', -cap), ('max', cap)):
                ET.SubElement(channel, 'param', name=name).text = str(value)
        if joint_name in links:
            source_joint = urdf.find(f"joint[@name='{joint_name}']")
            source_joint.remove(source_joint.find('mimic'))

    config = yaml.safe_load(source_urdf.with_name('controllers.yaml').read_text())
    if arm_control == 'effort':
        manager = config['controller_manager']['ros__parameters']
        manager['f100_arm_effort_controller'] = {'type': 'effort_controllers/JointGroupEffortController'}
        config['f100_arm_effort_controller'] = {'ros__parameters': {'use_sim_time': True, 'joints': list(powered)}}
    controllers = output / 'controllers.yaml'
    controllers.write_text(yaml.safe_dump(config, sort_keys=False))
    plugin = urdf.find("gazebo/plugin[@name='ign_ros2_control::IgnitionROS2ControlPlugin']")
    plugin.set('name', 'gz_ros2_control::GazeboSimROS2ControlPlugin')
    plugin.set('filename', 'gz_ros2_control-system')
    plugin.find('parameters').text = str(controllers)
    odom = urdf.find("gazebo/plugin[@name='ignition::gazebo::systems::OdometryPublisher']")
    odom.set('name', 'gz::sim::systems::OdometryPublisher')
    odom.set('filename', 'gz-sim-odometry-publisher-system')

    description = output / 'robot.urdf'
    ET.indent(urdf)
    ET.ElementTree(urdf).write(description, encoding='UTF-8', xml_declaration=True)
    result = subprocess.run(['gz', 'sdf', '-p', str(description)], capture_output=True, text=True, timeout=45)
    (output / 'conversion.log').write_text(result.stderr)
    result.check_returncode()
    sdf = ET.fromstring(result.stdout)
    sdf.set('version', '1.11')
    model = sdf.find('model')
    contact_topics = {}
    pad_sensors = {}
    if arm_control == 'native':
        add_native_arm_controllers(model, articulation)
        contact_topics, pad_sensors = add_finger_contact_sensors(model, split_pads)
    for follower, spec in links.items():
        axis = model.find(f"joint[@name='{follower}']/axis")
        mimic = ET.SubElement(axis, 'mimic', joint=leader, axis='axis')
        element(mimic, 'multiplier', spec['multiplier'])
        element(mimic, 'offset', spec['offset'])
        element(mimic, 'reference', 0.)
    shaft = model.find(f"joint[@name='{leader}']")
    expected_rotation = tuple(map(float, shaft.findtext('axis/xyz').split()))
    child = model.find(f"link[@name='{shaft.findtext('child')}']")
    inertial = child.find('inertial')
    if expected_rotation != (0., 0., 1.) or any(map(float, inertial.findtext('pose').split())):
        raise ValueError('The Gazebo shaft and inertial axes must match the measured fixture.')
    reflected = asset['gripper']['lab_mujoco_joint_armature_kg_m2'][leader]
    for axis, factor in (('ixx', .5), ('iyy', .5), ('izz', 1.)):
        entry = inertial.find('inertia/' + axis)
        entry.text = str(float(entry.text) + factor * reflected)
    ET.indent(sdf)
    target = output / 'robot.sdf'
    ET.ElementTree(sdf).write(target, encoding='UTF-8', xml_declaration=True)
    subprocess.run(['gz', 'sdf', '-k', str(target)], check=True, timeout=45)
    (output / 'adaptations.json').write_text(json.dumps(dict(
        source_sha256=asset['description_sha256'], adjusted_wheel_inertia=restored_inertia,
        reflected_shaft_inertia_kg_m2=reflected, arm_control=arm_control, powered_arm_joints=list(powered),
        passive_followers=list(links), finger_contact_topic_suffixes=contact_topics,
        dedicated_pad_sensors=pad_sensors), indent=2) + '\n')
    return target


def set_roller_traction(model):
    """Set the lab tread material on the sixty passive FUJI rollers only."""
    rollers = [link for link in model.findall('link') if '_lab_roller_' in link.get('name')]
    if len(rollers) != 60:
        raise ValueError('Expected four F100 wheels with fifteen passive rollers each.')
    for link in rollers:
        name = link.get('name')
        joint = model.find(f"joint[@name='{name}_joint']")
        collision, = link.findall('collision')
        friction = collision.find('surface/friction')
        if (joint is None or joint.findtext('child') != name or
                tuple(map(float, joint.findtext('axis/xyz', '').split())) != (1., 0., 0.) or
                Path(collision.findtext('geometry/mesh/uri', '')).name != 'roller_collision.stl' or
                friction is None or friction.find('bullet') is not None):
            raise ValueError(f'Unexpected F100 roller contact or axis on {name}')
        # Featherstone ignores ODE mu/mu2. Keep the Bullet scalar and
        # the local X multiplier along the roller axle at unity. Lower
        # transverse friction to allow the loaded chassis to turn.
        bullet = ET.SubElement(friction, 'bullet')
        element(bullet, 'friction', 1.)
        element(bullet, 'friction2', .2)


def stage_display_world(source_world, robot_sdf, output, spawn, *, physics_hz=1000, pickup_pose=None):
    """Mount the prepared robot in the selected self-contained workcell."""
    # Keep a whole number of steps per 100 Hz wheel-control cycle. These
    # are the rates exercised in the workcell timestep comparisons.
    if physics_hz not in (400, 500, 1000, 2000):
        raise ValueError('F100 physics rate must be 400, 500, 1000 or 2000 Hz')
    tree = ET.parse(source_world)
    root = tree.getroot()
    world, = root.findall('world')
    name = world.get('name')
    if (name not in HARMONIC_DISPLAY_WORLDS or world.findall('.//include')
            or world.findall('plugin') or len(spawn) != 6 or not all(map(math.isfinite, spawn))):
        raise ValueError('Harmonic F100 Display requires an unmodified supported laboratory world and a finite spawn.')
    root.set('version', '1.11')
    for physics in world.findall('physics'):
        world.remove(physics)
    physics = ET.SubElement(world, 'physics', name='f100_native', type='ignored')
    element(physics, 'max_step_size', 1. / physics_hz)
    element(physics, 'real_time_factor', 1.)
    for stem, system in (('physics', 'Physics'), ('user-commands', 'UserCommands'),
                         ('scene-broadcaster', 'SceneBroadcaster'), ('contact', 'Contact')):
        ET.SubElement(world, 'plugin', filename=f'gz-sim-{stem}-system', name=f'gz::sim::systems::{system}')
    if pickup_pose is not None:
        from robot_lab_utils.gazebo_physics_world import add_workcell_sensor
        if name not in F100_FETCH_WORLDS:
            raise ValueError('The pickup camera requires an F100 fetch workcell.')
        sensors = ET.SubElement(world, 'plugin', filename='gz-sim-sensors-system',
                                name='gz::sim::systems::Sensors')
        element(sensors, 'render_engine', 'ogre2')
        add_workcell_sensor(world, pickup_pose)

    body_topics = {}
    payload_collisions = {}
    for body in world.findall('model'):
        if body.findtext('static', 'false').strip().lower() in ('true', '1'):
            continue
        body_name = body.get('name')
        expected, shape = F100_PAYLOADS.get(name, (None, None))
        if not expected or body_name != expected or len(body.findall('link')) != 1:
            raise ValueError(f'Unsupported loose body in the Harmonic F100 workcell: {body_name}')
        link, = body.findall('link')
        collision, = link.findall('collision')
        if collision.find('geometry/' + shape) is None or not link.get('name') or not collision.get('name'):
            raise ValueError(f'Harmonic F100 Fetch requires the named {shape} collider for {expected}.')
        payload_collisions[body_name] = f'{body_name}::{link.get("name")}::{collision.get("name")}'
        topic = f'/model/{body_name}/odometry_truth'
        odom = ET.SubElement(body, 'plugin', filename='gz-sim-odometry-publisher-system',
                             name='gz::sim::systems::OdometryPublisher')
        for key, value in (('odom_topic', topic), ('odom_publish_frequency', 50), ('dimensions', 3)):
            element(odom, key, value)
        body_topics[body_name] = topic

    robot = ET.parse(robot_sdf).find('model')
    if pickup_pose is not None:
        # The drive URDF embeds a Fortress renderer. Harmonic loads it as
        # an alias, so a second renderer would initialise Ogre twice.
        for plugin in robot.findall('plugin'):
            if plugin.get('name', '').endswith('::Sensors'):
                robot.remove(plugin)
    if name in F100_FETCH_WORLDS:
        # The source housing is a convex, twelve-triangle solid. Featherstone
        # gives triangle meshes a 10 mm margin, greater than the 2.7 mm of
        # planned clearance above the block. Its hull path uses 1 mm.
        housings = [mesh for mesh in robot.findall('link/collision/geometry/mesh')
                    if Path(mesh.findtext('uri', '')).name == 'pro_gripper_base_exact.stl']
        if len(housings) != 1:
            raise ValueError('Expected the single F100 gripper housing collision mesh.')
        housings[0].set('optimization', 'convex_hull')
        set_roller_traction(robot)
    robot_name = robot.get('name')
    if world.find(f"model[@name='{robot_name}']") is not None:
        raise ValueError(f'The workcell already declares {robot_name}.')
    element(robot, 'pose', ' '.join(map(str, spawn)))
    world.append(robot)
    ET.indent(root)
    tree.write(output, encoding='utf-8', xml_declaration=True)
    subprocess.run(['gz', 'sdf', '-k', str(output)], check=True, timeout=45)
    return name, robot_name, body_topics, payload_collisions


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', required=True, type=Path, help='pinned installed F100 drive.urdf')
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--arm-control', choices=('effort', 'native'), default='effort',
                        help='ROS effort interface or simulation-rate force-limited position control')
    parser.add_argument('--split-pads', action='store_true',
                        help='give each CAD pad a dedicated fixed link and contact sensor')
    args = parser.parse_args()
    output = args.output.resolve()
    if output.parent.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Place the output directory on the mounted SSD.')
    output.mkdir()
    print(prepare(args.urdf, output, args.arm_control, split_pads=args.split_pads))


if __name__ == '__main__':
    main()
