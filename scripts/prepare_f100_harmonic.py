#!/usr/bin/env python3
"""Prepare the installed F100 mobile model for a Harmonic development launch."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import yaml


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


def prepare(source_urdf, output):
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
        if joint_name in powered:
            channel = ET.SubElement(joint, 'command_interface', name='effort')
            cap = powered[joint_name]['effort']
            for name, value in (('min', -cap), ('max', cap)):
                ET.SubElement(channel, 'param', name=name).text = str(value)
        else:
            source_joint = urdf.find(f"joint[@name='{joint_name}']")
            source_joint.remove(source_joint.find('mimic'))

    config = yaml.safe_load(source_urdf.with_name('controllers.yaml').read_text())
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
        reflected_shaft_inertia_kg_m2=reflected, powered_arm_joints=list(powered),
        passive_followers=list(links)), indent=2) + '\n')
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', required=True, type=Path, help='pinned installed F100 drive.urdf')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    output = args.output.resolve()
    if output.parent.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Place the output directory on the mounted SSD.')
    output.mkdir()
    print(prepare(args.urdf, output))


if __name__ == '__main__':
    main()
