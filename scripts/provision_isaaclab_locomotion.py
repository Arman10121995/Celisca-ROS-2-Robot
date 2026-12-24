#!/usr/bin/env python3
"""Install the Menagerie Spot and ANYmal B/C with the velocity policies NVIDIA publishes for Isaac Lab.

The checkpoints and the ANYdrive actuator network are fetched by checksum from
NVIDIA's public asset bucket and stay on the SSD. Their weights are written to
NumPy archives; the runtime loads neither pickles nor TorchScript.
"""
import argparse
import ast
import fcntl
import json
import os
from pathlib import Path
import urllib.request
import xml.etree.ElementTree as ET

import numpy as np

from provision_extension_assets import digest, load_source, source_checkout
from provision_native_motion import derived_model, output_directory, publish, without_lights

ROBOTS_DIRECTORY = 'source/isaaclab_assets/isaaclab_assets/robots'
SPOT_JOINTS = [leg+'_'+part for part in ('hx', 'hy', 'kn') for leg in ('fl', 'fr', 'hl', 'hr')]
ANYMAL_JOINTS = [leg+'_'+part for part in ('HAA', 'HFE', 'KFE') for leg in ('LF', 'LH', 'RF', 'RH')]
ROBOTS = {
    'spot': dict(checkpoint='Spot', menagerie='boston_dynamics_spot', model='spot.xml', title='Boston Dynamics Spot',
        config='spot.py', joints=SPOT_JOINTS, nominal=[.1, -.1, .1, -.1, .9, .9, 1.1, 1.1, -1.5, -1.5, -1.5, -1.5],
        action_scale=.2, simulation_dt=.002, decimation=10),
    'anymal_b': dict(checkpoint='Anymal-B', menagerie='anybotics_anymal_b', model='anymal_b.xml',
        title='ANYbotics ANYmal B', config='anymal.py', joints=ANYMAL_JOINTS,
        nominal=[0.]*4 + [.4, -.4, .4, -.4] + [-.8, .8, -.8, .8],
        action_scale=.5, simulation_dt=.005, decimation=4),
    'anymal_c': dict(checkpoint='Anymal-C', menagerie='anybotics_anymal_c', model='anymal_c.xml',
        title='ANYbotics ANYmal C', config='anymal.py', joints=ANYMAL_JOINTS,
        nominal=[0.]*4 + [.4, -.4, .4, -.4] + [-.8, .8, -.8, .8],
        action_scale=.5, simulation_dt=.005, decimation=4),
}


def pinned_file(store, source, name, download):
    """A checksum-pinned file of the source, downloaded once."""
    entry = next(item for item in source['files'] if item['id'] == name)
    path = store/'downloads'/source['id']/name/Path(entry.get('filename', entry['url'])).name
    if not path.is_file():
        if not download:
            raise FileNotFoundError('Run with --download first: ' + str(path))
        path.parent.mkdir(parents=True, exist_ok=True)
        partial = path.with_suffix('.partial')
        with urllib.request.urlopen(entry['url'], timeout=60) as response:
            partial.write_bytes(response.read())
        if digest(partial) != entry['sha256']:
            partial.unlink()
            raise ValueError('Unexpected checksum: ' + entry['url'])
        partial.replace(path)
    if digest(path) != entry['sha256']:
        raise ValueError('Changed download: ' + str(path))
    return path


def write_actor(checkpoint, output):
    """The actor's linear layers of an rsl_rl checkpoint."""
    import torch

    state = torch.load(checkpoint, map_location='cpu', weights_only=True)['model_state_dict']
    np.savez(output, **{key: value.double().numpy() for key, value in state.items() if key.startswith('actor.')})
    return output


def write_actuator_network(network, output):
    """Weights of the TorchScript actuator network; the script itself is not run."""
    import torch

    state = torch.jit.load(network, map_location='cpu').state_dict()
    np.savez(output, **{key: (value.reshape(-1) if key.endswith('_scale') else value).double().numpy()
                        for key, value in state.items()})
    return output


def knee_table(config):
    """Spot's angle/torque table, read as data from the Isaac Lab source."""
    for node in ast.parse(config.read_text()).body:
        if isinstance(node, ast.Assign) and node.targets[0].id == 'joint_parameter_lookup':
            return [[row[0], row[2]] for row in ast.literal_eval(node.value)]
    raise ValueError('No knee table in ' + str(config))


def training_model(document):
    """Unit torque motors instead of the position actuators, and firm feet as in the training.

    The keyframe belongs to the position actuators and goes with them. Menagerie's feet are so soft that they
    sink in 2 cm; ANYmal B and Spot then rest on their shins and slide instead of stepping.
    """
    without_lights(document)
    feet = [geom for group in document.iter('default') if group.get('class') == 'foot' for geom in group.findall('geom')]
    if len(feet) != 1 or feet[0].get('solimp') is None:
        raise ValueError('Expected one soft foot contact')
    del feet[0].attrib['solimp']
    for body in document.iter('body'):
        for light in body.findall('light'):
            body.remove(light)
    actuators = document.find('actuator')
    joints = [position.get('joint') for position in actuators.findall('position')]
    if len(joints) != 12 or len(actuators) != 12:
        raise ValueError('Expected twelve position actuators')
    for element in list(actuators):
        actuators.remove(element)
    for joint in joints:
        ET.SubElement(actuators, 'motor', name=joint, joint=joint, gear='1')
    keyframe = document.find('keyframe')
    if keyframe is not None:
        document.remove(keyframe)


def provision(store, download, robot):
    spec, isaaclab, menagerie = ROBOTS[robot], load_source('isaaclab'), load_source('mujoco_menagerie')
    lab, root = source_checkout(isaaclab, store, download), source_checkout(menagerie, store, download)
    config = lab/ROBOTS_DIRECTORY/spec['config']
    vendor = root/spec['menagerie']/spec['model']
    name = 'policy_isaaclab_'+robot
    output = output_directory(store, name, menagerie)
    native = derived_model(vendor, output, robot+'_robot.xml', training_model)
    checkpoint = pinned_file(store, isaaclab, spec['checkpoint'], download)
    actor = write_actor(checkpoint, output/'actor.npz')
    resources = [config, lab/'LICENSE', vendor.parent/'LICENSE', checkpoint, actor,
                 *[path for path in (vendor.parent/'assets').rglob('*') if path.is_file()]]
    if robot == 'spot':
        table = knee_table(config)
        actuator = dict(kind='table_pd', kps=[60.]*12, kds=[1.5]*12,
                        effort_limits=[45.]*8 + [max(row[1] for row in table)]*4,
                        table_joints=spec['joints'][8:], torque_table=table)
    else:
        source_network = pinned_file(store, isaaclab, 'anydrive_3_lstm', download)
        network = write_actuator_network(source_network, output/'anydrive.npz')
        actuator = dict(kind='series_elastic_network', network=str(network.resolve()), effort_nm=80., stall_nm=120.,
                        no_load_rad_s=7.5)
        resources += [source_network, network]
    contract = dict(controller='isaaclab', checkpoint=str(actor.resolve()), policy_repository=isaaclab['repository'],
        policy_revision=isaaclab['revision'], policy_task='Isaac-Velocity-Flat-%s-v0' % spec['checkpoint'],
        joint_names=spec['joints'], actuator_names=spec['joints'], nominal=spec['nominal'],
        action_scale=spec['action_scale'], simulation_dt=spec['simulation_dt'], decimation=spec['decimation'],
        actuator=actuator, command_limits=[1., .5, 1.], command_timeout_s=.5, max_tilt_rad=.9,
        lab_changes=['asset directory made absolute; the selected world owns floor and lights',
                     'the Menagerie position actuators become unit torque motors driven by the actuator model of '
                     'the training; joint damping and friction stay as in the source model',
                     'the soft foot contact of the source model (solimp 0.015 1 at the foot radius) returns to the '
                     'MuJoCo default, because the training used rigid contacts',
                     'policy and actuator network evaluated in NumPy from the published weights',
                     'zero startup command; operator command watchdog; command range narrower than in training',
                     'latched finite-state/fall stop; explicit reset'],
        privileged_observations=['true base linear velocity from the simulator'])
    return publish(store, menagerie, robot, name, spec['title'], native, vendor, root, contract, resources,
        dict(max_speed=1., max_angular_speed=1., max_accel=1., max_angular_accel=2.),
        ' (Menagerie model) with the flat-ground velocity policy NVIDIA publishes for Isaac Lab and the actuator '
        'model of that training. MuJoCo Display stays passive until Native locomotion is enabled before Run. '
        'Drive/WASD, strafe, Stop, command watchdog and Reset are implemented. The policy uses the true base '
        'velocity of the simulator; terrain, sensors, SLAM and navigation validation is deferred.',
        dict(robot_class='legged'))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--robot', choices=['all', *ROBOTS], default='all')
    parser.add_argument('--download', action='store_true', help='Fetch the pinned upstream files first')
    parser.add_argument('--store', type=Path, default=Path(os.environ.get(
        'ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))/'external_assets')
    args = parser.parse_args()
    store = args.store.resolve()
    if store.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Robot assets must remain on the mounted SSD')
    with (store/'locks/provision.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        for robot in ROBOTS if args.robot == 'all' else [args.robot]:
            print(json.dumps(provision(store, args.download, robot), indent=2), flush=True)


if __name__ == '__main__':
    main()
