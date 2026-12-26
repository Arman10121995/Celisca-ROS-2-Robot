#!/usr/bin/env python3
"""Install the Menagerie Cassie with a walking policy published by Oregon State's apex project.

The checkpoint and the licence are fetched by checksum and stay on the SSD. The
checkpoint is a pickled PyTorch module; it is read as data with inert stand-ins
for its classes, so nothing from the project is executed.
"""
import argparse
import collections
import fcntl
import json
import math
import os
from pathlib import Path
import pickle
import struct

import numpy as np

from provision_extension_assets import load_source, source_checkout
from provision_isaaclab_locomotion import pinned_file
from provision_native_motion import derived_model, output_directory, publish, without_lights

ROBOT, MODEL = 'agility_cassie', 'cassie.xml'
SIDES = ('left', 'right')
MOTORS = [side+'-'+joint for side in SIDES for joint in ('hip-roll', 'hip-yaw', 'hip-pitch', 'knee', 'foot')]
PASSIVE = [side+'-'+joint for side in SIDES for joint in ('shin', 'tarsus', 'foot')]
# The source's own floor collides with every group; a lab world's 1/1 geoms would miss the legs. These masks
# keep the pairs of the source within the robot and add the world, by (contype, conaffinity).
MASKS = {('1', None): ('0', '1'), ('2', '4'): ('2', '5'), ('4', '2'): ('4', '3')}
STORAGES = {'FloatStorage': np.float32, 'DoubleStorage': np.float64, 'LongStorage': np.int64}


class Inert:
    """Stands in for every class of the checkpoint and only keeps its state."""

    def __init__(self, *args, **kwargs):
        pass

    def __setstate__(self, state):
        self.__dict__.update(state if isinstance(state, dict) else {'state': state})


class Tensor(Inert):
    def __init__(self, storage, offset, size, stride, *rest):
        (self.kind, self.key), self.offset, self.size, self.stride = storage, offset, size, stride


class Reader(pickle.Unpickler):
    def find_class(self, module, name):
        if (module, name) == ('collections', 'OrderedDict'):
            return collections.OrderedDict
        if (module, name) == ('torch._utils', '_rebuild_tensor_v2'):
            return Tensor
        if (module, name) == ('torch._utils', '_rebuild_parameter'):
            return lambda data, *rest: data
        if module == 'torch' and name in STORAGES:
            return name
        return type(name, (Inert,), {})

    def persistent_load(self, identity):
        return identity[1] if identity[0] == 'module' else (identity[1], identity[2])


def module_tensors(path):
    """Tensors of a module saved whole in PyTorch's old format, by attribute path."""
    with path.open('rb') as stream:
        for _header in range(3):  # magic number, protocol version, system information
            Reader(stream).load()
        module, keys, found = Reader(stream).load(), Reader(stream).load(), {}

        def visit(value, name):
            if isinstance(value, Tensor):
                found[name] = value
            elif isinstance(value, (Inert, dict)):
                for key, item in (value if isinstance(value, dict) else value.__dict__).items():
                    visit(item, name+'.'+str(key) if name else str(key))
        visit(module, '')
        kinds, data = {tensor.key: STORAGES[tensor.kind] for tensor in found.values()}, {}
        for key in keys:
            count, = struct.unpack('<q', stream.read(8))
            dtype = np.dtype(kinds[key])
            data[key] = np.frombuffer(stream.read(count*dtype.itemsize), dtype)
    result = {}
    for name, tensor in found.items():
        index = np.full(tensor.size, tensor.offset)
        for axis, stride in enumerate(tensor.stride):
            index = index + stride*np.arange(tensor.size[axis]).reshape([-1]+[1]*(len(tensor.size)-axis-1))
        result[name] = data[tensor.key][index].astype(np.float64)
    return result


def write_actor(checkpoint, output):
    """The feed-forward actor's layers in order, with its observation normalisation."""
    tensors = module_tensors(checkpoint)
    layers = ['_modules.actor_layers._modules.0', '_modules.actor_layers._modules.1', '_modules.means']
    expected = {layer+'._parameters.'+part for layer in layers for part in ('weight', 'bias')}
    # The running statistics of the training stay in the checkpoint but not in its inference.
    if set(tensors) != expected | {'obs_mean', 'obs_std', 'welford_state_mean', 'welford_state_mean_diff'}:
        raise ValueError('Unexpected checkpoint: ' + ', '.join(sorted(tensors)))
    np.savez(output, obs_mean=tensors['obs_mean'], obs_std=tensors['obs_std'],
             **{'actor.%d.%s' % (index, part): tensors[layer+'._parameters.'+part]
                for index, layer in enumerate(layers) for part in ('weight', 'bias')})
    return output


def for_lab_worlds(document):
    """The selected world owns lights and floor and is solid to the pelvis and both legs."""
    without_lights(document)
    if any(geom.get('type') == 'plane' for geom in document.iter('geom')):
        raise ValueError('Expected a robot without a floor')
    solid = [geom for geom in document.iter('geom') if geom.get('contype', '0') != '0']
    if sorted((geom.get('contype'), geom.get('conaffinity') or '') for geom in solid) != sorted(
            (kind, affinity or '') for kind, affinity in MASKS):
        raise ValueError('Unexpected collision classes')
    for geom in solid:
        kind, affinity = MASKS[geom.get('contype'), geom.get('conaffinity')]
        geom.attrib.update(contype=kind, conaffinity=affinity)


def provision(store, download):
    import mujoco

    apex, menagerie = load_source('osu_apex'), load_source('mujoco_menagerie')
    root = source_checkout(menagerie, store, download)
    vendor = root/ROBOT/MODEL
    name = 'policy_'+ROBOT
    output = output_directory(store, name, menagerie)
    native = derived_model(vendor, output, ROBOT+'_robot.xml', for_lab_worlds)
    checkpoint, licence = (pinned_file(store, apex, key, download) for key in ('walk_neutral', 'license'))
    actor = write_actor(checkpoint, output/'actor.npz')
    model = mujoco.MjModel.from_xml_path(str(native))
    home = model.key('home').qpos
    motors = [model.actuator(motor) for motor in MOTORS]
    limits = [1., 0., .4]
    contract = dict(controller='cassie', checkpoint=str(actor.resolve()), policy_repository=apex['repository'],
        policy_revision=apex['revision'], joint_names=MOTORS, actuator_names=MOTORS, passive_joints=PASSIVE,
        nominal=[float(home[model.joint(motor).qposadr[0]]) for motor in MOTORS],
        # The fixed pose and gains of the project's Cassie environment.
        action_offset=[.0045, 0., .4973, -1.1997, -1.5968]*2,
        kps=[100., 100., 88., 96., 50.]*2, kds=[10., 10., 8., 9.6, 5.]*2,
        gears=[float(motor.gear[0]) for motor in motors],
        motor_torque_nm=[float(motor.ctrlrange[1]) for motor in motors],
        motor_no_load_rad_s=[float(motor.user[0])*2*math.pi/60 for motor in motors], torque_delay_steps=6,
        # The project steps at a rate of 1 to 2. At 1.5 this model takes harder shoves
        # and stays up on a floor of friction 0.3, where a rate of 1 falls.
        gait=dict(length=27, step=1.5), simulation_dt=float(model.opt.timestep), decimation=60,
        command_limits=limits, reverse_limit=.3, command_timeout_s=.5, max_tilt_rad=.9,
        lab_changes=['asset directory made absolute; the selected world owns floor and lights',
                     'collision masks remapped so that ordinary world geometry touches the legs',
                     'zero startup command; operator command watchdog',
                     'a commanded yaw rate turns the heading in which the policy observes its orientation',
                     'latched finite-state/fall stop; explicit reset'])
    resources = [checkpoint, actor, licence, vendor.parent/'LICENSE',
                 *[path for path in (vendor.parent/'assets').rglob('*') if path.is_file()]]
    return publish(store, menagerie, ROBOT, name, 'Agility Cassie', native, vendor, root, contract, resources,
        dict(max_speed=limits[0], max_angular_speed=limits[2], max_accel=.5, max_angular_accel=1.),
        ' (Menagerie model) with a walking policy of Oregon State\'s apex project. MuJoCo Display stays passive '
        'until Native locomotion is enabled before Run. Drive/WASD, Stop, command watchdog and Reset are '
        'implemented; the robot steps in place at zero speed and does not sidestep. The policy sees the '
        'simulator\'s true base velocity. Terrain, sensors, SLAM and navigation validation is deferred.',
        dict(robot_class='legged'))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--download', action='store_true', help='Fetch the pinned upstream files first')
    parser.add_argument('--store', type=Path, default=Path(os.environ.get(
        'ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))/'external_assets')
    args = parser.parse_args()
    store = args.store.resolve()
    if store.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Robot assets must remain on the mounted SSD')
    with (store/'locks/provision.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        print(json.dumps(provision(store, args.download), indent=2), flush=True)


if __name__ == '__main__':
    main()
