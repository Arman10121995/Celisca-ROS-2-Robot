#!/usr/bin/env python3
"""Install Menagerie robots with walking policies trained in the lab (legged-train).

Each robot runs on the plant its policy was trained on: the Menagerie model
with the training template's in-step PD actuators (robot_lab_adapter.legged_native).
The policies are in src/robot_lab_adapter/policies/lab_native. The Menagerie
source profiles stay as they are.
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import shutil

from provision_extension_assets import digest, load_source, source_checkout
from provision_native_motion import output_directory, publish

POLICIES = Path(__file__).resolve().parents[1]/'src/robot_lab_adapter/policies/lab_native'
ROBOTS = {
    'barkour_vb': dict(profile='menagerie_google_barkour_vb', menagerie='google_barkour_vb',
                       title='Google Barkour vB', command_limits=[1., .5, .7]),
    'barkour_v0': dict(profile='menagerie_google_barkour_v0', menagerie='google_barkour_v0',
                       title='Google Barkour v0', command_limits=[1., .5, .7]),
    'op3': dict(profile='menagerie_robotis_op3', menagerie='robotis_op3', title='ROBOTIS OP3',
                command_limits=[.5, .3, .7]),
}


def provision(store, download, robot):
    import yaml
    from robot_lab_adapter.legged_native import SENSORS, native_plant
    from robot_lab_adapter.legged_policy import PolicyContract
    from robot_lab_adapter.legged_templates import TEMPLATES

    spec, menagerie = ROBOTS[robot], load_source('mujoco_menagerie')
    root = source_checkout(menagerie, store, download)
    template, directory = TEMPLATES[spec['profile']], POLICIES/robot
    source = json.loads((directory/'source.json').read_text())
    if source['profile'] != spec['profile'] or source['onnx_sha256'] != digest(directory/'policy.onnx'):
        raise ValueError('The policy was not trained for this robot: ' + str(directory))
    policy = PolicyContract.load(directory)
    config = next(iter(yaml.safe_load((directory/'config.yaml').read_text()).values()))
    vendor = root/spec['menagerie']/template['native']['model']
    name = 'policy_lab_'+robot
    output = output_directory(store, name, menagerie)
    native = output/(robot+'_robot.xml')
    native.write_text(native_plant(vendor, policy, template['native'].get('colliding')))
    checkpoint = Path(shutil.copyfile(directory/'policy.onnx', output/'policy.onnx'))
    joints = policy.training_joint_names()
    gait = dict(base_hz=policy.gait_hz, stands_at_zero_command=True) if policy.gait_hz else None
    changes = ['asset paths made absolute; the selected world owns floor, lights and solver options',
               'the actuators of the source model become the PD actuators of the training, with its torque limit; '
               'joint damping and armature stay as in the source model',
               'an IMU site at the base frame',
               'zero startup command; operator command watchdog; command range narrower than in training',
               'latched finite-state/fall stop; explicit reset']
    if template['native'].get('colliding'):
        changes.append('only the soles collide, as in the training')
    contract = dict(controller='lab', checkpoint=str(checkpoint.resolve()), trained_by=source['trained_by'],
        training_config=template['source'], training_steps=source['environment_steps'],
        joint_names=joints, actuator_names=[joint+'_pd' for joint in joints],
        nominal=[float(value) for value in policy.default_dof_pos], observation=list(policy.observations),
        observation_scales=dict(ang_vel=config['ang_vel_scale'], commands=config['commands_scale'],
                                dof_pos=config['dof_pos_scale'], dof_vel=config['dof_vel_scale']),
        sensors=SENSORS, action_scale=template['action_scale'], gait=gait, simulation_dt=policy.dt,
        control_dt=policy.dt*policy.decimation, command_limits=spec['command_limits'], command_timeout_s=.5,
        max_tilt_rad=.9, lab_changes=changes)
    resources = [checkpoint, vendor.parent/'LICENSE',
                 *[path for path in (vendor.parent/'assets').rglob('*') if path.is_file()]]
    limits = spec['command_limits']
    return publish(store, menagerie, robot, name, spec['title'], native, vendor, root, contract, resources,
        dict(max_speed=limits[0], max_angular_speed=limits[2], max_accel=1., max_angular_accel=2.),
        ' (Menagerie model) with a flat-ground walking policy trained in this lab with legged-train and MuJoCo '
        "Playground's published configuration. MuJoCo Display stays passive until Native locomotion is enabled "
        'before Run. Drive/WASD, strafe, Stop, command watchdog and Reset are implemented. Terrain, sensors, SLAM '
        'and navigation validation is deferred.', dict(robot_class='legged'))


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
