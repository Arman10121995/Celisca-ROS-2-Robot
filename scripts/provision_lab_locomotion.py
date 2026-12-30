#!/usr/bin/env python3
"""Install Menagerie robots with walking policies trained in the lab (legged-train).

Each robot runs on the plant its policy was trained on: the Menagerie model
with the training template's in-step PD actuators (robot_lab_adapter.legged_native).
The policies are in src/robot_lab_adapter/policies/lab_native. The Menagerie
source profiles stay as they are.

A URDF robot whose policy moves only some of its joints gets a copy of its installed
model with the other joints locked, as in the training. Its policy is in
src/robot_lab_adapter/policies/rl_sar and runs in Loc on MuJoCo and Isaac.
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import shutil

from provision_extension_assets import (checkpoint_robots, digest, load_source, robot_entity, source_checkout,
                                        write_json)
from provision_native_motion import output_directory, publish

POLICIES = Path(__file__).resolve().parents[1]/'src/robot_lab_adapter/policies/lab_native'
URDF_POLICIES = POLICIES.parent/'rl_sar'
ROBOTS = {
    'barkour_vb': dict(profile='menagerie_google_barkour_vb', menagerie='google_barkour_vb',
                       title='Google Barkour vB', command_limits=[1., .5, .7]),
    'barkour_v0': dict(profile='menagerie_google_barkour_v0', menagerie='google_barkour_v0',
                       title='Google Barkour v0', command_limits=[1., .5, .7]),
    'op3': dict(profile='menagerie_robotis_op3', menagerie='robotis_op3', title='ROBOTIS OP3',
                command_limits=[.5, .3, .7]),
}
URDF_ROBOTS = {
    'valkyrie': dict(profile='asset_val_description_valkyrie_sim', source='robot_assets', policy='valkyrie_lab_walk',
                     title='NASA Valkyrie', robot_class='humanoid'),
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


def provision_urdf(store, robot, policies=URDF_POLICIES):
    """The installed URDF of *robot* with every joint its policy does not move locked, as a Loc profile."""
    import yaml
    from robot_lab_adapter.legged_native import locked_urdf
    from robot_lab_adapter.legged_policy import PolicyContract
    from robot_lab_adapter.legged_templates import TEMPLATES

    spec, source = URDF_ROBOTS[robot], load_source(URDF_ROBOTS[robot]['source'])
    name, directory = 'policy_lab_'+robot, Path(policies)/spec['policy']
    trained = json.loads((directory/'source.json').read_text())
    if (trained['profile'] != name or trained['trained_profile'] != spec['profile']
            or trained['onnx_sha256'] != digest(directory/'policy.onnx')):
        raise ValueError('The policy was not trained for this robot: ' + str(directory))
    joints, locked = PolicyContract.load(directory).training_joint_names(), TEMPLATES[spec['profile']]['locked']
    if list(joints) != list(TEMPLATES[spec['profile']]['joints']):
        raise ValueError('Policy joint order differs from training: ' + robot)
    parent = yaml.safe_load((store/'installed/robots.yaml').read_text())['robots'][spec['profile']]
    # Older installed profiles carry the revision in the model path.
    expected = store / 'models' / spec['profile'] / source['revision'] / 'model.urdf'
    if (parent.get('source_id') != source['id']
            or parent.get('source_revision', source['revision']) != source['revision']
            or Path(parent['xacro']).resolve() != expected.resolve()):
        raise ValueError('Installed parent differs from pinned source: ' + robot)
    model = output_directory(store, name, source)/'model.urdf'
    model.write_text(locked_urdf(Path(parent['xacro']).read_text(), joints, locked['angles'], locked['colliding']))
    profile = dict(package='robot_lab_robots', xacro=str(model), name=name, source_id=source['id'],
        source_revision=source['revision'], source_entry=parent['source_entry'], supported_simulators=['mujoco', 'isaac'],
        supported_modes=['display', 'loc'], default_mode='loc', features=['legged_policy'],
        implementation_state='implemented', validation_state='pending',
        notes='%s with a flat-ground walking policy trained in this lab. The policy moves %d leg joints; every other '
              'joint is locked and only the soles collide, as in the training. Loc runs the policy on MuJoCo and '
              'Isaac. SLAM and navigation validation is deferred.' % (spec['title'], len(joints)))
    evidence = store/'installed/checks'/(name+'.json')
    write_json(evidence, dict(source_id=source['id'], revision=source['revision'], parent_profile=spec['profile'],
        parent_model_sha256=digest(Path(parent['xacro'])), model_sha256=digest(model),
        policy_sha256=trained['onnx_sha256'], moving_joints=joints, locked=locked,
        implementation_state='implemented', runtime_mission_qualified=False))
    row = robot_entity(name, profile, source, parent['source_entry'], evidence)
    row.update(robot_class=spec['robot_class'], command_interfaces=['geometry_msgs/Twist'])
    checkpoint_robots(store, {name: profile}, [row], [dict(source_id=source['id'], revision=source['revision'],
        entry=name, status='installed', check=str(evidence), profiles=[dict(id=name, kind='robot',
            support='MuJoCo and Isaac Loc; explicit experimental motion', notes=profile['notes'])])])
    return dict(profile=name, model=str(model), policy=str(directory))


def selected_robots(requested, policies=URDF_POLICIES):
    """Include optional URDF releases only when their directory has been published."""
    selected = list(ROBOTS) if requested == 'all' else [requested]
    for robot, spec in URDF_ROBOTS.items():
        if requested not in ('all', robot):
            continue
        folder = Path(policies) / spec['policy']
        if not folder.exists() and requested == 'all':
            continue
        missing = [name for name in ('source.json', 'policy.onnx', 'config.yaml', 'base.yaml')
                   if not (folder / name).is_file()]
        if missing:
            raise ValueError(f'No complete walking policy for {robot} in {folder}. Missing {", ".join(missing)}')
        if requested == 'all':
            selected.append(robot)
    return selected


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--robot', choices=['all', *ROBOTS, *URDF_ROBOTS], default='all')
    parser.add_argument('--download', action='store_true', help='Fetch the pinned upstream files first')
    parser.add_argument('--store', type=Path, default=Path(os.environ.get(
        'ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))/'external_assets')
    args = parser.parse_args()
    store = args.store.resolve()
    if store.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Robot assets must remain on the mounted SSD')
    try:
        selected = selected_robots(args.robot)
    except ValueError as exc:
        parser.error(str(exc))
    (store/'locks').mkdir(parents=True, exist_ok=True)
    with (store/'locks/provision.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        for robot in selected:
            result = provision_urdf(store, robot) if robot in URDF_ROBOTS else provision(store, args.download, robot)
            print(json.dumps(result, indent=2), flush=True)


if __name__ == '__main__':
    main()
