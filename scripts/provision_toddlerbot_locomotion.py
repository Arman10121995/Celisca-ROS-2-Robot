#!/usr/bin/env python3
"""Install the Menagerie ToddlerBot 2XC and 2XM with the walking policy their project publishes.

The checkpoint, the servo constants and the licence are fetched by checksum
from the ToddlerBot project and stay on the SSD. The policy file is read as
ONNX; nothing from the project is executed.

The project publishes no 2XM policy. The 2XM has the links and the pose of the
2XC with other hip and arm servos, and the 2XC policy walks it once the right
hip roll, whose axis points the other way, is mirrored.
"""
import argparse
import fcntl
import io
import json
import os
from pathlib import Path
import zipfile

import yaml

from provision_extension_assets import load_source, source_checkout
from provision_isaaclab_locomotion import pinned_file
from provision_native_motion import derived_model, names, output_directory, publish, without_lights

TRAINED = 'toddlerbot_2xc'
ROBOTS = {TRAINED: ('ToddlerBot 2XC', ' (Menagerie model) with the walking policy and'),
          'toddlerbot_2xm': ('ToddlerBot 2XM', ' (Menagerie model) with the walking policy of its 2XC sibling and')}
# Servo constants of the project's default.yml, by the names of the runtime's motor model.
SERVO = dict(tau_max='tau_max', speed_max='q_dot_max', tau_at_speed_max='tau_q_dot_max',
             speed_at_tau_max='q_dot_tau_max', tau_brake_max='tau_brake_max')
SOLE = dict(type='box', size='0.055 0.021 0.007', pos='0.039 0 -0.032')


def training_model(document):
    """The training's box soles in place of the collision meshes."""
    without_lights(document)
    soles = [geom for geom in document.iter('geom') if (geom.get('name') or '').endswith('_ankle_roll_link_collision')]
    if len(soles) != 2 or any(sole.get('contype') != '1' for sole in soles):
        raise ValueError('Expected two colliding feet')
    for sole in soles:
        for key in ('mesh', 'quat'):
            del sole.attrib[key]
        sole.attrib.update(SOLE)


def archive_member(archive, name):
    with zipfile.ZipFile(archive) as bundle:
        matches = [item for item in bundle.namelist() if Path(item).name == name]
        if len(matches) != 1:
            raise ValueError('Expected one %s in %s' % (name, archive))
        return bundle.read(matches[0])


def joint_signs(model, trained, motors):
    """-1 for a motor whose axis points the other way than on the trained robot."""
    signs = []
    for motor in motors:
        axis, reference = model.joint(motor).axis, trained.joint(motor).axis
        cosine = float(axis @ reference)
        if abs(abs(cosine) - 1) > 1e-6:
            raise ValueError('Another axis than on the trained robot: ' + motor)
        signs.append(1. if cosine > 0 else -1.)
    return signs


def provision(store, robot, download):
    import mujoco

    project, menagerie = load_source('toddlerbot'), load_source('mujoco_menagerie')
    root = source_checkout(menagerie, store, download)
    vendor = root/robot/(robot+'.xml')
    name = 'policy_'+robot
    output = output_directory(store, name, menagerie)
    native = derived_model(vendor, output, robot+'_robot.xml', training_model)
    archive, constants, licence = (pinned_file(store, project, key, download)
                                   for key in ('walk_2xc', 'motors', 'license'))
    checkpoint = output/'policy.onnx'
    checkpoint.write_bytes(archive_member(archive, 'model_best.onnx'))
    training = json.load(io.BytesIO(archive_member(archive, 'env_config.json')))
    action, observation, scales = training['action'], training['obs'], training['obs_scales']
    if action['action_parts'] != ['leg'] or action['n_steps_delay'] != 1 or not observation['use_phase_signal']:
        raise ValueError('Unexpected training configuration')
    if any(scales[key] != 1 for key in ('dof_pos', 'ang_vel', 'quat')):
        raise ValueError('Unexpected observation scales')
    config = yaml.safe_load(constants.read_text())
    servos = config['actuators']
    changes = [] if robot == TRAINED else [pinned_file(store, project, 'motors_'+robot.split('_')[1], download)]
    for path in changes:
        for motor, change in yaml.safe_load(path.read_text())['motors'].items():
            config['motors'][motor].update(change)
    model = mujoco.MjModel.from_xml_path(str(native))
    motors = names(model, mujoco.mjtObj.mjOBJ_ACTUATOR, model.nu)
    specs = [config['motors'][motor] for motor in motors]
    home = model.key('home').qpos
    nominal = [float(home[model.joint(motor).qposadr[0]]) for motor in motors]
    if any(abs(value - spec['home_pos']) > 1e-6 for value, spec in zip(nominal, specs)):
        raise ValueError('The Menagerie keyframe differs from the pose of the training')
    signs = joint_signs(model, mujoco.MjModel.from_xml_path(str(root/TRAINED/(TRAINED+'.xml'))), motors)
    motor_model = {key: [float(servos[spec['motor']][source]) for spec in specs] for key, source in SERVO.items()}
    motor_model['kp'] = [spec['kp']/servos['kp_ratio'] for spec in specs]
    motor_model['kd'] = [spec['kd']/servos['kd_ratio'] + servos[spec['motor']]['kd_min'] for spec in specs]
    walk_x, walk_y, trained_turn = (training['commands']['command_range'][index][1]
                            for index in training['commands']['command_obs_indices'])
    # The policy turns 1 rad/s to the left but falls after 3 to 4 s at -1 rad/s; -0.8 rad/s held for 30 s.
    limits = [walk_x, walk_y, min(trained_turn, .6)]
    contract = dict(controller='toddlerbot', checkpoint=str(checkpoint.resolve()),
        policy_repository=project['repository'], policy_revision=project['revision'],
        policy_checkpoint=archive.stem, joint_names=motors, actuator_names=motors, nominal=nominal,
        policy_joints=[motor for motor, spec in zip(motors, specs) if spec['group'] == 'leg'],
        # The project's deployment hides the neck and arm angles, which the policy does not move.
        masked_joints=[motor for motor, spec in zip(motors, specs) if spec['group'] in ('neck', 'arm')],
        observation=['phase', 'command', 'motor_pos', 'motor_vel', 'action', 'gyro', 'orientation'],
        joint_signs=signs, frame_stack=observation['frame_stack'], velocity_scale=scales['dof_vel'],
        gait=dict(period_s=action['cycle_time']), motors=motor_model,
        back_drive_ratio=servos['passive_active_ratio'], action_scale=action['action_scale'], simulation_dt=.001,
        control_dt=training['sim']['timestep']*action['n_frames'], command_limits=limits, command_timeout_s=.5,
        max_tilt_rad=.9,
        lab_changes=['asset directory made absolute; the selected world owns floor and lights',
                     'the soles collide as the boxes of the training model instead of as meshes',
                     'physics at 1 ms as in the MuJoCo simulation of the project (training 5 ms)',
                     'zero startup command; operator command watchdog',
                     'turn rate limited to 0.6 rad/s (training 1.0): the policy falls at -1.0 rad/s',
                     'latched finite-state/fall stop; explicit reset'])
    if robot != TRAINED:
        contract['lab_changes'].append('policy of the 2XC on the 2XM: servo constants of the 2XM, right hip roll mirrored')
    resources = [checkpoint, archive, constants, *changes, licence, vendor.parent/'LICENSE',
                 *[path for path in (vendor.parent/'assets').rglob('*') if path.is_file()]]
    return publish(store, menagerie, robot, name, ROBOTS[robot][0], native, vendor, root, contract, resources,
        dict(max_speed=limits[0], max_angular_speed=limits[2], max_accel=.2, max_angular_accel=2.),
        ROBOTS[robot][1]+' the Dynamixel servo model its project publishes. MuJoCo '
        'Display stays passive until Native locomotion is enabled before Run. Drive/WASD, strafe, Stop, command '
        'watchdog and Reset are implemented; the robot either walks (0.1 m/s) or turns. Terrain, sensors, SLAM and '
        'navigation validation is deferred.', dict(robot_class='legged'))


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
        for robot in ROBOTS:
            print(json.dumps(provision(store, robot, args.download), indent=2), flush=True)


if __name__ == '__main__':
    main()
