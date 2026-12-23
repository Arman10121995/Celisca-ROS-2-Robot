#!/usr/bin/env python3
"""Install the native MuJoCo robots whose motion comes from a published policy or a lab controller.

- pnd_adam_lite, fourier_n1: the vendor's walking policy on the vendor's own model.
- robot_soccer_kit: a velocity drive for the Menagerie omnidirectional base.
- skydio_x2, crazyflie_2: velocity flight for the Menagerie quadrotors.

The Menagerie source profiles stay as they are; each robot here is a second
profile of the same family. Downloads and derived models remain on the SSD.
"""
import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml

from provision_extension_assets import (checkpoint_robots, digest, load_source, robot_entity, source_checkout,
                                        write_json, write_yaml)

SIDES = ('left', 'right')
LEG = ('hip_pitch', 'hip_roll', 'hip_yaw', 'knee_pitch', 'ankle_roll', 'ankle_pitch')
ARM = ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch', 'wrist_yaw')
# The rollers inherit the wheel motors' friction and rotor inertia from the
# class-wide joint default of the source model, and then hardly turn.
ROLLER = dict(frictionloss='0.0001', armature='0.000001')
FLIGHT = {
    'skydio_x2': dict(menagerie='skydio_x2', model='x2.xml', title='Skydio X2', simulation_dt=.005,
        actuators=['thrust1', 'thrust2', 'thrust3', 'thrust4'], command_limits=[1., 1., .6, .8],
        acceleration_limits=[1., 1., 1., 1.], bandwidth=dict(position=1.5, tilt=8., yaw=2.),
        lead=.5, tilt=.35),
    'crazyflie_2': dict(menagerie='bitcraze_crazyflie_2', model='cf2.xml', title='Bitcraze Crazyflie 2',
        simulation_dt=.002, actuators=['body_thrust', 'x_moment', 'y_moment', 'z_moment'],
        command_limits=[.3, .3, .3, .4], acceleration_limits=[.1, .1, .3, .15],
        bandwidth=dict(position=.4, tilt=2., yaw=.8), lead=.3, tilt=.1),
}


def derived_model(path, output, name, edit):
    """Write a copy of a source MJCF with absolute asset directories and one declared edit."""
    root = ET.parse(path).getroot()
    compiler = root.find('compiler')
    for key in ('meshdir', 'texturedir', 'assetdir'):
        if compiler.get(key):
            compiler.set(key, str((path.parent/compiler.get(key)).resolve()))
    edit(root)
    native = output/name
    ET.ElementTree(root).write(native)
    return native


def without_lights(root):
    world = root.find('worldbody')
    for light in world.findall('light'):
        world.remove(light)


def names(model, kind, count):
    import mujoco
    return [mujoco.mj_id2name(model, kind, index) for index in range(count)]


def publish(store, source, robot, name, title, native, vendor, root, contract, resources, drive, notes, entity):
    """Contract, display description, catalog profile and import receipt of one robot."""
    import mujoco
    from robot_lab_utils.native_mjcf_assets import export_display_urdf

    output = native.parent
    model = mujoco.MjModel.from_xml_path(str(native))
    description = output/'display.urdf'
    geometry = export_display_urdf(model, description)
    resources = sorted({path.resolve() for path in [native, vendor, *resources]})
    contract = dict(schema_version=1, robot=robot, repository=source['repository'], revision=source['revision'],
                    native_model=str(native.resolve()), vendor_model=str(vendor.resolve()), **contract,
                    resources=[dict(path=str(path), sha256=digest(path)) for path in resources],
                    qualification='implemented experimental controller; no mission qualification')
    manifest = output/'locomotion.yaml'
    write_yaml(manifest, contract)
    entry = str(vendor.relative_to(root))
    profile = dict(package='robot_lab_robots', xacro=str(description), native_mjcf=str(native.resolve()), name=name,
        source_id=source['id'], source_entry=entry, supported_simulators=['mujoco'], supported_modes=['display'],
        supported_modes_by_simulator={'mujoco': ['display']}, default_mode='display', spawn={'z': '0.0'},
        features=['native_locomotion', *entity.pop('features', [])], locomotion_policy_config=str(manifest),
        locomotion_drive_limits=drive, implementation_state='implemented', validation_state='pending',
        notes=title+notes)
    evidence = store/'installed/checks'/(name+'.json')
    write_json(evidence, dict(source_id=source['id'], revision=source['revision'], geometry=geometry,
        native_model_sha256=digest(native), vendor_model_sha256=digest(vendor), contract=str(manifest),
        contract_sha256=digest(manifest), implementation_state='implemented', runtime_mission_qualified=False))
    row = robot_entity(name, profile, source, entry, evidence)
    row.update(entity, command_interfaces=['geometry_msgs/Twist'])
    checkpoint_robots(store, {name: profile}, [row], [dict(source_id=source['id'], revision=source['revision'],
        entry=robot, status='installed', check=str(evidence), profiles=[dict(id=name, kind='robot',
            support='MuJoCo Display; explicit experimental motion', notes=profile['notes'])])])
    return dict(profile=name, native_model=str(native), contract=str(manifest))


def output_directory(store, name, source):
    output = store/'models'/name/source['revision']
    output.mkdir(parents=True, exist_ok=True)
    return output


def adam_lite(store, download):
    """PNDbotics Adam Lite legs with the walking policy of pnd_rl_gym, a fork of unitree_rl_gym."""
    import mujoco

    source = load_source('pnd_rl_gym')
    root = source_checkout(source, store, download)
    config_path = root/'deploy/deploy_mujoco/configs/adam_lite_12dof.yaml'
    checkpoint = root/'deploy/pre_train/adam_lite_12dof/confirm.pt'
    directory = root/'resources/robots/adam_lite'
    vendor, urdf = directory/'adam_lite_12dof.xml', directory/'adam_lite_12dof.urdf'
    config = yaml.safe_load(config_path.read_text())
    name = 'policy_pnd_adam_lite'

    def shell_meshes(document):
        # MuJoCo 3.17 refuses the inertia of a few thin decorative meshes; every body has explicit inertia.
        if any(body.find('inertial') is None for body in document.iter('body')):
            raise ValueError('A body takes its inertia from a mesh')
        for mesh in document.find('asset').findall('mesh'):
            mesh.set('inertia', 'shell')
        without_lights(document)

    native = derived_model(vendor, output_directory(store, name, source), 'adam_lite_12dof_robot.xml', shell_meshes)
    model = mujoco.MjModel.from_xml_path(str(native))
    # The model holds waist and arms at a fixed pose with joint equalities; the policy moves the rest.
    held = set(model.eq_obj1id[model.eq_type == mujoco.mjtEq.mjEQ_JOINT].tolist())
    driven = set(model.actuator_trnid[:, 0].tolist())
    if model.nu != int(config['num_actions']) or held & driven or len(held | driven) != model.njnt - 1:
        raise ValueError('Policy/model action dimensions differ: Adam Lite')
    if any(kind == mujoco.mjtGeom.mjGEOM_PLANE for kind in model.geom_type):
        raise ValueError('The selected world owns the floor')
    joints = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, int(j)) for j in model.actuator_trnid[:, 0]]
    authored = {joint.get('name'): joint for joint in ET.parse(urdf).getroot().findall('joint')}
    contract = dict(upstream_config=str(config_path.resolve()), checkpoint=str(checkpoint.resolve()),
        joint_names=joints, actuator_names=names(model, mujoco.mjtObj.mjOBJ_ACTUATOR, model.nu),
        effort_limits=[float(authored[joint].find('limit').get('effort')) for joint in joints],
        command_limits=[.5, .3, .4], command_timeout_s=.5, max_tilt_rad=.9,
        lab_changes=['asset directory made absolute; the selected world owns floor and lights',
                     'mesh inertia="shell", which current MuJoCo needs to load them; bodies keep their inertials',
                     'zero startup command instead of upstream cmd_init',
                     'operator command watchdog; source URDF effort caps; native joint target limits',
                     'latched finite-state/fall stop; explicit reset'])
    resources = [config_path, checkpoint, urdf, root/'LICENSE',
                 *[path for path in (directory/'assets').iterdir() if path.is_file()]]
    return publish(store, source, 'adam_lite', name, 'PNDbotics Adam Lite', native, vendor, root, contract, resources,
        dict(max_speed=.5, max_angular_speed=.4, max_accel=.5, max_angular_accel=.8),
        ' with the vendor walking policy (pnd_rl_gym confirm.pt) on the vendor 12-DOF model. MuJoCo Display stays '
        'passive until Native locomotion is enabled before Run. Drive/WASD, Stop, command watchdog and Reset '
        'are implemented; terrain, sensors, SLAM and navigation validation is deferred.',
        dict(robot_class='humanoid'))


def fourier_n1(store, download):
    """Fourier N1 with the walking policy of the vendor's MuJoCo example; values from its mjsim.py."""
    import mujoco

    source = load_source('fourier_n1_mujoco')
    root = source_checkout(source, store, download)
    vendor = root/'robots/N1/mjcf/N1_raw_refine.xml'
    checkpoint = root/'robots/N1/policy/policy_jit_walk_refine.pt'
    script = root/'src/wiki_grx_mujoco/scripts/mjsim.py'
    name = 'policy_fourier_n1'
    native = derived_model(vendor, output_directory(store, name, source), 'N1_robot.xml', without_lights)
    model = mujoco.MjModel.from_xml_path(str(native))
    parts = ([side+'_'+part for side in SIDES for part in LEG] + ['waist_yaw']
             + [side+'_'+part for side in SIDES for part in ARM])
    joints = [part+'_joint' for part in parts]
    actuators = names(model, mujoco.mjtObj.mjOBJ_ACTUATOR, model.nu)
    ordered = [mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, int(j)) for j in model.actuator_trnid[:, 0]]
    if sorted(ordered) != sorted(joints):
        raise ValueError('Unexpected Fourier N1 actuators')
    upper = [2.618, 1.571, 1.571, 2.356, .436, .785, 2.618, .262, 1.571, 2.356, .436, .785, 2.618]
    lower = [-2.618, -.262, -1.571, -.087, -.436, -.785, -2.618, -1.571, -1.571, -.087, -.436, -.785, -2.618]
    leg = [math.radians(angle) for angle in (-14., 0., 0., 29.5, 0., -13.7)]
    contract = dict(controller='fourier', checkpoint=str(checkpoint.resolve()), joint_names=joints,
        actuator_names=[actuators[ordered.index(joint)] for joint in joints], nominal=leg*2 + [0.]*11,
        kps=[180., 120., 90., 120., 45., 45.]*2 + [90.] + [90., 45., 45., 45., 45.]*2,
        kds=[10., 10., 8., 8., 2.5, 2.5]*2 + [8.] + [8., 2.5, 2.5, 2.5, 2.5]*2,
        effort_limits=[95., 54., 54., 95., 30., 30.]*2 + [54.] + [54., 30., 30., 30., 30.]*2,
        action_low=[value - .5 for value in lower], action_high=[value + .5 for value in upper],
        history=20, ang_vel_scale=.25, dof_vel_scale=.1, clip_observations=100., simulation_dt=.01, decimation=2,
        command_limits=[.5, .3, .6], command_timeout_s=.5, max_tilt_rad=.9,
        lab_changes=['asset directory made absolute; the selected world owns floor and lights',
                     'zero startup command; operator command watchdog',
                     'latched finite-state/fall stop; explicit reset'])
    meshes = [path for path in (root/'robots/N1/meshes').iterdir() if path.is_file()]
    return publish(store, source, 'n1', name, 'Fourier N1', native, vendor, root, contract,
        [checkpoint, script, root/'LICENSE', *meshes],
        dict(max_speed=.5, max_angular_speed=.6, max_accel=.5, max_angular_accel=.8),
        ' with the walking policy of the vendor MuJoCo example (policy_jit_walk_refine.pt) on the vendor 23-DOF '
        'model; the policy moves legs and waist, the arms hold. MuJoCo Display stays passive until Native '
        'locomotion is enabled before Run. Drive/WASD, Stop, command watchdog and Reset are implemented; terrain, '
        'sensors, SLAM and navigation validation is deferred.', dict(robot_class='humanoid'))


def soccer_kit(store, download):
    """Menagerie robot soccer kit with free-turning rollers and a velocity drive."""
    source = load_source('mujoco_menagerie')
    root = source_checkout(source, store, download)
    vendor = root/'robot_soccer_kit/robot_soccer_kit.xml'

    def free_rollers(document):
        rollers = [joint for joint in document.iter('joint') if '_passive' in (joint.get('name') or '')]
        if len(rollers) != 60:
            raise ValueError('Unexpected roller joints: %d' % len(rollers))
        for joint in rollers:
            joint.attrib.update(ROLLER)

    name = 'controlled_robot_soccer_kit'
    native = derived_model(vendor, output_directory(store, name, source), 'robot_soccer_kit_robot.xml', free_rollers)
    contract = dict(controller='omni_drive', wheel_actuators=['wheel%d_speed' % n for n in (1, 2, 3)],
        contact_radius_m=.0345, command_limits=[.35, .35, 2.], acceleration_limits=[.8, .8, 5.],
        command_timeout_s=.5, max_tilt_rad=.9,
        lab_changes=['asset directory made absolute',
                     'the 60 passive rollers get frictionloss 1e-4 and armature 1e-6; the source gives them the '
                     'wheel motors\' 0.1 and 0.005, and the base then reaches about half the commanded speed',
                     'operator command watchdog; latched finite-state/tilt stop; explicit reset'])
    meshes = [path for path in (vendor.parent/'assets').rglob('*') if path.is_file()]
    return publish(store, source, 'robot_soccer_kit', name, 'Robot soccer kit', native, vendor, root, contract,
        [vendor.parent/'LICENSE', *meshes],
        dict(max_speed=.35, max_angular_speed=2., max_accel=.8, max_angular_accel=5.),
        ' (three omnidirectional wheels) with a lab velocity drive. Enable Native locomotion before Run on '
        'MuJoCo Display, then use Drive/WASD and strafe. The passive rollers turn freely, unlike in the source '
        'model. Open loop: no odometry, SLAM or navigation claim; the kicker is held.',
        dict(robot_class='mobile'))


def quadrotor(store, download, robot):
    """Menagerie quadrotor with the lab's velocity flight controller."""
    spec, source = FLIGHT[robot], load_source('mujoco_menagerie')
    root = source_checkout(source, store, download)
    vendor = root/spec['menagerie']/spec['model']
    name = 'controlled_'+robot
    native = derived_model(vendor, output_directory(store, name, source), robot+'_robot.xml', without_lights)
    contract = dict(controller='flight', actuator_names=spec['actuators'], simulation_dt=spec['simulation_dt'],
        command_limits=spec['command_limits'], acceleration_limits=spec['acceleration_limits'],
        bandwidth_rad_s=spec['bandwidth'], max_position_lead_m=spec['lead'], max_command_tilt_rad=spec['tilt'],
        command_timeout_s=.5, max_tilt_rad=.9,
        lab_changes=['asset directory made absolute; the selected world owns the lights',
                     'motors off until an upward command; a lost publisher means hover',
                     'latched finite-state/tilt stop; explicit reset'],
        privileged_observations=['true pose and velocity from the simulator'])
    assets = [path for path in (vendor.parent/'assets').rglob('*') if path.is_file()]
    limits, ramps = spec['command_limits'], spec['acceleration_limits']
    return publish(store, source, robot, name, spec['title'], native, vendor, root, contract,
        [vendor.parent/'LICENSE', *assets],
        dict(max_speed=limits[0], max_angular_speed=limits[3], max_accel=ramps[0], max_angular_accel=ramps[3]),
        ' with a lab velocity-flight controller on the source motors. Enable Native locomotion before Run on '
        'MuJoCo Display, then hold Up in the Drone controls to take off; Down lands it. It hovers without a command. '
        'The controller uses the true state of the simulator: no estimator, wind, PX4 or mission claim.',
        dict(robot_class='aerial', features=['native_flight']))


ROBOTS = dict(pnd_adam_lite=adam_lite, fourier_n1=fourier_n1, robot_soccer_kit=soccer_kit,
              skydio_x2=lambda store, download: quadrotor(store, download, 'skydio_x2'),
              crazyflie_2=lambda store, download: quadrotor(store, download, 'crazyflie_2'))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--robot', choices=['all', *ROBOTS], default='all')
    parser.add_argument('--download', action='store_true', help='Fetch the pinned upstream sources first')
    parser.add_argument('--store', type=Path, default=Path(os.environ.get(
        'ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))/'external_assets')
    args = parser.parse_args()
    store = args.store.resolve()
    if store.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Robot assets must remain on the mounted SSD')
    with (store/'locks/provision.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        for robot in ROBOTS if args.robot == 'all' else [args.robot]:
            print(json.dumps(ROBOTS[robot](store, args.download), indent=2), flush=True)


if __name__ == '__main__':
    main()
