#!/usr/bin/env python3
"""Install a pinned hand on the lab bench lift for the URDF backends (R5.8): allegro, leap, shadow, robotiq,
robotiq140, umi or dexee."""
import argparse
import fcntl
import hashlib
import importlib
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/robot_lab_utils'))
from robot_lab_utils import hand_bench
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world
from catalog_external_assets import checkout, digest, load_source
from provision_extension_assets import checkpoint_robots, robot_entity, write_json

SOURCE = 'dex_urdf_vendor'
HANDS = dict(
    allegro=dict(
        module='allegro_bench', name='asset_allegro_bench', entry='robots/hands/allegro_hand/allegro_hand_right.urdf',
        license_file='robots/hands/allegro_hand/LICENSE', license_phrases=('Copyright (c) 2016, SimLab', 'Redistribution and use'),
        license='MIT repository; hand directory BSD-3-Clause (SimLab)',
        entity_license='MIT (dex-urdf); Allegro hand files BSD-3-Clause (SimLab)', date='2026-12-10',
        title='Wonik Allegro hand (bench, URDF)',
        changes=[
            'Source Allegro right hand unchanged: sixteen revolute joints, limits, inertias, box and tip-mesh collisions',
            'Lab bench: a fixed post anchored to world and one prismatic lift (0-0.10 m, 100 N, 0.1 m/s), hand palm down with fingers along +x',
            'Finger servos declare %.2f Nm (the Allegro V4 published maximum joint torque, inside the URDF 10 Nm), kp 40 x effort, kd 8 x sqrt(effort), 0.35 rad/s',
            'Grip channels (bounded squeeze across Stop): %s',
            'No MuJoCo world for this bench; the native Menagerie Allegro remains the MuJoCo hand'],
        notes=('Wonik Allegro right hand from dex-urdf (MIT; hand files BSD-3-Clause, SimLab) on a lab bench lift for PyBullet and Isaac. '
               'Source hand mechanics unchanged; declared lab finger servos at the published 0.7 Nm joint torque and a lab lift. '
               'Grasp cycle on the allegro_bench fixture: docs/status/evidence/r58-allegro-urdf-2026-12-10/README.md. '
               'The MuJoCo Allegro is the separate native Menagerie hand.')),
    leap=dict(
        module='leap_bench', name='asset_leap_bench', entry='robots/hands/leap_hand/leap_hand_right.urdf',
        license_file='robots/hands/leap_hand/LICENSE.txt', license_phrases=('Copyright 2023 Ananye Agarwal', 'Permission is hereby granted'),
        license='MIT repository; hand directory MIT (Ananye Agarwal)',
        entity_license='MIT (dex-urdf; LEAP hand files, Ananye Agarwal)', date='2026-12-17',
        title='LEAP hand (bench, URDF)',
        changes=[
            'Source LEAP right hand unchanged: sixteen revolute joints, limits (0.95 Nm, 8.48 rad/s), inertias, box and tip-mesh collisions; joints 0-15 renamed joint_0-joint_15',
            'Lab bench: a fixed post anchored to world and one prismatic lift (0-0.10 m, 100 N, 0.1 m/s), hand palm down with fingers along +x',
            'Finger servos declare %.2f Nm (the source joint limit), kp 40 x effort, kd 8 x sqrt(effort), 0.35 rad/s',
            'Grip channels (bounded squeeze across Stop): %s',
            'No MuJoCo world for this bench'],
        notes=('LEAP right hand from dex-urdf (MIT) on a lab bench lift for PyBullet and Isaac. '
               'Source hand mechanics unchanged, joints renamed joint_0-joint_15; declared lab finger servos at the source 0.95 Nm and a lab lift. '
               'Grasp cycle on the leap_bench fixture: docs/status/evidence/r58-leap-urdf-2026-12-17/README.md.')),
    shadow=dict(
        module='shadow_bench', name='asset_shadow_bench', entry='robots/hands/shadow_hand/shadow_hand_right.urdf',
        license_file='robots/hands/shadow_hand/LICENSE', license_phrases=('Apache License', 'Version 2.0, January 2004'),
        license='MIT repository; hand directory Apache-2.0 (Shadow Robot Company)',
        entity_license='MIT (dex-urdf); Shadow Hand files Apache-2.0', date='2026-12-21',
        title='Shadow Hand (bench, URDF)',
        changes=[
            'Source Shadow Hand E3M5 right kept: forearm, two wrist and twenty-two finger and thumb joints, limits, inertias, primitive and mesh collisions; its own world link and world_joint dropped',
            'Lab bench: a fixed post anchored to world and one prismatic lift (0-0.10 m, 100 N, 0.1 m/s), the forearm along +x and the hand palm down',
            'Finger and thumb servos declare at most %.2f Nm (the source finger limit; THJ1 keeps its 1 Nm), the wrist 10 Nm, kp 40 x effort, kd 8 x sqrt(effort), 0.35 rad/s',
            'Grip channels (bounded squeeze across Stop): %s',
            'J1 and J2 servoed independently as in the source URDF (the real hand couples them through one tendon)',
            'PyBullet solves this bench with 400 solver iterations (at the default 50 the 2 Nm servos let the 120 g fingertips sag up to 0.9 rad) and gives the frame-only ee_link and imu zero mass',
            'Isaac adds the MuJoCo Menagerie Shadow Hand joint armature (0.0002 kg m^2) on every hand joint: without it PhysX held the 17 g middle links 0.25 rad under Home',
            'No MuJoCo world for this bench; the native Menagerie Shadow Hand remains the MuJoCo hand'],
        drive=dict(pybullet_solver_iterations=400),
        notes=('Shadow Hand E3M5 right from dex-urdf (MIT; hand files Apache-2.0) on a lab bench lift for PyBullet and Isaac. '
               'Source hand mechanics kept; declared lab servos (fingers 2 Nm, wrist 10 Nm), J1/J2 independent as in the URDF, '
               'PyBullet with 400 solver iterations, Isaac with the Menagerie joint armature. Grasp cycle on the shadow_bench fixture: docs/status/evidence/r58-shadow-urdf-2026-12-21/README.md. '
               'The MuJoCo Shadow Hand is the separate native Menagerie hand.')),
    robotiq=dict(
        module='robotiq_bench', name='asset_robotiq_bench', source='robotiq_ros',
        entry='grippers/robotiq_description/urdf/robotiq_2f_85_macro.urdf.xacro', mesh_folder='grippers/robotiq_description',
        license_file='grippers/LICENSE', license_phrases=('Copyright (c) 2022, PickNik Robotics', 'Redistribution and use'),
        repository_license={}, license='BSD-3-Clause (grippers directory, PickNik Robotics)',
        entity_license='BSD-3-Clause (robotiq-ros grippers, PickNik Robotics)', date='2026-12-23',
        title='Robotiq 2F-85 gripper (bench, URDF)',
        changes=[
            'Source Robotiq 2F-85 links, joints, limits, inertias and meshes, read from the xacro macro as data; the ros2_control block, the caller\'s base joint and the fingertips\' Gazebo surface blocks (friction 100000) left out',
            'Lab bench: a fixed post anchored to world and one prismatic lift (0-0.10 m, 100 N, 0.1 m/s), gripper pointing down and opening along world y',
            'The one knuckle servo declares %.2f Nm (the source limit is 50 Nm), kp 40 x effort, kd 8 x sqrt(effort), 0.35 rad/s',
            'Grip channels (bounded squeeze across Stop): %s',
            'The five mimic joints follow the left knuckle through a mechanical coupling; the three with multiplier -1 are written about the opposite axis with multiplier 1, the same motion',
            'Isaac adds the MuJoCo Menagerie 2F-85 joint armature (0.005 kg m^2 on the knuckles, 0.001 on the other linkage joints): a PhysX mimic is only as stiff as the joints are heavy, and the bare linkage gave way by up to 0.24 rad',
            'No MuJoCo world for this bench'],
        notes=('Robotiq 2F-85 from Robotiq\'s robotiq-ros (BSD-3-Clause) on a lab bench lift for PyBullet and Isaac. '
               'Source links, limits, inertias and meshes; one declared lab knuckle servo drives the five mimic joints. '
               'Grasp cycle on the robotiq_bench fixture: docs/status/evidence/r58-robotiq-urdf-2026-12-23/README.md.')),
    robotiq140=dict(
        module='robotiq_140_bench', name='asset_robotiq140_bench', source='robotiq_industrial',
        entry='robotiq_2f_140_gripper_visualization/urdf/robotiq_arg2f_140_model_macro.xacro',
        includes=('robotiq_2f_140_gripper_visualization/urdf/robotiq_arg2f.xacro',),
        mesh_folder='robotiq_2f_140_gripper_visualization',
        license_file='LICENSE', license_phrases=('Copyright (c) 2013, ROS-Industrial', 'Redistribution and use'),
        repository_license={}, license='BSD-2-Clause (ROS-Industrial)',
        entity_license='BSD-2-Clause (ros-industrial-attic/robotiq, ROS-Industrial)', date='2026-12-26',
        title='Robotiq 2F-140 gripper (bench, URDF)', arm_map='arm_pick_place_wide',
        arm_use='for table pick and place on PyBullet, Isaac, MuJoCo and Gazebo',
        changes=[
            'Source Robotiq 2F-140 links, joints, limits, inertias and meshes, read from the nested xacro macros as data; the transmission left out, and the two massless pad boxes made part of the inner finger links they are fixed to',
            'Lab bench: a fixed post anchored to world and one prismatic lift (0-0.10 m, 100 N, 0.1 m/s), gripper pointing down and opening along world y',
            'The one knuckle servo declares %.2f Nm (the source limit is 1000 Nm), kp 40 x effort, kd 8 x sqrt(effort), 0.35 rad/s',
            'Grip channels (bounded squeeze across Stop): %s',
            'The five mimic joints follow the left knuckle through a mechanical coupling; those with multiplier -1 are written about the opposite axis with multiplier 1, the same motion',
            'With the source pads the gripper opens 128.5 mm, not the 140 mm of its name',
            'Isaac adds the MuJoCo Menagerie 2F-85 joint armature (0.005 kg m^2 on the knuckles, 0.001 on the other linkage joints), as on the lab 2F-85',
            'No bench world: the gripper is used on the arm (asset_robotiq140_fer)'],
        notes=('Robotiq 2F-140 from ROS-Industrial (BSD-2-Clause) on a lab bench lift. '
               'Source links, limits, inertias and meshes; one declared lab knuckle servo drives the five mimic joints.')),
    umi=dict(
        module='umi_bench', name='asset_umi_bench', source='mujoco_menagerie', entry='umi_gripper/umi_gripper.xml',
        license_file='umi_gripper/LICENSE', license_phrases=('Copyright (c) 2023 Columbia Artificial Intelligence and Robotics Lab', 'Permission is hereby granted'),
        repository_license={}, license='MIT (umi_gripper directory, Columbia Artificial Intelligence and Robotics Lab)',
        entity_license='MIT (MuJoCo Menagerie umi_gripper, Columbia Artificial Intelligence and Robotics Lab)', date='2026-12-23',
        title='UMI gripper (bench, URDF)',
        changes=[
            'Source UMI gripper base, finger holders, slides, ranges, damping, finger inertias and collision meshes, read from the Menagerie MJCF as data; its six free positioning joints, screws, mirrors, markers and the 100 N/m slide springs left out, the base inertia taken from the compiled model',
            'Lab bench: a fixed post anchored to world and one prismatic lift (0-0.10 m, 100 N, 0.1 m/s), gripper pointing down and opening along world y',
            'Each finger slide servo declares %.2f N (the source declares none), kp 40 x effort, kd 8 x sqrt(effort), 0.05 m/s; the source drives both slides equally through one tendon',
            'Grip channels (bounded squeeze across Stop): %s',
            'Isaac adds the source joint armature (0.1 kg) on both slides',
            'No MuJoCo world for this bench; the native Menagerie UMI gripper remains the MuJoCo hand'],
        notes=('UMI gripper from MuJoCo Menagerie (MIT) on a lab bench lift for PyBullet and Isaac. '
               'Source links, slides, inertias and collision meshes; two equal declared lab slide servos. '
               'Grasp cycle on the umi_bench fixture: docs/status/evidence/r58-umi-urdf-2026-12-23/README.md. '
               'The MuJoCo UMI gripper is the separate native Menagerie hand.')),
    dexee=dict(
        module='dexee_bench', name='asset_dexee_bench', source='mujoco_menagerie', entry='shadow_dexee/shadow_dexee.xml',
        license_file='shadow_dexee/LICENSE', license_phrases=('Apache License', 'Version 2.0, January 2004'),
        repository_license={}, license='Apache-2.0 (shadow_dexee directory, Shadow Robot Company)',
        entity_license='Apache-2.0 (MuJoCo Menagerie shadow_dexee, Shadow Robot Company)', date='2026-12-23',
        title='Shadow DEX-EE hand (bench, URDF)',
        changes=[
            'Source DEX-EE base, three four-joint fingers, ranges, damping, friction loss, masses, visual and collision meshes, read from the Menagerie MJCF as data; inertias taken from the compiled model; the authored PID servos and gravity compensation left out',
            'Lab bench: a fixed post anchored to world and one prismatic lift (0-0.10 m, 100 N, 0.1 m/s), the fingers pointing down and the thumb toward world -y',
            'Finger servos declare each joint\'s smaller source force limit (0.30 to %.2f Nm), kp 40 x effort, kd 8 x sqrt(effort), 0.35 rad/s',
            'Grip channels (bounded squeeze across Stop): %s',
            'Starts and resets with the fingers open: at zero the fingertips meet inside the object',
            'PyBullet solves this bench with 400 solver iterations, as for the Shadow Hand',
            'Isaac adds the source joint armature (8e-5 kg m^2) on every finger joint',
            'No MuJoCo world for this bench; the native Menagerie DEX-EE remains the MuJoCo hand'],
        drive=dict(pybullet_solver_iterations=400),
        notes=('Shadow DEX-EE from MuJoCo Menagerie (Apache-2.0) on a lab bench lift for PyBullet and Isaac. '
               'Source links, joints, masses and collision meshes; declared lab servos at the source force limits. '
               'Grasp cycle on the dexee_bench fixture: docs/status/evidence/r58-dexee-urdf-2026-12-23/README.md. '
               'The MuJoCo DEX-EE is the separate native Menagerie hand.')),
)


def hand_licenses(spec):
    """{file: phrases} of the repository's licence (dex-urdf unless the hand says otherwise) and the hand's own."""
    return {**spec.get('repository_license', {'LICENSE': ('MIT License',)}), spec['license_file']: spec['license_phrases']}


def mesh_folder(spec):
    """Directory the hand's mesh paths start from: its description's own unless the hand says otherwise."""
    return spec.get('mesh_folder', str(Path(spec['entry']).parent))


def source_text(path, spec):
    """The hand's description, followed by the files it includes."""
    return '\n'.join((path/entry).read_text() for entry in (spec['entry'], *spec.get('includes', ())))


def provision(store, hand, download=False):
    spec = HANDS[hand]
    bench = importlib.import_module('robot_lab_utils.'+spec['module'])
    source = load_source(spec.get('source', SOURCE))
    if download:
        for entry in source['entries']:
            checkout(source, entry, store)
    path = store/'sources'/source['id']/source['revision']
    if subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=path, text=True).strip() != source['revision']:
        raise ValueError('Unexpected source revision: '+source['id'])
    if subprocess.check_output(['git', 'status', '--porcelain'], cwd=path, text=True):
        raise ValueError('Preserve edited source before provisioning: '+source['id'])
    folder = path/mesh_folder(spec)
    licenses = hand_licenses(spec)
    for relative, phrases in licenses.items():
        text = (path/relative).read_text()
        if not all(phrase in text for phrase in phrases):
            raise ValueError('Unexpected source license: '+relative)
    hand_text = source_text(path, spec)
    description = bench.bench_description(hand_text, folder, spec['name'])
    if not fixed_to_world(description):
        raise ValueError('The bench must anchor the hand to world')
    contract = bench.articulation(description)
    resources = {}
    for mesh in ET.fromstring(description).iter('mesh'):
        mesh_path = Path(mesh.get('filename')).resolve(strict=True)
        if not mesh_path.is_relative_to(folder.resolve()):
            raise ValueError('Mesh escapes the source hand directory: '+str(mesh_path))
        resources[str(mesh_path.relative_to(path))] = digest(mesh_path)
    identity = hashlib.sha256((description+json.dumps(contract, sort_keys=True)).encode()).hexdigest()
    target = store/'models'/spec['name']/identity
    target.mkdir(parents=True, exist_ok=True)
    model = target/'robot.urdf'
    model.write_text(description)
    (target/'source.urdf').write_text(hand_text)
    URDFArticulation(contract, description, model)
    for relative in licenses:
        (target/('LICENSE-'+relative.replace('/', '_'))).write_bytes((path/relative).read_bytes())
    changes = list(spec['changes'])
    changes[2] %= bench.FINGER_EFFORT
    changes[3] %= ', '.join(bench.GRIP)
    changes.append('PyBullet keeps the source mass: links without an inertial weigh nothing instead of Bullet\'s 1 kg')
    receipt = dict(schema='robot_lab.source_adapter.v1', robot=spec['name'], source_id=source['id'], source_entry=spec['entry'],
        sources=[dict(id=source['id'], repository=source['repository'], revision=source['revision'],
                      license=spec['license'],
                      license_sha256={relative: digest(path/relative) for relative in licenses})],
        source_sha256=digest(path/spec['entry']),
        included_sha256={entry: digest(path/entry) for entry in spec.get('includes', ())}, description=str(model), description_sha256=digest(model),
        resources=resources, articulation=contract, lab_changes=changes, runtime_mission_qualified=False)
    evidence = target/'integration.json'
    write_json(evidence, receipt)
    profile = dict(package='robot_lab_robots', name=spec['name'], xacro=str(model), type='arm', external_asset=True,
        asset_origin='extension', source_id=source['id'], source_revision=source['revision'], source_entry=spec['entry'],
        articulation=contract, supported_simulators=['pybullet', 'isaac'], supported_modes=['display'],
        # Isaac applies the description's <mu1> link friction only when the contract asks for it.
        drive={'isaac_source_friction': True, **spec.get('drive', {}), **hand_bench.pybullet_masses(description)},
        default_mode='display', default_map=spec['module'], features=['articulated_arm', 'joint_control'],
        implementation_state='experimental', validation_state='pending', qualification_state='experimental_unqualified',
        notes=spec['notes'])
    entity = robot_entity(spec['name'], profile, source, spec['entry'], evidence)
    entity.update(name=spec['title'], robot_class='manipulator',
                  tags=['extension', 'hand', 'dexterous_hand', 'bench', 'experimental_control'],
                  capabilities=['display', 'joint_control', 'manipulation'])
    entity['source']['license'] = spec['entity_license']
    for item in entity['evidence']:
        item['date'] = spec['date']
    checkpoint_robots(store, {spec['name']: profile}, [entity], [dict(source_id=source['id'], revision=source['revision'],
        entry=spec['entry'], status='installed', check=str(evidence),
        profiles=[dict(id=spec['name'], kind='robot', support='Experimental bench hand adapter', notes=spec['notes'])])])
    return receipt


def main(argv=None, hand=None):
    parser = argparse.ArgumentParser(description=__doc__)
    if hand is None:
        parser.add_argument('hand', choices=sorted(HANDS))
    parser.add_argument('--download', action='store_true')
    parser.add_argument('--store', type=Path, default=Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT',
        '/workspace/molar/robot_lab_runtime'))/'external_assets')
    args = parser.parse_args(argv)
    hand = hand or args.hand
    args.store = args.store.resolve()
    args.store.mkdir(parents=True, exist_ok=True)
    if args.store.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Assets must remain on the mounted workspace SSD')
    lock = args.store/'locks/provision.lock'
    lock.parent.mkdir(parents=True, exist_ok=True)
    with lock.open('a') as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        result = provision(args.store, hand, args.download)
    bench = importlib.import_module('robot_lab_utils.'+HANDS[hand]['module'])
    print(json.dumps(dict(robot=result['robot'], description=result['description'],
                          lift=bench.LIFT, finger_effort=bench.FINGER_EFFORT), indent=2))


if __name__ == '__main__':
    main()
