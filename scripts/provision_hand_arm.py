#!/usr/bin/env python3
"""Install a pinned bench hand on its arm for arm transport on the URDF backends (R5.8, 2026-12-21).

The hand is prepared as on the bench (provision_hand_bench.py): the same source pin, licence checks, names and
declared servos. The arm is the one its bench module names (hand_arm.arm_name): franka_description's FER at its ready
pose (robot_lab_utils.franka_fer) or ur_description's UR10e (robot_lab_utils.ur10e), each built from its own YAML data,
with the lab servo rule. A 10 mm lab adapter plate on the flange carries the hand palm down in its bench
orientation (robot_lab_utils.hand_arm). Only hands whose bench module declares ARM_MOUNT_XYZ are offered.
"""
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
from robot_lab_utils import franka_fer, hand_arm, hand_bench, ur10e
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world
from catalog_external_assets import checkout, digest, load_source
from provision_extension_assets import checkpoint_robots, robot_entity, write_json
from provision_hand_bench import HANDS, SOURCE as HAND_SOURCE, hand_licenses, mesh_folder, source_text

ARMS = dict(
    fer=dict(source='franka_description', build=franka_fer.fer_description, meshes='meshes/robots/fer',
             licenses={'LICENSE': ('Apache License', 'Version 2.0, January 2004'),
                       'NOTICE': ('Copyright 2023 Franka Robotics GmbH', 'Apache License, Version 2.0')},
             license='Apache-2.0 (Franka Robotics GmbH)', entity_license='Franka FER Apache-2.0 (franka_description)',
             notes='Franka FER arm from franka_description (Apache-2.0)', title='Franka FER',
             changes=['Franka FER arm from franka_description 2.9.0 robots/fer YAML (kinematics, joint limits, inertials, URDF damping and friction) and meshes, no gripper; the xacro is not executed',
                      'Arm servos: kp 40 x effort, kd 8 x sqrt(effort), 0.35 rad/s from the source limits (the installed Panda servos); home is the source ready pose']),
    ur10e=dict(source='ur_description', build=ur10e.ur10e_description, meshes='meshes/ur10e',
               licenses={'LICENSE': ('Redistribution and use in source and binary forms',)},
               license='BSD-3-Clause (LICENSE; the UR10e meshes are not under the UR graphical documentation terms)',
               entity_license='Universal Robots UR10e BSD-3-Clause (ur_description)',
               notes='Universal Robots UR10e arm from ur_description (BSD-3-Clause)', title='Universal Robots UR10e',
               changes=['Universal Robots UR10e arm from ur_description config/ur10e YAML (kinematics, joint limits, inertials) and meshes, no gripper; the xacro is not executed',
                        'Arm servos: kp 40 x effort, kd 8 x sqrt(effort), 0.35 rad/s from the source limits; home is a lab pose, forearm level and the flange straight down (the source initial pose stands the arm up)']))
# First arm mount of each hand: provisioning date and the evidence folder of its transport round.
ROUNDS = {'allegro': ('2026-12-21', 'r58-arm-transport-2026-12-21'), 'leap': ('2026-12-23', 'r58-leap-arm-transport-2026-12-23'),
          'shadow': ('2026-12-23', 'r58-shadow-arm-transport-2026-12-23'),
          'robotiq': ('2026-12-23', 'r58-robotiq-arm-transport-2026-12-23'),
          'robotiq140': ('2026-12-26', 'r57-robotiq140-pick-place-2026-12-26'),
          'umi': ('2026-12-23', 'r58-umi-arm-transport-2026-12-23'),
          'dexee': ('2026-12-23', 'r58-dexee-arm-transport-2026-12-23')}


def _pinned(store, source_id, download):
    source = load_source(source_id)
    if download:
        for entry in source['entries']:
            checkout(source, entry, store)
    path = store/'sources'/source['id']/source['revision']
    if subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=path, text=True).strip() != source['revision']:
        raise ValueError('Unexpected source revision: '+source['id'])
    if subprocess.check_output(['git', 'status', '--porcelain'], cwd=path, text=True):
        raise ValueError('Preserve edited source before provisioning: '+source['id'])
    return source, path


def _licensed(path, licenses):
    for relative, phrases in licenses.items():
        text = (path/relative).read_text()
        if not all(phrase in text for phrase in phrases):
            raise ValueError('Unexpected source license: '+relative)


def provision(store, hand, download=False):
    spec = HANDS[hand]
    bench = importlib.import_module('robot_lab_utils.'+spec['module'])
    if not hasattr(bench, 'ARM_MOUNT_XYZ'):
        raise ValueError('%s declares no arm mount' % spec['module'])
    arm_id = hand_arm.arm_name(bench)
    arm, spec_arm = hand_arm.ARMS[arm_id], ARMS[arm_id]
    name = 'asset_%s_%s' % (hand, arm_id)
    date, evidence_folder = ROUNDS[hand]
    hand_source, hand_path = _pinned(store, spec.get('source', HAND_SOURCE), download)
    arm_source, arm_path = _pinned(store, spec_arm['source'], download)
    licenses = hand_licenses(spec)
    _licensed(hand_path, licenses)
    _licensed(arm_path, spec_arm['licenses'])
    folder = hand_path/mesh_folder(spec)
    hand_text = source_text(hand_path, spec)
    # A hand published as xacro is read as data by its bench module; the others are plain URDF.
    source_urdf = getattr(bench, 'source_urdf', str)
    description = hand_arm.arm_description(arm, spec_arm['build'](arm_path), bench.HAND, source_urdf(hand_text), folder,
                                           bench.ARM_MOUNT_XYZ, name)
    if not fixed_to_world(description):
        raise ValueError('The arm must be welded to world')
    contract = hand_arm.articulation(arm, bench.HAND, description,
                                     bench.articulation(bench.bench_description(hand_text, folder)).get('isaac_joint_armature'))
    resources = {}
    for mesh in ET.fromstring(description).iter('mesh'):
        mesh_path = Path(mesh.get('filename')).resolve(strict=True)
        for root in (folder, arm_path/spec_arm['meshes']):
            if mesh_path.is_relative_to(root.resolve()):
                break
        else:
            raise ValueError('Mesh escapes the source hand and arm directories: '+str(mesh_path))
        base, source_id = ((hand_path, hand_source['id']) if mesh_path.is_relative_to(hand_path.resolve())
                           else (arm_path, arm_source['id']))
        resources[source_id+':'+str(mesh_path.relative_to(base.resolve()))] = digest(mesh_path)
    identity = hashlib.sha256((description+json.dumps(contract, sort_keys=True)).encode()).hexdigest()
    target = store/'models'/name/identity
    target.mkdir(parents=True, exist_ok=True)
    model = target/'robot.urdf'
    model.write_text(description)
    (target/'source_hand.urdf').write_text(hand_text)
    URDFArticulation(contract, description, model)
    for relative in licenses:
        (target/('LICENSE-hand-'+relative.replace('/', '_'))).write_bytes((hand_path/relative).read_bytes())
    for relative in spec_arm['licenses']:
        (target/('LICENSE-arm-'+relative)).write_bytes((arm_path/relative).read_bytes())
    changes = [
        *spec_arm['changes'],
        'A 10 mm, 0.2 kg lab adapter plate on %s, its frame turned half a turn about x, carries the %s palm down in its bench orientation (hand root at %s under the plate)' % (arm.flange_link, bench.HAND.label, bench.ARM_MOUNT_XYZ),
        '%s source hand prepared as on its bench (names, link friction %g, finger servos %.2f %s)' % (bench.HAND.label, bench.HAND.friction, bench.FINGER_EFFORT, getattr(bench, 'EFFORT_UNIT', 'Nm')),
        'Grip channels (bounded squeeze across Stop): %s' % ', '.join(bench.GRIP),
        'PyBullet keeps the source mass: links without an inertial weigh nothing instead of Bullet\'s 1 kg']
    if contract['couplings']:
        changes.append('The mimic joints follow their source master through a mechanical coupling, as on the bench: %s' % ', '.join(contract['couplings']))
    if contract.get('spawn_at_home'):
        changes.append('Starts and resets at its home: at zero the %s lies stretched out just above the floor' % arm.label)
    if contract.get('isaac_joint_armature'):
        changes.append('Isaac adds the bench joint armature on every hand joint')
    receipt = dict(schema='robot_lab.source_adapter.v1', robot=name, source_id=hand_source['id'], source_entry=spec['entry'],
        sources=[dict(id=hand_source['id'], repository=hand_source['repository'], revision=hand_source['revision'],
                      license=spec['license'], license_sha256={r: digest(hand_path/r) for r in licenses}),
                 dict(id=arm_source['id'], repository=arm_source['repository'], revision=arm_source['revision'],
                      license=spec_arm['license'], license_sha256={r: digest(arm_path/r) for r in spec_arm['licenses']})],
        source_sha256=digest(hand_path/spec['entry']),
        included_sha256={entry: digest(hand_path/entry) for entry in spec.get('includes', ())}, description=str(model), description_sha256=digest(model),
        resources=resources, articulation=contract, lab_changes=changes, runtime_mission_qualified=False)
    evidence = target/'integration.json'
    write_json(evidence, receipt)
    arm_map = spec.get('arm_map', '%s_%s_transport' % (hand, arm_id))
    notes = ('%s from %s (%s) on the %s through a lab adapter plate, '
             '%s. Hand as on its bench; arm with the lab servo rule. %s on the '
             '%s fixture: docs/status/evidence/%s/README.md.' % (
                 bench.HAND.label, hand_source['id'], spec['entity_license'], spec_arm['notes'],
                 spec.get('arm_use', 'for arm transport on PyBullet and Isaac'),
                 'Repeated moves' if 'arm_map' in spec else 'Transport cycle', arm_map, evidence_folder))
    profile = dict(package='robot_lab_robots', name=name, xacro=str(model), type='arm', external_asset=True,
        asset_origin='extension', source_id=hand_source['id'], source_revision=hand_source['revision'], source_entry=spec['entry'],
        articulation=contract, supported_simulators=['pybullet', 'isaac'], supported_modes=['display'],
        drive={'isaac_source_friction': True, **spec.get('drive', {}), **hand_bench.pybullet_masses(description)},
        default_mode='display', default_map=arm_map, features=['articulated_arm', 'joint_control'],
        implementation_state='experimental', validation_state='pending', qualification_state='experimental_unqualified',
        notes=notes)
    entity = robot_entity(name, profile, hand_source, spec['entry'], evidence)
    entity.update(name='%s on %s (URDF)' % (spec['title'].split(' (')[0], spec_arm['title']), robot_class='manipulator',
                  tags=['extension', 'hand', 'dexterous_hand', 'arm', 'experimental_control'],
                  capabilities=['display', 'joint_control', 'manipulation'])
    entity['source']['license'] = spec['entity_license'] + '; ' + spec_arm['entity_license']
    for item in entity['evidence']:
        item['date'] = date
    checkpoint_robots(store, {name: profile}, [entity], [dict(source_id=hand_source['id'], revision=hand_source['revision'],
        entry=spec['entry'], status='installed', check=str(evidence),
        profiles=[dict(id=name, kind='robot', support='Experimental arm-mounted hand adapter', notes=notes)])])
    return receipt


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('hand', choices=sorted(HANDS))
    parser.add_argument('--download', action='store_true')
    parser.add_argument('--store', type=Path, default=Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT',
        '/workspace/molar/robot_lab_runtime'))/'external_assets')
    args = parser.parse_args(argv)
    args.store = args.store.resolve()
    if args.store.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Assets must remain on the mounted workspace SSD')
    lock = args.store/'locks/provision.lock'
    lock.parent.mkdir(parents=True, exist_ok=True)
    with lock.open('a') as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        result = provision(args.store, args.hand, args.download)
    print(json.dumps(dict(robot=result['robot'], description=result['description']), indent=2))


if __name__ == '__main__':
    main()
