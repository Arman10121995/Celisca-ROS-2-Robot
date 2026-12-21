#!/usr/bin/env python3
"""Install a pinned dex-urdf bench hand on the Franka FER arm for arm transport on the URDF backends (R5.8, 2026-12-21).

The hand is prepared as on the bench (provision_hand_bench.py): the same source pin, licence checks, names and
declared servos. The arm is franka_description's FER built from its own YAML data (robot_lab_utils.franka_fer), with
the lab servo rule and its ready pose. A 10 mm lab adapter plate on the flange carries the hand palm down in its bench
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
from robot_lab_utils import franka_fer, hand_arm
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world
from catalog_external_assets import checkout, digest, load_source
from provision_extension_assets import checkpoint_robots, robot_entity, write_json
from provision_hand_bench import HANDS, SOURCE as HAND_SOURCE

ARM_SOURCE = 'franka_description'
ARM_LICENSES = {'LICENSE': ('Apache License', 'Version 2.0, January 2004'),
                'NOTICE': ('Copyright 2023 Franka Robotics GmbH', 'Apache License, Version 2.0')}
DATE = '2026-12-21'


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
    name = 'asset_%s_fer' % hand
    hand_source, hand_path = _pinned(store, HAND_SOURCE, download)
    arm_source, arm_path = _pinned(store, ARM_SOURCE, download)
    hand_licenses = {'LICENSE': ('MIT License',), spec['license_file']: spec['license_phrases']}
    _licensed(hand_path, hand_licenses)
    _licensed(arm_path, ARM_LICENSES)
    folder = hand_path/Path(spec['entry']).parent
    hand_text = (hand_path/spec['entry']).read_text()
    description = hand_arm.arm_description(hand_arm.FER, franka_fer.fer_description(arm_path), bench.HAND, hand_text,
                                           folder, bench.ARM_MOUNT_XYZ, name)
    if not fixed_to_world(description):
        raise ValueError('The arm must be welded to world')
    contract = hand_arm.articulation(hand_arm.FER, bench.HAND, description,
                                     bench.articulation(bench.bench_description(hand_text, folder)).get('isaac_joint_armature'))
    resources = {}
    for mesh in ET.fromstring(description).iter('mesh'):
        mesh_path = Path(mesh.get('filename')).resolve(strict=True)
        for root in (folder, arm_path/'meshes/robots/fer'):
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
    for relative in hand_licenses:
        (target/('LICENSE-hand-'+relative.replace('/', '_'))).write_bytes((hand_path/relative).read_bytes())
    for relative in ARM_LICENSES:
        (target/('LICENSE-arm-'+relative)).write_bytes((arm_path/relative).read_bytes())
    changes = [
        'Franka FER arm from franka_description 2.9.0 robots/fer YAML (kinematics, joint limits, inertials, URDF damping and friction) and meshes, no gripper; the xacro is not executed',
        'Arm servos: kp 40 x effort, kd 8 x sqrt(effort), 0.35 rad/s from the source limits (the installed Panda servos); home is the source ready pose',
        'A 10 mm, 0.2 kg lab adapter plate on fer_link8, its frame turned half a turn about x, carries the %s palm down in its bench orientation (hand root at %s under the plate)' % (bench.HAND.label, bench.ARM_MOUNT_XYZ),
        '%s source hand prepared as on its bench (names, link friction %g, finger servos %.2f Nm)' % (bench.HAND.label, bench.HAND.friction, bench.FINGER_EFFORT),
        'Grip channels (bounded squeeze across Stop): %s' % ', '.join(bench.GRIP)]
    if contract.get('isaac_joint_armature'):
        changes.append('Isaac adds the bench joint armature on every hand joint')
    receipt = dict(schema='robot_lab.source_adapter.v1', robot=name, source_id=hand_source['id'], source_entry=spec['entry'],
        sources=[dict(id=hand_source['id'], repository=hand_source['repository'], revision=hand_source['revision'],
                      license=spec['license'], license_sha256={r: digest(hand_path/r) for r in hand_licenses}),
                 dict(id=arm_source['id'], repository=arm_source['repository'], revision=arm_source['revision'],
                      license='Apache-2.0 (Franka Robotics GmbH)', license_sha256={r: digest(arm_path/r) for r in ARM_LICENSES})],
        source_sha256=digest(hand_path/spec['entry']), description=str(model), description_sha256=digest(model),
        resources=resources, articulation=contract, lab_changes=changes, runtime_mission_qualified=False)
    evidence = target/'integration.json'
    write_json(evidence, receipt)
    notes = ('%s hand from dex-urdf (%s) on the Franka FER arm from franka_description (Apache-2.0) through a lab adapter plate, '
             'for arm transport on PyBullet and Isaac. Hand as on its bench; arm with the lab servo rule. Transport cycle on the '
             'allegro_fer_transport fixture: docs/status/evidence/r58-arm-transport-2026-12-21/README.md.' % (bench.HAND.label, spec['entity_license']))
    profile = dict(package='robot_lab_robots', name=name, xacro=str(model), type='arm', external_asset=True,
        asset_origin='extension', source_id=hand_source['id'], source_revision=hand_source['revision'], source_entry=spec['entry'],
        articulation=contract, supported_simulators=['pybullet', 'isaac'], supported_modes=['display'],
        drive=dict(isaac_source_friction=True, **spec.get('drive', {})),
        default_mode='display', default_map='%s_fer_transport' % hand, features=['articulated_arm', 'joint_control'],
        implementation_state='experimental', validation_state='pending', qualification_state='experimental_unqualified',
        notes=notes)
    entity = robot_entity(name, profile, hand_source, spec['entry'], evidence)
    entity.update(name='%s on Franka FER (URDF)' % spec['title'].split(' (')[0], robot_class='manipulator',
                  tags=['extension', 'hand', 'dexterous_hand', 'arm', 'experimental_control'],
                  capabilities=['display', 'joint_control', 'manipulation'])
    entity['source']['license'] = spec['entity_license'] + '; Franka FER Apache-2.0 (franka_description)'
    for item in entity['evidence']:
        item['date'] = DATE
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
