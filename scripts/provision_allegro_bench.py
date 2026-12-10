#!/usr/bin/env python3
"""Install the pinned dex-urdf Wonik Allegro right hand on a lab bench lift for the URDF backends (R5.8)."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/robot_lab_utils'))
from robot_lab_utils.allegro_bench import FINGER_EFFORT, GRIP, LIFT, articulation, bench_description
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import fixed_to_world
from catalog_external_assets import checkout, digest, load_source
from provision_extension_assets import checkpoint_robots, robot_entity, write_json

SOURCE = 'dex_urdf_vendor'
ENTRY = 'robots/hands/allegro_hand/allegro_hand_right.urdf'
NAME = 'asset_allegro_bench'


def provision(store, download=False):
    source = load_source(SOURCE)
    if download:
        for entry in source['entries']:
            checkout(source, entry, store)
    path = store/'sources'/source['id']/source['revision']
    if subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=path, text=True).strip() != source['revision']:
        raise ValueError('Unexpected source revision: '+source['id'])
    if subprocess.check_output(['git', 'status', '--porcelain'], cwd=path, text=True):
        raise ValueError('Preserve edited source before provisioning: '+source['id'])
    hand = path/'robots/hands/allegro_hand'
    licenses = {'LICENSE': ('MIT License',), 'robots/hands/allegro_hand/LICENSE': ('Copyright (c) 2016, SimLab', 'Redistribution and use')}
    for relative, phrases in licenses.items():
        text = (path/relative).read_text()
        if not all(phrase in text for phrase in phrases):
            raise ValueError('Unexpected source license: '+relative)
    source_text = (path/ENTRY).read_text()
    description = bench_description(source_text, hand, NAME)
    if not fixed_to_world(description):
        raise ValueError('The bench must anchor the hand to world')
    contract = articulation(description)
    resources = {}
    for mesh in ET.fromstring(description).iter('mesh'):
        mesh_path = Path(mesh.get('filename')).resolve(strict=True)
        if not mesh_path.is_relative_to(hand.resolve()):
            raise ValueError('Mesh escapes the source hand directory: '+str(mesh_path))
        resources[str(mesh_path.relative_to(path))] = digest(mesh_path)
    identity = hashlib.sha256((description+json.dumps(contract, sort_keys=True)).encode()).hexdigest()
    target = store/'models'/NAME/identity
    target.mkdir(parents=True, exist_ok=True)
    model = target/'robot.urdf'
    model.write_text(description)
    (target/'source.urdf').write_text(source_text)
    URDFArticulation(contract, description, model)
    for relative in licenses:
        (target/('LICENSE-'+relative.replace('/', '_'))).write_bytes((path/relative).read_bytes())
    changes = [
        'Source Allegro right hand unchanged: sixteen revolute joints, limits, inertias, box and tip-mesh collisions',
        'Lab bench: a fixed post anchored to world and one prismatic lift (0-0.10 m, 100 N, 0.1 m/s), hand palm down with fingers along +x',
        'Finger servos declare %.2f Nm (the Allegro V4 published maximum joint torque, inside the URDF 10 Nm), kp 40 x effort, kd 8 x sqrt(effort), 0.35 rad/s' % FINGER_EFFORT,
        'Grip channels (bounded squeeze across Stop): %s' % ', '.join(GRIP),
        'No MuJoCo world for this bench; the native Menagerie Allegro remains the MuJoCo hand']
    receipt = dict(schema='robot_lab.source_adapter.v1', robot=NAME, source_id=source['id'], source_entry=ENTRY,
        sources=[dict(id=source['id'], repository=source['repository'], revision=source['revision'],
                      license='MIT repository; hand directory BSD-3-Clause (SimLab)',
                      license_sha256={relative: digest(path/relative) for relative in licenses})],
        source_sha256=digest(path/ENTRY), description=str(model), description_sha256=digest(model),
        resources=resources, articulation=contract, lab_changes=changes, runtime_mission_qualified=False)
    evidence = target/'integration.json'
    write_json(evidence, receipt)
    notes = ('Wonik Allegro right hand from dex-urdf (MIT; hand files BSD-3-Clause, SimLab) on a lab bench lift for PyBullet and Isaac. '
             'Source hand mechanics unchanged; declared lab finger servos at the published 0.7 Nm joint torque and a lab lift. '
             'Grasp cycle on the allegro_bench fixture: docs/status/evidence/r58-allegro-urdf-2026-12-10/README.md. '
             'The MuJoCo Allegro is the separate native Menagerie hand.')
    profile = dict(package='robot_lab_robots', name=NAME, xacro=str(model), type='arm', external_asset=True,
        asset_origin='extension', source_id=source['id'], source_revision=source['revision'], source_entry=ENTRY,
        articulation=contract, supported_simulators=['pybullet', 'isaac'], supported_modes=['display'],
        # Isaac applies the description's <mu1> link friction only when the contract asks for it.
        drive=dict(isaac_source_friction=True),
        default_mode='display', default_map='allegro_bench', features=['articulated_arm', 'joint_control'],
        implementation_state='experimental', validation_state='pending', qualification_state='experimental_unqualified',
        notes=notes)
    entity = robot_entity(NAME, profile, source, ENTRY, evidence)
    entity.update(name='Wonik Allegro hand (bench, URDF)', robot_class='manipulator',
                  tags=['extension', 'hand', 'dexterous_hand', 'bench', 'experimental_control'],
                  capabilities=['display', 'joint_control', 'manipulation'])
    entity['source']['license'] = 'MIT (dex-urdf); Allegro hand files BSD-3-Clause (SimLab)'
    for item in entity['evidence']:
        item['date'] = '2026-12-10'
    checkpoint_robots(store, {NAME: profile}, [entity], [dict(source_id=source['id'], revision=source['revision'],
        entry=ENTRY, status='installed', check=str(evidence),
        profiles=[dict(id=NAME, kind='robot', support='Experimental bench hand adapter', notes=notes)])])
    return receipt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--download', action='store_true')
    parser.add_argument('--store', type=Path, default=Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT',
        '/workspace/molar/robot_lab_runtime'))/'external_assets')
    args = parser.parse_args()
    args.store = args.store.resolve()
    args.store.mkdir(parents=True, exist_ok=True)
    if args.store.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Assets must remain on the mounted workspace SSD')
    lock = args.store/'locks/provision.lock'
    lock.parent.mkdir(parents=True, exist_ok=True)
    with lock.open('a') as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        result = provision(args.store, args.download)
    print(json.dumps(dict(robot=result['robot'], description=result['description'],
                          lift=LIFT, finger_effort=FINGER_EFFORT), indent=2))


if __name__ == '__main__':
    main()
