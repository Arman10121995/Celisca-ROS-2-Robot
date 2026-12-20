#!/usr/bin/env python3
"""Install the pinned official Hello Robot Stretch 3 URDF (stretch_urdf, Clear BSD) for PyBullet and Isaac (R5.9).

The MuJoCo Stretch remains the native Menagerie model; this is the URDF port to the other backends.
"""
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
from robot_lab_utils import stretch_source
from robot_lab_utils.urdf_articulation import URDFArticulation
from catalog_external_assets import checkout, digest, load_source
from provision_extension_assets import checkpoint_robots, robot_entity, write_json

SOURCE = 'hello_robot_stretch_urdf'
NAME = 'asset_hello_stretch3'
LICENSE = 'LICENSE.md'
LICENSE_PHRASES = ('The Clear BSD License', 'Copyright (c) 2021-2024 Hello Robot Inc.',
                   'NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY\'S PATENT RIGHTS ARE GRANTED BY')
CHANGES = [
    'Official Stretch 3 (SE3, DexWrist 3, SG3 gripper) URDF: source kinematics, inertias, visual meshes and caster sphere retained',
    'Wheel collisions: the source 0.10 m box meshes become 0.0508 m-radius, 25 mm cylinders inward of each wheel frame (Menagerie Stretch 3 wheel collision)',
    'Base collision: the source box bottom at z = 0 is raised to 13.7 mm (Menagerie casterless base); same footprint and top',
    'Caster sphere slides without friction (mu 0; Menagerie frictionless caster contact)',
    'Fingers: source zero limits replaced by the Menagerie Stretch 3 range +-0.6 rad and a declared 2 Nm, 0.6 rad/s servo; left finger follows the right',
    'Telescope: joint_arm_l2, l1 and l0 follow joint_arm_l3 one to one (0-0.13 m each, 0.52 m in all)',
    'Declared lab servos below the URDF 100 placeholders: lift 100 N, telescope 100 N, wrist 10 Nm, head 5 Nm, with bounded rates',
    'Lab drive caps 0.2 m/s and 0.5 rad/s, 6 Nm wheels, stretch_body wheel diameter 0.1016 m and separation 0.3153 m',
    'PyBullet loads the wheel cylinders as true cylinders (faceted hulls yawed the base 19 deg over 0.76 m); the spawner caps the source 21.75 wheel damping at its stability bound',
    'Declared panoramic lab lidar at the source RPLidar frame, ideal IMU at base_imu, head D435i colour optics at 320x240/5 Hz',
    'Gripper D405 colour optics at its 424x240 mode, 87 deg, 0.07-2 m, 5 Hz: the PyBullet and Isaac wrist camera, rendered only for subscribers',
    'Home is the Hello Robot stow posture (Menagerie Stretch 3 stow keyframe)',
    'Unnamed visual colours (material name "") named after their link for the Isaac URDF converter; colours unchanged',
    'Head D435i visual: the Collada mesh (an unnamed material the Isaac converter refuses) is drawn as the source camera collision box',
    'MuJoCo keeps the native Menagerie Stretch 3; this URDF variant is PyBullet and Isaac only']
NOTES = ('Official Hello Robot Stretch 3 URDF (stretch_urdf, Clear BSD; no patent rights granted) for PyBullet and Isaac. '
         'Source kinematics, inertias and visuals; declared lab wheel/base/caster collisions and finger range from the '
         'Hello Robot-provided Menagerie Stretch 3, lab servos and sensors. Experimental; no mission certificate. '
         'The MuJoCo Stretch is the separate native Menagerie model.')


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
    if not all(phrase in (path/LICENSE).read_text() for phrase in LICENSE_PHRASES):
        raise ValueError('Unexpected source license: '+LICENSE)
    entry = path/stretch_source.ENTRY
    source_text = entry.read_text()
    document = ET.fromstring(source_text)
    sensors = stretch_source.portable_description(document)
    drive, articulation = stretch_source.contracts(document)
    resources = {}
    for mesh in document.iter('mesh'):
        mesh_path = (entry.parent/mesh.get('filename')).resolve(strict=True)
        if not mesh_path.is_relative_to(entry.parent.resolve()):
            raise ValueError('Mesh escapes the source folder: '+mesh.get('filename'))
        resources[str(mesh_path.relative_to(path))] = digest(mesh_path)
        mesh.set('filename', str(mesh_path))
    document.set('name', NAME)
    description = ET.tostring(document, encoding='unicode')
    identity = hashlib.sha256((description+json.dumps([drive, articulation, sensors], sort_keys=True)).encode()).hexdigest()
    target = store/'models'/NAME/identity
    target.mkdir(parents=True, exist_ok=True)
    model = target/'robot.urdf'
    model.write_text(description)
    (target/'source.urdf').write_text(source_text)
    (target/'LICENSE-stretch_urdf.md').write_bytes((path/LICENSE).read_bytes())
    URDFArticulation(articulation, description, model)
    receipt = dict(schema='robot_lab.source_adapter.v1', robot=NAME, source_id=source['id'], source_entry=stretch_source.ENTRY,
        sources=[dict(id=source['id'], repository=source['repository'], revision=source['revision'],
                      license='Clear BSD (Hello Robot Inc.)', license_sha256=digest(path/LICENSE))],
        source_sha256=digest(entry), description=str(model), description_sha256=digest(model), resources=resources,
        drive=drive, articulation=articulation, sensor_config=sensors, source_mass_kg=drive['pybullet_expected_mass_kg'],
        lab_changes=CHANGES, runtime_mission_qualified=False)
    evidence = target/'integration.json'
    write_json(evidence, receipt)
    profile = dict(package='robot_lab_robots', name=NAME, xacro=str(model), type='mobile_manipulator', external_asset=True,
        asset_origin='extension', source_id=source['id'], source_revision=source['revision'],
        source_entry=stretch_source.ENTRY, drive=drive, articulation=articulation, sensor_config=sensors,
        drive_in_display=True, supported_simulators=['pybullet', 'isaac'], supported_modes=['display'],
        experimental_modes_by_simulator={sim: ['display', 'loc', 'slam', 'nav'] for sim in ('pybullet', 'isaac')},
        default_mode='display', default_map='nav_empty', spawn=dict(z=.006),
        features=['velocity_base', 'articulated_arm', 'lidar_2d', 'rgbd_camera', 'imu'],
        implementation_state='experimental', validation_state='pending', qualification_state='experimental_unqualified',
        notes=NOTES)
    entity = robot_entity(NAME, profile, source, stretch_source.ENTRY, evidence)
    entity.update(name='Hello Robot Stretch 3 (URDF)', robot_class='mobile',
        tags=['extension', 'mobile_manipulator', 'complete_robot', 'two_wheels', 'arm', 'parallel_gripper', 'experimental_control'],
        capabilities=['display', 'control', 'joint_control', 'manipulation', 'lidar_2d', 'rgbd_camera', 'imu'])
    entity['source']['license'] = 'Clear BSD (Hello Robot Inc.; no patent rights granted)'
    for sensor in entity.get('sensors', []):
        if sensor.get('type') == 'imu':
            sensor['frame'] = sensors['imu_link_name']
    for item in entity['evidence']:
        item['date'] = '2026-12-19'
    checkpoint_robots(store, {NAME: profile}, [entity], [dict(source_id=source['id'], revision=source['revision'],
        entry=stretch_source.ENTRY, status='installed', check=str(evidence),
        profiles=[dict(id=NAME, kind='robot', support='Experimental complete source adapter', notes=NOTES)])])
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
                          source_mass_kg=result['source_mass_kg']), indent=2))


if __name__ == '__main__':
    main()
