#!/usr/bin/env python3
"""Install the pinned Halodi EVE R3 URDF (halodi-robot-models, Apache-2.0) with a working base, leg and arms (R3.6)."""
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
from robot_lab_utils import eve_source
from robot_lab_utils.urdf_articulation import URDFArticulation
from catalog_external_assets import checkout, digest, load_source
from provision_extension_assets import checkpoint_robots, robot_entity, write_json

SOURCE = 'halodi_robot_models'
NAME = 'asset_halodi_eve_r3_drive'
LICENSE = 'License.md'
LICENSE_PHRASES = ('Apache License', 'Version 2.0, January 2004')
PACKAGE = 'package://eve_r3_description/'
CHANGES = [
    'Halodi EVE R3 URDF: source kinematics, inertias, visual meshes, wheel cylinders and frictionless rear sphere retained',
    'Tree re-rooted at the drive base (the source starts at the pelvis): the six leg joints are reversed with negated axes, so joint angles, ranges and link poses are unchanged; massless base_footprint root on the floor midway between the wheels',
    'qb SoftHands dropped (their meshes are in a separate vendor package): the arms end at the palms, 79.2 kg in all',
    'Joint limits: the source effort and velocity are -1 (undeclared). Declared lab servos, not Halodi motor data: leg 200 Nm at 0.25 rad/s, shoulder 40-60, elbow 15-40, wrist and neck 10 Nm at 0.35 rad/s',
    'The leg is one lift channel: hip and ankle pitch follow the knee at minus half its angle (torso upright, centre of mass at least 4.9 cm behind the axle for every sampled arm posture and hip yaw), hip and ankle roll hold zero within 0.01 rad, hip yaw is free',
    'Collisions: the source has only the wheels and rear ball. A base box and a torso box from the visual mesh bounds are added; leg, arms and head have no contacts',
    'Lab drive caps 0.2 m/s and 0.4 rad/s, 15 Nm wheels',
    'Declared panoramic lab lidar above the base front, ideal IMU at the source base IMU pose, head depth camera at the source pose at 320x240/5 Hz',
    'Spawns at its home posture, a slight crouch (hip -0.3, knee 0.6, ankle -0.3 rad)']
NOTES = ('Halodi EVE R3 wheeled humanoid (halodi-robot-models, Apache-2.0) with a working base, leg and arms. EVE stands on '
         'two driven wheels and a rear ball, so it needs no balance controller; the leg raises and lowers the upright torso as '
         'one channel, because a free hip or ankle tips it over. Declared lab servos, base and torso '
         'collision boxes, lidar and camera rate; bare palms, no hands. Experimental; no mission certificate. '
         'asset_halodi_eve_r3 is the display-only variant.')


def material_files(mesh):
    """The material library an OBJ names and the textures that library names."""
    files = []
    for library in {line.split(None, 1)[1].strip() for line in mesh.read_text().splitlines() if line.startswith('mtllib ')}:
        library = (mesh.parent/library).resolve(strict=True)
        files.append(library)
        textures = {line.split()[-1] for line in library.read_text().splitlines() if line.strip().startswith('map_')}
        files += [(mesh.parent/texture).resolve(strict=True) for texture in sorted(textures)]
    if not all(item.is_relative_to(mesh.parent.resolve()) for item in files):
        raise ValueError('Material escapes the mesh folder: '+str(mesh))
    return files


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
    entry = path/eve_source.ENTRY
    source_text = entry.read_text()
    document = ET.fromstring(source_text)
    sensors = eve_source.portable_description(document)
    drive, articulation = eve_source.contracts(document)
    resources = {}
    package = path/'eve_r3_description'
    for mesh in document.iter('mesh'):
        if not mesh.get('filename').startswith(PACKAGE):
            raise ValueError('Mesh outside the source package: '+mesh.get('filename'))
        mesh_path = (package/mesh.get('filename')[len(PACKAGE):]).resolve(strict=True)
        if not mesh_path.is_relative_to(package.resolve()):
            raise ValueError('Mesh escapes the source folder: '+mesh.get('filename'))
        # The OBJ's own material library and textures are part of the visual.
        for item in (mesh_path, *material_files(mesh_path)):
            resources[str(item.relative_to(path))] = digest(item)
        mesh.set('filename', str(mesh_path))
    document.set('name', NAME)
    description = ET.tostring(document, encoding='unicode')
    identity = hashlib.sha256((description+json.dumps([drive, articulation, sensors], sort_keys=True)).encode()).hexdigest()
    target = store/'models'/NAME/identity
    target.mkdir(parents=True, exist_ok=True)
    model = target/'robot.urdf'
    model.write_text(description)
    (target/'source.urdf').write_text(source_text)
    (target/'LICENSE-halodi.md').write_bytes((path/LICENSE).read_bytes())
    URDFArticulation(articulation, description, model)
    receipt = dict(schema='robot_lab.source_adapter.v1', robot=NAME, source_id=source['id'], source_entry=eve_source.ENTRY,
        sources=[dict(id=source['id'], repository=source['repository'], revision=source['revision'],
                      license='Apache-2.0 (Halodi Robotics)', license_sha256=digest(path/LICENSE))],
        source_sha256=digest(entry), description=str(model), description_sha256=digest(model), resources=resources,
        drive=drive, articulation=articulation, sensor_config=sensors, source_mass_kg=drive['pybullet_expected_mass_kg'],
        lab_changes=CHANGES, runtime_mission_qualified=False)
    evidence = target/'integration.json'
    write_json(evidence, receipt)
    profile = dict(package='robot_lab_robots', name=NAME, xacro=str(model), type='mobile_manipulator', external_asset=True,
        asset_origin='extension', source_id=source['id'], source_revision=source['revision'],
        source_entry=eve_source.ENTRY, drive=drive, articulation=articulation, sensor_config=sensors,
        drive_in_display=True, supported_simulators=['mujoco', 'pybullet', 'isaac'], supported_modes=['display'],
        experimental_modes_by_simulator={sim: ['display', 'loc', 'slam', 'nav'] for sim in ('mujoco', 'pybullet', 'isaac')},
        default_mode='display', default_map='nav_empty', spawn=dict(z=.006),
        features=['velocity_base', 'articulated_arm', 'lidar_2d', 'rgbd_camera', 'imu'],
        implementation_state='experimental', validation_state='pending', qualification_state='experimental_unqualified',
        notes=NOTES)
    entity = robot_entity(NAME, profile, source, eve_source.ENTRY, evidence)
    entity.update(name='Halodi EVE R3 (driven)', robot_class='mobile',
        tags=['extension', 'mobile_manipulator', 'complete_robot', 'two_wheels', 'arm', 'dual_arm', 'humanoid', 'experimental_control'],
        capabilities=['display', 'control', 'joint_control', 'manipulation', 'lidar_2d', 'rgbd_camera', 'imu'])
    entity['source']['license'] = 'Apache-2.0 (Halodi Robotics)'
    for sensor in entity.get('sensors', []):
        if sensor.get('type') == 'imu':
            sensor['frame'] = sensors['imu_link_name']
    for item in entity['evidence']:
        item['date'] = '2026-12-26'
    checkpoint_robots(store, {NAME: profile}, [entity], [dict(source_id=source['id'], revision=source['revision'],
        entry=eve_source.ENTRY, status='installed', check=str(evidence),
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
