#!/usr/bin/env python3
"""Install the pinned PR2 URDF (ankurhanda/robot-assets) with a working caster base, torso, head and arms (R3.6)."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/robot_lab_utils'))
from robot_lab_utils import pr2_source
from robot_lab_utils.urdf_articulation import URDFArticulation
from catalog_external_assets import checkout, digest, load_source
from provision_extension_assets import checkpoint_robots, robot_entity, write_json

SOURCE = 'robot_assets'
NAME = 'asset_pr2_drive'
FIXED = 'asset_pr2'
OVERLAYS = ROOT/'src/robot_lab_robots/config/installed_overlays.yaml'
LICENSE = 'Not stated in the source repository'
CHANGES = [
    'PR2 URDF: source kinematics, inertias, meshes, joint ranges and wheel cylinders retained; transmissions, safety controllers and calibration entries dropped',
    'Four steered casters with two driven wheels each (6.5 Nm steering and 7 Nm per wheel, the source limits). The twin wheels turn at different speeds, so a caster steers without scrubbing',
    'Lab drive caps 0.3 m/s and 0.4 rad/s, 0.25 m/s^2 and 0.4 rad/s^2, 2 rad/s steering',
    'The shoulder lift joints get 80 Nm instead of 30: 50 Nm stand for the spring that carries the arm on the real robot and is missing from the source (the arm weighs up to 49 Nm there)',
    'Torso, head, laser tilt, arms and grippers on the same declared lab servos as asset_pr2; forearm and wrist rolls are velocity channels',
    'Declared panoramic lab lidar at the base laser position, ideal IMU at the base origin, head depth camera at the head plate at 320x240/5 Hz',
    'Spawns with both arms folded at its sides; they stay inside x -0.18..0.36 m, |y| 0.45 m']
NOTES = ('Willow Garage PR2 (ankurhanda/robot-assets) with a working base, torso, head and two arms. It stands on four steered '
         'twin-wheel casters and drives in any direction. Declared lab servos, a declared counterbalance on the shoulder lifts, '
         'lidar and camera. The source repository states no license. Experimental; no mission certificate. '
         'asset_pr2 is the variant with its base fixed to the world.')


def provision(store, download=False):
    source = load_source(SOURCE)
    if download:
        checkout(source, pr2_source.ENTRY, store)
    path = store/'sources'/source['id']/source['revision']
    if subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=path, text=True).strip() != source['revision']:
        raise ValueError('Unexpected source revision: '+source['id'])
    if subprocess.check_output(['git', 'status', '--porcelain'], cwd=path, text=True):
        raise ValueError('Preserve edited source before provisioning: '+source['id'])
    entry = path/pr2_source.ENTRY
    source_text = entry.read_text()
    document = ET.fromstring(source_text)
    sensors = pr2_source.portable_description(document)
    fixed = yaml.safe_load(OVERLAYS.read_text())['robots'][FIXED]['articulation']
    drive, articulation = pr2_source.contracts(document, fixed)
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
    URDFArticulation(articulation, description, model)
    receipt = dict(schema='robot_lab.source_adapter.v1', robot=NAME, source_id=source['id'], source_entry=pr2_source.ENTRY,
        sources=[dict(id=source['id'], repository=source['repository'], revision=source['revision'], license=LICENSE)],
        source_sha256=digest(entry), description=str(model), description_sha256=digest(model), resources=resources,
        drive=drive, articulation=articulation, sensor_config=sensors, source_mass_kg=drive['pybullet_expected_mass_kg'],
        lab_changes=CHANGES, runtime_mission_qualified=False)
    evidence = target/'integration.json'
    write_json(evidence, receipt)
    simulators = ('mujoco', 'pybullet', 'isaac')
    profile = dict(package='robot_lab_robots', name=NAME, xacro=str(model), type='mobile_manipulator', external_asset=True,
        asset_origin='extension', source_id=source['id'], source_revision=source['revision'],
        source_entry=pr2_source.ENTRY, drive=drive, articulation=articulation, sensor_config=sensors,
        drive_in_display=True, supported_simulators=list(simulators), supported_modes=['display'],
        experimental_modes_by_simulator={sim: ['display', 'loc', 'slam', 'nav'] for sim in simulators},
        default_mode='display', default_map='nav_empty', spawn=dict(z=.002),
        features=['velocity_base', 'articulated_arm', 'lidar_2d', 'rgbd_camera', 'imu'],
        implementation_state='experimental', validation_state='pending', qualification_state='experimental_unqualified',
        notes=NOTES)
    entity = robot_entity(NAME, profile, source, pr2_source.ENTRY, evidence)
    entity.update(name='Willow Garage PR2 (driven)', robot_class='mobile',
        tags=['extension', 'mobile_manipulator', 'complete_robot', 'four_wheels', 'omnidirectional', 'arm', 'dual_arm', 'experimental_control'],
        capabilities=['display', 'control', 'joint_control', 'manipulation', 'lidar_2d', 'rgbd_camera', 'imu'])
    entity['source']['license'] = LICENSE
    for sensor in entity.get('sensors', []):
        if sensor.get('type') == 'imu':
            sensor['frame'] = sensors['imu_link_name']
    for item in entity['evidence']:
        item['date'] = '2026-12-26'
    checkpoint_robots(store, {NAME: profile}, [entity], [dict(source_id=source['id'], revision=source['revision'],
        entry=pr2_source.ENTRY, status='installed', check=str(evidence),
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
