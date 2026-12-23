#!/usr/bin/env python3
"""Compare every PyBullet robot's simulated mass with the mass its description authors.

Loads each profile's description the way the PyBullet spawner does, once with
Bullet's own handling of links without <inertial> (1 kg each) and once with
the spawner's default (robot_lab_utils.urdf_inertia.bullet_source_mass), and
lets it settle for one second of physics on a plane. One subprocess per robot,
so a crash is a row, not the end of the scan. Prints one JSON object.
"""
import argparse
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET


def description(profile):
    """The profile's URDF with absolute mesh paths, as the spawner loads it."""
    from ament_index_python.packages import get_package_share_directory
    from robot_lab_pybullet import pybullet_spawner as spawner
    path = profile['xacro']
    if not os.path.isabs(path):
        path = os.path.join(get_package_share_directory(profile['package']), path)
    # Installed assets are plain URDF data; only the repository's own files go through xacro.
    urdf = open(path).read() if path.endswith('.urdf') else spawner._xacro_to_urdf(path)
    packages = {}
    for name in set(re.findall(r'package://([^/]+)/', urdf)) | {profile.get('package') or 'robot_lab_robots'}:
        try:
            packages[name] = get_package_share_directory(name)
        except Exception:  # noqa: BLE001
            pass
    urdf = spawner._absolutize_mesh_paths(spawner._rewrite_package_uris(urdf, packages), os.path.dirname(path))
    return spawner._strip_gazebo_tags(urdf)


def load(urdf, implicit_cylinders):
    import pybullet as p
    with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False) as file:
        file.write(urdf)
    client = p.connect(p.DIRECT)
    try:
        flags = p.URDF_USE_INERTIA_FROM_FILE | (p.URDF_USE_IMPLICIT_CYLINDER if implicit_cylinders else 0)
        p.setGravity(0, 0, -9.81)
        import pybullet_data
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.loadURDF('plane.urdf')
        robot = p.loadURDF(file.name, [0, 0, 0], flags=flags)
        links = range(-1, p.getNumJoints(robot))
        mass = sum(p.getDynamicsInfo(robot, link)[0] for link in links)
        low = min(p.getAABB(robot, link)[0][2] for link in links)
        p.resetBasePositionAndOrientation(robot, [0, 0, max(0., .002-low)], [0, 0, 0, 1])
        for _ in range(240):
            p.stepSimulation()
        position, quaternion = p.getBasePositionAndOrientation(robot)
        linear, angular = p.getBaseVelocity(robot)
        up = p.getMatrixFromQuaternion(quaternion)[8]
        state = [*position, *linear, *angular]
        return dict(mass_kg=round(mass, 6), finite=all(map(math.isfinite, state)), height_m=round(position[2], 4), up=round(up, 4),
                    speed_mps=round(math.dist(linear, (0, 0, 0)), 4))
    finally:
        p.disconnect(client)
        os.unlink(file.name)


def scan(name):
    from robot_lab_adapter.legged_training import robot_profiles
    from robot_lab_utils.urdf_inertia import bullet_source_mass
    profile = robot_profiles()[name]
    urdf = description(profile)
    drive = profile.get('drive') or {}
    cylinders = bool(drive.get('pybullet_implicit_cylinders'))
    root = ET.fromstring(urdf)
    ET.indent(root)  # Bullet refuses some generated descriptions on one line
    urdf = ET.tostring(root, encoding='unicode')
    source = sum(float(m.get('value')) for m in root.findall('link/inertial/mass'))
    empty = [link.get('name') for link in root.findall('link') if link.find('inertial') is None]
    fixed, kept = bullet_source_mass(urdf)
    return dict(source_mass_kg=round(source, 6), links_without_inertial=empty, kept_at_1kg=kept,
                declared=drive.get('pybullet_explicit_massless_frames'),
                bullet=load(urdf, cylinders), default=load(fixed, cylinders))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('robots', nargs='*', help='profiles to scan (default: every one PyBullet supports)')
    parser.add_argument('--one', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.one:
        # Bullet's warnings do not end their last line.
        print('\nRESULT ' + json.dumps(scan(args.one)))
        return
    from robot_lab_adapter.legged_training import robot_profiles
    names = args.robots or [name for name, profile in robot_profiles().items()
                            if profile.get('xacro') and 'pybullet' in (profile.get('supported_simulators') or ['pybullet'])]
    rows = {}
    for name in names:
        try:
            done = subprocess.run([sys.executable, __file__, '--one', name], capture_output=True, text=True, timeout=300)
            found = [line for line in done.stdout.splitlines() if line.startswith('RESULT ')]
            rows[name] = json.loads(found[-1][7:]) if found else dict(error=(done.stderr or done.stdout)[-300:], code=done.returncode)
        except subprocess.TimeoutExpired:
            rows[name] = dict(error='timed out')
        print(name, file=sys.stderr, flush=True)
    print(json.dumps(rows, indent=1))


if __name__ == '__main__':
    main()
