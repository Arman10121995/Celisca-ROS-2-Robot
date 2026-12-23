#!/usr/bin/env python3
"""Compare every MuJoCo robot's simulated mass with the mass its description authors.

Builds each profile's MJCF the way the MuJoCo spawner does and compares the
compiled mass, body by body for the moving links, with the URDF. The URDF
importer welds the root link to the world and drops its inertia, together with
that of every link fixed to it, so a base restored without them weighs what its
collision shapes would at water density. One subprocess per robot, so a crash
is a row, not the end of the scan. Prints one JSON object.
"""
import argparse
import json
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET


def source_masses(root):
    """{link that moves on its own (or the root): authored mass of it and everything fixed to it}."""
    parents = {j.find('child').get('link'): (j.find('parent').get('link'), j.get('type')) for j in root.findall('joint')}
    masses = {}
    for link in root.findall('link'):
        name = link.get('name')
        while name in parents and parents[name][1] == 'fixed':
            name = parents[name][0]
        mass = link.find('inertial/mass')
        masses[name] = masses.get(name, 0.) + (float(mass.get('value')) if mass is not None else 0.)
    return masses, next(link.get('name') for link in root.findall('link') if link.get('name') not in parents)


def compiled(urdf, packages, base_dir, **options):
    import mujoco
    from robot_lab_mujoco.mujoco_spawner import _FALLBACK_MJCF, _build_mjcf_from_urdf
    mjcf = _build_mjcf_from_urdf(urdf, packages, robot_name='mass_scan', base_dir=base_dir, **options)
    if mjcf == _FALLBACK_MJCF:
        raise RuntimeError('MuJoCo could not import the description')
    model = mujoco.MjModel.from_xml_string(mjcf)
    return {model.body(i).name: float(model.body_mass[i]) for i in range(1, model.nbody)}


def scan(name):
    from ament_index_python.packages import get_package_share_directory
    from robot_lab_adapter.legged_training import robot_profiles
    from robot_lab_mujoco import mujoco_spawner as spawner
    profile = robot_profiles()[name]
    path = profile['xacro']
    if not os.path.isabs(path):
        path = os.path.join(get_package_share_directory(profile['package']), path)
    # Installed assets are plain URDF data; only the repository's own files go through xacro.
    urdf = open(path).read() if path.endswith('.urdf') else spawner._xacro_to_urdf(path)
    packages = {}
    for package in set(re.findall(r'package://([^/]+)/', urdf)) | {profile.get('package') or 'robot_lab_robots'}:
        try:
            packages[package] = get_package_share_directory(package)
        except Exception:  # noqa: BLE001
            pass
    root = ET.fromstring(urdf)
    if root.tag != 'robot':
        return dict(skipped='native MJCF, no URDF import')
    source, root_link = source_masses(root)
    declared = (profile.get('drive') or {}).get('mujoco_preserve_fixed_root_inertia')
    fixed_base = spawner._urdf_fixed_to_world(urdf)
    row = dict(source_mass_kg=round(sum(source.values()), 6), fixed_base=fixed_base, declared=declared)
    modes = dict(legacy=False, default=None) if '--legacy' in sys.argv else dict(default=declared)
    for label, option in modes.items():
        bodies = compiled(urdf, packages, os.path.dirname(path), preserve_fixed_root=option)
        moving = {link: round(bodies[link]-mass, 6) for link, mass in source.items()
                  if link != root_link and link in bodies and abs(bodies[link]-mass) > max(1e-3, 1e-3*mass)}
        row[label] = dict(mass_kg=round(sum(bodies.values()), 6), base_kg=round(bodies.get('mass_scan_base', 0.), 6),
                          moving_links_off_by_kg=moving)
    row['source_base_kg'] = round(source[root_link], 6)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('robots', nargs='*', help='profiles to scan (default: every one MuJoCo supports)')
    parser.add_argument('--legacy', action='store_true', help='also compile with the base inertia inferred as before December 23')
    parser.add_argument('--one', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.one:
        print('\nRESULT ' + json.dumps(scan(args.one)))
        return
    from robot_lab_adapter.legged_training import robot_profiles
    names = args.robots or [name for name, profile in robot_profiles().items()
                            if profile.get('xacro') and 'mujoco' in (profile.get('supported_simulators') or ['mujoco'])]
    rows = {}
    for name in names:
        command = [sys.executable, __file__, '--one', name] + (['--legacy'] if args.legacy else [])
        try:
            done = subprocess.run(command, capture_output=True, text=True, timeout=300)
            found = [line for line in done.stdout.splitlines() if line.startswith('RESULT ')]
            rows[name] = json.loads(found[-1][7:]) if found else dict(error=(done.stderr or done.stdout)[-300:], code=done.returncode)
        except subprocess.TimeoutExpired:
            rows[name] = dict(error='timed out')
        print(name, file=sys.stderr, flush=True)
    print(json.dumps({name: row for name, row in rows.items() if 'skipped' not in row}, indent=1))


if __name__ == '__main__':
    main()
