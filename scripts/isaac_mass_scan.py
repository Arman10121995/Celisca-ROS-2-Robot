#!/usr/bin/env python3
"""Compare every Isaac robot's simulated mass with the mass its description authors.

Imports each profile's URDF with the options of the Isaac runtime and reads the
body masses back from the PhysX articulation. The importer writes no mass for a
link without <inertial>, so PhysX chooses one. One Isaac process measures many
robots; when a robot ends it, that robot is an error row and a new process
continues with the next. Prints one JSON object.
"""
import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET


def measure(jobs_file, results_file):
    """Runs inside Isaac's own Python."""
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    import omni.usd
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    from isaacsim.core.api import World
    from isaacsim.core.prims import Articulation
    from isaacsim.core.utils import stage as stage_utils
    from pxr import Usd, UsdPhysics
    for job in json.load(open(jobs_file)):
        with open(results_file, 'a') as out:
            out.write(json.dumps(dict(name=job['name'], started=True)) + '\n')
        row = dict(name=job['name'])
        try:
            World.clear_instance()
            omni.usd.get_context().new_stage()
            app.update()
            world = World(stage_units_in_meters=1.0)
            config = URDFImporterConfig(urdf_path=job['urdf'])
            config.merge_fixed_joints = False
            config.fix_base = job['fixed_base']
            config.collision_from_visuals = job['collision_from_visuals']
            config.joint_drive_type = 'force'
            stage_utils.add_reference_to_stage(URDFImporter(config).import_urdf(), '/World/robot')
            stage = stage_utils.get_current_stage()
            root = next(str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath('/World/robot'))
                        if p.HasAPI(UsdPhysics.ArticulationRootAPI))
            view = Articulation(prim_paths_expr=root, name='scan')
            world.scene.add(view)
            world.reset()
            masses = view.get_body_masses()
            masses = masses.cpu().numpy() if hasattr(masses, 'cpu') else masses
            row['bodies'] = {n: float(m) for n, m in zip(view.body_names, masses[0])}
            world.stop()
        except Exception as exc:  # noqa: BLE001
            row['error'] = repr(exc)[:300]
        with open(results_file, 'a') as out:
            out.write(json.dumps(row) + '\n')
    os._exit(0)


def describe(name, profile, folder):
    """(job for Isaac, {link: authored mass}, links without <inertial>), prepared as the spawner prepares it."""
    from ament_index_python.packages import get_package_share_directory
    from robot_lab_isaac import isaac_spawner as spawner
    from robot_lab_utils.urdf_base import fixed_to_world
    path = profile['xacro']
    if not os.path.isabs(path):
        path = os.path.join(get_package_share_directory(profile['package']), path)
    # Installed assets are plain URDF data; only the repository's own files go through xacro.
    text = open(path).read() if path.endswith('.urdf') else spawner._xacro_to_urdf(path)
    if ET.fromstring(text).tag != 'robot':
        return None
    packages = {}
    for package in set(re.findall(r'package://([^/]+)/', text)) | {profile.get('package') or 'robot_lab_robots'}:
        try:
            packages[package] = get_package_share_directory(package)
        except Exception:  # noqa: BLE001
            pass
    urdf, _springs = spawner._portable_description(text, packages)
    target = os.path.join(folder, name + '.urdf')
    with open(target, 'w') as out:
        out.write(urdf)
    source, bare = {}, []
    for link in ET.fromstring(urdf).findall('link'):
        mass = link.find('inertial/mass')
        source[link.get('name')] = float(mass.get('value')) if mass is not None else 0.
        if mass is None:
            bare.append(link.get('name'))
    job = dict(name=name, urdf=target, fixed_base=fixed_to_world(urdf),
               collision_from_visuals=bool(profile.get('collision_from_visuals')))
    return job, source, bare


def run_isaac(jobs, folder):
    from robot_lab_utils.isaac_env import find_isaac_python, isaac_preload_libraries
    python = find_isaac_python()
    env = dict(os.environ, ACCEPT_EULA='YES', OMNI_KIT_ACCEPT_EULA='YES')
    env['LD_PRELOAD'] = isaac_preload_libraries(python, env.get('LD_PRELOAD', ''))
    rows = {}
    while jobs:
        jobs_file, results_file = os.path.join(folder, 'jobs.json'), os.path.join(folder, 'results.jsonl')
        json.dump(jobs, open(jobs_file, 'w'))
        open(results_file, 'w').close()
        with open(os.path.join(folder, 'isaac.log'), 'a') as log:
            try:
                subprocess.run([python, '-u', os.path.abspath(__file__), '--measure', jobs_file, results_file],
                               env=env, stdout=log, stderr=log, timeout=120 + 90*len(jobs))
            except subprocess.TimeoutExpired:
                pass
        started = None
        for line in open(results_file):
            row = json.loads(line)
            if row.pop('started', False):
                started = row['name']
            else:
                rows[row.pop('name')] = row
        if started is None:
            raise RuntimeError('Isaac did not start; see %s/isaac.log' % folder)
        if started not in rows:
            rows[started] = dict(error='the Isaac process ended')
        print('%d measured' % len(rows), file=sys.stderr, flush=True)
        jobs = [job for job in jobs if job['name'] not in rows]
    return rows


def main():
    if len(sys.argv) == 4 and sys.argv[1] == '--measure':
        return measure(*sys.argv[2:])
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('robots', nargs='*', help='profiles to scan (default: every one Isaac supports)')
    args = parser.parse_args()
    from robot_lab_adapter.legged_training import robot_profiles
    profiles = robot_profiles()
    names = args.robots or [name for name, profile in profiles.items()
                            if profile.get('xacro') and 'isaac' in (profile.get('supported_simulators') or ['isaac'])]
    folder = tempfile.mkdtemp(prefix='isaac_mass_scan_')
    prepared, report = {}, {}
    for name in names:
        try:
            found = describe(name, profiles[name], folder)
            if found:
                prepared[name] = found
        except Exception as exc:  # noqa: BLE001
            report[name] = dict(error=repr(exc)[:300])
    measured = run_isaac([job for job, _source, _bare in prepared.values()], folder)
    for name, (job, source, bare) in prepared.items():
        row = measured[name]
        report[name] = dict(source_mass_kg=round(sum(source.values()), 6), links_without_inertial=len(bare),
                            fixed_base=job['fixed_base'])
        if 'error' in row:
            report[name]['error'] = row['error']
            continue
        bodies = row['bodies']
        report[name].update(
            isaac_mass_kg=round(sum(bodies.values()), 6),
            invented_kg={n: round(m, 6) for n, m in bodies.items() if n in bare and m > 1e-3},
            authored_off_by_kg={n: round(m-source[n], 6) for n, m in bodies.items()
                                if n in source and n not in bare and abs(m-source[n]) > max(1e-3, 1e-3*source[n])},
            authored_links_missing=[n for n, m in source.items() if m > 1e-3 and n not in bodies])
    print(json.dumps(report, indent=1))


if __name__ == '__main__':
    main()
