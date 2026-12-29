#!/usr/bin/env python3
"""Stage and measure a locally installed arm, then optionally register a successful screen."""
import argparse
import datetime
import fcntl
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

from provision_extension_assets import (ROOT, checkpoint_robots, digest, load_source, robot_entity,
                                         write_json, write_yaml)
from robot_lab_utils.local_arm_bench import IMPORTS, REVISION, bench_model
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import mount_to_world


def prepare(kind, backend, store, run):
    original, entry, _ = IMPORTS[kind]
    name = 'asset_' + kind + '_bench'
    source = load_source('robot_assets')
    if source['revision'] != REVISION or entry not in source['entries']:
        raise ValueError('The local arm adapter needs review against the new source')
    model = store/'models'/original/REVISION/'model.urdf'
    text, servo = bench_model(kind, model)
    mounted = mount_to_world(text, servo['fixed_base_height'])
    path = run/'mounted.urdf'
    path.write_text(mounted)
    contract = URDFArticulation(servo, mounted, path)
    notes = ('Fixed-base laboratory controls on the local import. ' +
             ('Source motor limits. Three unbounded rolls use velocity commands. Wheels idle.'
              if kind == 'fetch' else 'All 49 ranges, torques and speeds are simulation estimates. Zero inertias use mesh box estimates.') +
             ' Display only. No base drive or hardware interface. Model redistribution unreviewed.')
    profile = dict(name=name, package='robot_lab_robots', xacro=str(path), external_asset=True,
                   type='arm', asset_origin='extension', source_id=source['id'], source_entry=entry,
                   source_revision=REVISION, articulation=servo, supported_simulators=[backend],
                   supported_modes=['display'], default_mode='display', default_map='nav_empty',
                   features=['articulated_arm', 'joint_control'], implementation_state='experimental',
                   validation_state='pending', qualification_state='experimental_unqualified', notes=notes)
    private = run/'external_assets/installed'
    private.mkdir(parents=True)
    write_yaml(private/'robots.yaml', {'robots': {name: profile}})
    return source, profile, dict(robot=name, original=original, simulator=backend, mode='display', map='nav_empty',
        model_sha256=contract.model_sha256, imported_sha256=digest(model), profile_sha256=digest(private/'robots.yaml'),
        source_entry=entry, source_revision=REVISION, code_revision=subprocess.check_output(
            ['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
        code_hashes={p: digest(ROOT/p) for p in ('scripts/screen_local_arm_bench.py', 'scripts/screen_urdf_arm.py',
            'scripts/run_with_launch.py', 'src/robot_lab_utils/robot_lab_utils/local_arm_bench.py',
            'src/robot_lab_utils/robot_lab_utils/urdf_articulation.py', 'src/robot_lab_utils/robot_lab_utils/urdf_lab_servos.py')})


def complete(report, model_hash, joints):
    """Require actual movement on every channel, including short finger slides."""
    if report.get('model_sha256') != model_hash or not report.get('plant_id') or report.get('passed') is not True:
        return False
    changes = report.get('revocations')
    if not isinstance(changes, dict) or set(changes) != {'stop', 'watchdog'}:
        return False
    generations = [report['plant_id'], changes['stop'], changes['watchdog']]
    if not all(isinstance(g, str) and g for g in generations) or len(set(generations)) != 3:
        return False
    positions = {n for n, s in joints.items() if s['mode'] == 'position'}
    rates = set(joints) - positions
    for key, names in [('phases', positions), ('rate_phases', rates)]:
        rows = report.get(key, [])
        if len(rows) != len(names) or {r['joint'] for r in rows} != names:
            return False
        for row in rows:
            if row.get('passed') is not True:
                return False
            if key == 'phases':
                start = report['initial'][row['joint']]
                delta = row['out']['target'] - start
                movement = row['out']['final'] - start
                if not (abs(delta) > .005 and movement / delta >= .5 and row['out']['base_inhibited_seen']
                        and abs(row['back']['final'] - start) < abs(movement) * .5):
                    return False
            elif not (row['forward'] > 0 > row['backward'] and abs(row['stopped']) < .01
                      and abs(row['stopped_again']) < .01):
                return False
    return all(report.get(k, {}).get('passed') is True for k in ('stop', 'watchdog'))


def retain_file(src, dest, expected):
    """Keep immutable local assets under the provisioning lock, never in the trial log tree."""
    if dest.exists():
        if digest(dest) != expected:
            raise ValueError(f'Existing local bench artifact changed: {dest}')
        return
    dest.parent.mkdir(parents=True, exist_ok=True)
    temporary = dest.with_name(dest.name + '.new')
    try:
        shutil.copy2(src, temporary)
        if digest(temporary) != expected:
            raise ValueError(f'Local bench artifact changed after screening: {src}')
        temporary.replace(dest)
    finally:
        temporary.unlink(missing_ok=True)


def retain_trial(store, profile, evidence, receipt):
    """Retain the exact URDF and evidence. Meshes stay in the original SSD import."""
    name = profile['name']
    model = store/'models'/name/REVISION/receipt['model_sha256']/'model.urdf'
    folder = store/'evidence'/name/receipt['simulator']/digest(evidence)
    run = evidence.parent
    retain_file(Path(profile['xacro']), model, receipt['model_sha256'])
    retain_file(run/'external_assets/installed/robots.yaml', folder/'robots.yaml', receipt['profile_sha256'])
    retain_file(run/'screen.txt', folder/'screen.txt', receipt['raw_sha256'])
    if receipt.get('partial_sha256'):
        retain_file(run/'progress.json', folder/'progress.json', receipt['partial_sha256'])
    retain_file(evidence, folder/'receipt.json', folder.name)
    return model, folder/'receipt.json'


def compatible_controller(previous, current, qualified):
    """Only unqualified simulator overrides can change underneath retained screens."""
    overrides = {'isaac_joint_armature': 'isaac', 'isaac_rate_damping_scale': 'isaac',
                 'isaac_zero_rate_brake': 'isaac',
                 'isaac_position_gain_scale': 'isaac', 'mujoco_joint_armature': 'mujoco',
                 'mujoco_rate_damping_scale': 'mujoco'}
    if not isinstance(previous, dict) or not isinstance(current, dict):
        return False
    return all((key in previous and key in current and previous[key] == current[key])
               or (key in overrides and overrides[key] not in qualified)
               for key in previous.keys() | current.keys())


def publish(store, kind, source, profile, evidence):
    """Only add a backend to a matching model and controller, retaining prior screens."""
    import yaml
    name = profile['name']
    receipt = json.loads(evidence.read_text())
    backend = receipt['simulator']
    if (receipt.get('robot') != name or receipt.get('passed') is not True or receipt.get('returncode') != 0
            or receipt.get('source_revision') != REVISION or profile['supported_simulators'] != [backend]
            or receipt.get('mode') != 'display' or receipt.get('map') != 'nav_empty'
            or not complete(receipt['report'], receipt['model_sha256'], profile['articulation']['joints'])):
        raise ValueError('Refusing to publish an incomplete or mismatched bench screen')
    (store/'locks').mkdir(parents=True, exist_ok=True)
    with (store/'locks/provision.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        original, entry, _ = IMPORTS[kind]
        if (receipt.get('original') != original or receipt.get('source_entry') != entry
                or digest(store/'models'/original/REVISION/'model.urdf') != receipt['imported_sha256']):
            raise ValueError('The source import changed during the screen')
        staged = yaml.safe_load((evidence.parent/'external_assets/installed/robots.yaml').read_text())
        if staged['robots'][name] != yaml.safe_load(yaml.safe_dump(profile)):
            raise ValueError('The staged controller differs from the profile to be registered')
        installed = store/'installed/robots.yaml'
        previous = yaml.safe_load(installed.read_text())['robots'].get(name)
        changed_drive = False
        if previous:
            # This exact backend has just passed the full screen with the
            # staged controller. Other installed drives must remain intact.
            retained = set(previous['supported_simulators']) - {backend}
            if (not compatible_controller(previous.get('articulation'), profile['articulation'], retained)
                    or digest(Path(previous['xacro'])) != digest(Path(profile['xacro']))):
                raise ValueError('Refusing to overwrite an unrelated or modified bench')
            changed_drive = not compatible_controller(previous['articulation'], profile['articulation'], [backend])
            profile['supported_simulators'] = sorted(retained | {backend})
        model, evidence = retain_trial(store, profile, evidence, receipt)
        profile['xacro'] = str(model)
        screens = list((previous or {}).get('runtime_screens', []))
        current = dict(backend=backend, mode='display', maps=['nav_empty'], model_sha256=receipt['model_sha256'],
                       reports=[str(evidence)], task='Fixed-base joint motion, Stop and command-loss hold')
        # Keep one entry per backend. A repeat adds evidence without
        # duplicating robot details in the GUI.
        other = []
        for prior in screens:
            if prior['backend'] == backend:
                # Historical evidence stays in the SSD store. Only group
                # repeats using the same controller under the active badge.
                if not changed_drive:
                    current['reports'] = list(dict.fromkeys([*prior['reports'], *current['reports']]))
            else:
                other.append(prior)
        profile['runtime_screens'] = [*other, current]
        entity = robot_entity(name, profile, source, profile['source_entry'], evidence)
        entity['source']['license'] = ('CC BY-NC-SA 4.0, local non-commercial study only'
            if kind == 'fetch' else 'BSD tag only, licence text unconfirmed, local study only')
        entity.update(name=kind.title() + ' (fixed base)', robot_class='manipulator',
                      tags=['extension', 'arm', 'experimental_control', 'dual_arm' if kind == 'ginger' else 'single_arm'],
                      capabilities=['display', 'joint_control', 'manipulation'])
        for item in entity['evidence']:
            item['date'] = datetime.date.fromtimestamp(Path(item['reference']).stat().st_mtime).isoformat()
        checkpoint_robots(store, {name: profile}, [entity], [])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('kind', choices=IMPORTS)
    parser.add_argument('backend', choices=['mujoco', 'pybullet', 'isaac'])
    parser.add_argument('--register-on-pass', action='store_true')
    args = parser.parse_args()
    base = Path(os.environ['ROBOT_LAB_RUNTIME_ROOT']).resolve(strict=True)
    if base.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Source scripts/ssd_env.sh and use the mounted SSD')
    store = base/'external_assets'
    run = base/'local-arm-bench'/args.kind/args.backend/datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    run.mkdir(parents=True)
    print(run, flush=True)
    source, profile, receipt = prepare(args.kind, args.backend, store, run)
    launch = 'robot_model:={} simulator:={} mode:=display map_name:=nav_empty'.format(profile['name'], args.backend)
    command = [sys.executable, 'scripts/run_with_launch.py', '--log', str(run/'launch.log'), '--launch', launch,
               '--', sys.executable, 'scripts/screen_urdf_arm.py', '--delta', '.15', '--ready-timeout', '150',
               '--expect-model-sha256', receipt['model_sha256'], '--progress', str(run/'progress.json')]
    evidence = run/'receipt.json'
    receipt.update(command=command, status='started')
    write_json(evidence, receipt)
    env = dict(os.environ, ROBOT_LAB_RUNTIME_ROOT=str(run), ROS_LOCALHOST_ONLY='1')
    with (run/'screen.txt').open('w') as stdout, (run/'screen.err').open('w') as stderr:
        code = subprocess.call(command, cwd=ROOT, env=env, stdout=stdout, stderr=stderr)
    receipt.update(returncode=code, status='ended', raw_sha256=digest(run/'screen.txt'))
    if (run/'progress.json').is_file():
        receipt['partial_sha256'] = digest(run/'progress.json')
    write_json(evidence, receipt)
    try:
        report = json.loads((run/'screen.txt').read_text())
    except json.JSONDecodeError:
        receipt.update(passed=False, error='No complete JSON screen report')
        write_json(evidence, receipt)
        return 1
    receipt.update(report=report, passed=code == 0 and complete(report, receipt['model_sha256'], profile['articulation']['joints']))
    write_json(evidence, receipt)
    if not receipt['passed']:
        return 1
    if args.register_on_pass:
        publish(store, args.kind, source, profile, evidence)
    return 0


if __name__ == '__main__':
    sys.exit(main())
