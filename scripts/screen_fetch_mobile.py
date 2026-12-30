#!/usr/bin/env python3
"""Stage mobile Fetch privately. Register a backend only after drive, command loss and arm checks."""
import argparse
import datetime
import fcntl
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import yaml

from provision_extension_assets import (ROOT, checkpoint_robots, digest, load_source,
                                         robot_entity, write_json, write_yaml)
from screen_local_arm_bench import complete, retain_trial
from robot_lab_utils.fetch_mobile import mobile_model
from robot_lab_utils.local_arm_bench import IMPORTS, REVISION
from robot_lab_utils.urdf_articulation import URDFArticulation

NAME = 'asset_fetch_drive'
BACKENDS = ('mujoco', 'pybullet', 'isaac')
ORIGINAL, ENTRY, _ = IMPORTS['fetch']


def prepare(store, run, backend):
    source = load_source('robot_assets')
    if source['revision'] != REVISION or ENTRY not in source['entries'] or backend not in BACKENDS:
        raise ValueError('Unexpected Fetch source or backend')
    model = store/'models'/ORIGINAL/REVISION/'model.urdf'
    text, servo, drive, sensors = mobile_model(model)
    path = run/'mobile.urdf'
    path.write_text(text)
    contract = URDFArticulation(servo, text, path)
    profile = dict(name=NAME, package='robot_lab_robots', xacro=str(path), external_asset=True,
        type='mobile_manipulator', asset_origin='extension', source_id=source['id'], source_entry=ENTRY,
        source_revision=REVISION, articulation=servo, drive=drive, drive_in_display=True, sensor_config=sensors,
        supported_simulators=[backend], supported_modes=['display'], default_mode='display',
        spawn=dict(z=.006), default_map='nav_empty', features=['velocity_base', 'articulated_arm',
            'joint_control', 'lidar_2d', 'rgbd_camera', 'imu'], implementation_state='experimental',
        validation_state='pending', qualification_state='experimental_unqualified',
        notes='Local Fetch. Differential drive on the imported wheels with two lab sliding supports. '
              'Drive and Mobile arm inhibit each other. Lab servos, head RGB-D, upright lidar and IMU. '
              'Display on nav_empty only. No navigation or hardware qualification.')
    private = run/'external_assets/installed/robots.yaml'
    private.parent.mkdir(parents=True)
    write_yaml(private, {'robots': {NAME: profile}})
    code = ['scripts/' + name + '.py' for name in ('screen_fetch_mobile', 'screen_local_arm_bench',
            'sim_drive_check', 'screen_urdf_arm', 'run_with_launch')]
    code += ['src/robot_lab_utils/robot_lab_utils/' + name + '.py' for name in
             ('fetch_mobile', 'local_arm_bench', 'urdf_articulation', 'urdf_lab_servos')]
    code.append(f'src/robot_lab_{backend}/python/robot_lab_{backend}/{backend}_spawner.py')
    return source, profile, dict(robot=NAME, original=ORIGINAL, simulator=backend, mode='display',
        map='nav_empty', model_sha256=contract.model_sha256, imported_sha256=digest(model),
        profile_sha256=digest(private), source_entry=ENTRY, source_revision=REVISION,
        code_revision=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=ROOT, text=True).strip(),
        code_hashes={p: digest(ROOT/p) for p in code}, trials={})


def drive_complete(report, loss=False):
    """Check signs and physical motion in the settled intervals, including a zero command and silence."""
    if (report.get('error') or report.get('odom') != '/odom/ground_truth'
            or report.get('cmd_topic') != '/cmd_vel' or report.get('phase_clock') != 'sim'):
        return False
    expected = ['straight'] if loss else ['straight', 'left_arc', 'right_arc', 'reverse_left',
                                         'tight_left', 'spin_in_place', 'stop']
    rows = report.get('phases', [])
    if [row.get('phase') for row in rows] != expected:
        return False
    for row in rows:
        measured = row.get('measured') or {}
        vx, vy, wz = (measured.get(key) for key in ('vx', 'vy', 'wz'))
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in (vx, vy, wz)):
            return False
        if abs(vx) > .24 or abs(vy) > .06 or abs(wz) > .48:
            return False
        phase = row['phase']
        if phase == 'stop':
            if math.hypot(vx, vy) > .01 or abs(wz) > .03:
                return False
        elif phase == 'spin_in_place':
            if math.hypot(vx, vy) > .04 or wz < .15:
                return False
        else:
            if vx * (-1 if phase == 'reverse_left' else 1) < .07:
                return False
            if phase == 'straight':
                if abs(wz) > .05:
                    return False
            elif wz * (-1 if phase == 'right_arc' else 1) < .10:
                return False
    if not loss:
        return True
    tail = report.get('publisher_loss') or {}
    return all(isinstance(tail.get(k), (int, float)) and lo <= tail[k] <= hi for k, lo, hi in (
        ('duration_s', 2.8, 4.), ('tail_vx_mps', -.01, .01), ('tail_wz_rps', -.03, .03),
        ('coast_distance_m', 0., .35)))


def passed(receipt, profile):
    trials = receipt['trials']
    return (set(trials) == {'drive', 'loss', 'arm'}
            and all(row['returncode'] == 0 for row in trials.values())
            and drive_complete(trials['drive']['report'])
            and drive_complete(trials['loss']['report'], True)
            and complete(trials['arm']['report'], receipt['model_sha256'], profile['articulation']['joints']))


def compatible_profile(previous, profile, backend):
    """Keep earlier registrations only when their physical settings are intact."""
    if any(previous.get(k) != profile[k] for k in profile
           if k not in ('xacro', 'supported_simulators', 'notes', 'articulation')):
        return False
    old, new = previous.get('articulation'), profile['articulation']
    if not isinstance(old, dict):
        return False
    changes = {key for key in old.keys() | new.keys() if old.get(key) != new.get(key)}
    return not changes or (backend == 'pybullet' and 'pybullet' not in previous['supported_simulators']
                           and changes <= {'pybullet_support_contacts', 'pybullet_added_link_inertia'})


def register(store, source, profile, evidence):
    receipt = json.loads(evidence.read_text())
    backend = receipt['simulator']
    run = evidence.parent
    if (profile['name'] != NAME or receipt['robot'] != NAME or profile['supported_simulators'] != [backend]
            or backend not in BACKENDS or not passed(receipt, profile) or not receipt['passed']
            or receipt['source_revision'] != REVISION or receipt['source_entry'] != ENTRY
            or receipt['map'] != 'nav_empty' or receipt['mode'] != 'display'):
        raise ValueError('Missing mobile Fetch evidence')
    with (store/'locks/provision.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        staged = yaml.safe_load((run/'external_assets/installed/robots.yaml').read_text())
        if (staged['robots'] != {NAME: profile}
                or digest(store/'models'/ORIGINAL/REVISION/'model.urdf') != receipt['imported_sha256']
                or any(digest(ROOT/file) != sha for file, sha in receipt['code_hashes'].items())):
            raise ValueError('Mobile Fetch sources changed during screening')
        previous = yaml.safe_load((store/'installed/robots.yaml').read_text())['robots'].get(NAME)
        if previous and (not compatible_profile(previous, profile, backend)
                         or digest(Path(previous['xacro'])) != receipt['model_sha256']):
            raise ValueError('Refusing to overwrite an unrelated mobile Fetch configuration')
        model, record = retain_trial(store, profile, evidence, receipt)
        profile['xacro'] = str(model)
        profile['supported_simulators'] = sorted(set((previous or {}).get('supported_simulators', [])) | {backend})
        screens = list((previous or {}).get('runtime_screens', []))
        screens.append(dict(backend=backend, mode='display', maps=['nav_empty'], reports=[str(record)],
                            model_sha256=receipt['model_sha256'], task='Drive, Stop, command loss and arm joints'))
        profile['runtime_screens'] = screens
        entity = robot_entity(NAME, profile, source, ENTRY, record)
        entity['source']['license'] = 'CC BY-NC-SA 4.0, local non-commercial study only'
        entity.update(name='Fetch (mobile)', robot_class='mobile',
            tags=['extension', 'mobile_manipulator', 'complete_robot', 'two_wheels', 'arm', 'single_arm'],
            capabilities=['display', 'control', 'joint_control', 'manipulation', 'lidar_2d', 'rgbd_camera', 'imu'])
        for item in entity['evidence']:
            item['date'] = datetime.date.fromtimestamp(Path(item['reference']).stat().st_mtime).isoformat()
        checkpoint_robots(store, {NAME: profile}, [entity], [])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('backend', choices=BACKENDS)
    parser.add_argument('--register-on-pass', action='store_true')
    args = parser.parse_args()
    base = Path(os.environ['ROBOT_LAB_RUNTIME_ROOT']).resolve(strict=True)
    if base.stat().st_dev == Path('/').stat().st_dev:
        parser.error('Source scripts/ssd_env.sh and use the mounted SSD')
    store = base/'external_assets'
    run = base/'fetch-mobile'/args.backend/datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    run.mkdir(parents=True)
    print(run, flush=True)
    source, profile, receipt = prepare(store, run, args.backend)
    receipt.update(passed=False, status='started')
    evidence = run/'receipt.json'
    write_json(evidence, receipt)
    env = dict(os.environ, ROBOT_LAB_RUNTIME_ROOT=str(run), ROS_LOCALHOST_ONLY='1')
    launch = f'robot_model:={NAME} simulator:={args.backend} mode:=display map_name:=nav_empty'
    checks = dict(drive=['scripts/sim_drive_check.py', '--speed-scale', '.5'],
                  loss=['scripts/sim_drive_check.py', '--speed-scale', '.5', '--quick', '--command-loss', '--loss-sim-time'],
                  arm=['scripts/screen_urdf_arm.py', '--delta', '.15', '--ready-timeout', '150',
                       '--expect-model-sha256', receipt['model_sha256'], '--progress', str(run/'progress.json')])
    for key, args_list in checks.items():
        cmd = [sys.executable, 'scripts/run_with_launch.py', '--log', str(run/(key + '.launch.log')),
               '--timeout', '420', '--launch', launch, '--', sys.executable, *args_list]
        path = run/(key + '.txt')
        with path.open('w') as stream, (run/(key + '.err')).open('w') as err:
            code = subprocess.call(cmd, cwd=ROOT, env=env, stdout=stream, stderr=err)
        try:
            report = json.loads(path.read_text())
        except json.JSONDecodeError:
            report = {'error': 'Missing or incomplete report'}
        receipt['trials'][key] = dict(command=cmd, returncode=code, report=report, sha256=digest(path))
        write_json(evidence, receipt)
    # Preserve the three raw outputs with the immutable registration.
    raw = run/'screen.txt'
    raw.write_bytes(b'\n'.join((run/(key + '.txt')).read_bytes() for key in checks))
    receipt.update(status='ended', raw_sha256=digest(raw), passed=passed(receipt, profile))
    if (run/'progress.json').exists():
        receipt['partial_sha256'] = digest(run/'progress.json')
    write_json(evidence, receipt)
    if receipt['passed'] and args.register_on_pass:
        register(store, source, profile, evidence)
    return 0 if receipt['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
