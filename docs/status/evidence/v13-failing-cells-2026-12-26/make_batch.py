#!/usr/bin/env python3
"""Write failing-cells-batch.yaml for scripts/r9_3_index_missions.py from the reports beside this script."""
import glob
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REL = 'docs/status/evidence/v13-failing-cells-2026-12-26'
DATE = '2026-12-26'
CALIBRATION_FILES = [
    'scripts/r7_2_calibration_room_check.sh', 'scripts/r7_2_calibration_room_check.py',
    'src/robot_lab_algorithms/robot_lab_algorithms/camera_calibration.py',
    'src/robot_lab_pybullet/python/robot_lab_pybullet/pybullet_spawner.py',
    'src/robot_lab_maps/maps/calibration_room/worlds/calibration_room.world',
    'src/robot_lab_maps/mjcf/calibration_room.xml',
    'src/robot_lab_models/models/robot_lab_calibration_board/meshes/board.dae']

# The index settles equal dates by order: a repeat comes after the round it repeats.
MISSIONS = ('a1_nav', 'b2_nav', 'b2_quiet_nav', 'stretch_nav', 'stretch_limits_nav', 'limits_nav', 'odometry_nav',
            'skid_tiago_nav', 'map_nav')
WHEELED = ('stretch_nav', 'stretch_limits_nav', 'limits_nav', 'odometry_nav', 'skid_tiago_nav', 'map_nav')
SEEDS = {'b2_quiet_nav': 'Six seeds', 'stretch_limits_nav': 'Six seeds',
         'stretch_nav': 'Up to four seeds; the round was stopped',
         'limits_nav': 'One seed, and two more after a failure',
         'odometry_nav': 'Stretch 3 six seeds; TurtleBot 4 one, and two more after a failure',
         'map_nav': 'One seed; the TurtleBot3 Waffle on Gazebo six'}


def revision(folder):
    with open(os.path.join(HERE, folder, 'revision.txt')) as stream:
        return stream.read().strip()[:8]


def group(path, kind, identity, folder, scope, limitations, files):
    commit = revision(folder)
    return {'reports': [f'{REL}/{folder}/{os.path.basename(path)}'], 'date': DATE, 'revision': commit,
            'hash_revision': commit, 'report_kind': kind, 'identity': identity, 'scope': scope,
            'limitations': limitations, 'source_files': files}


groups = []
for path in sorted(glob.glob(os.path.join(HERE, 'drives', '*.json'))):
    name = os.path.basename(path)[:-len('.json')]
    if name.startswith('source-hashes'):
        continue
    simulator, rest = name.split('_', 1)
    robot, screen = rest.rsplit('_nav_empty_', 1)
    loss = screen == 'loss'
    groups.append(group(
        path, 'command_loss_screen' if loss else 'drive_screen',
        {'robot_id': robot, 'environment_id': 'nav_empty', 'simulator': simulator,
         'task_type': 'command_loss' if loss else 'drive'}, 'drives',
        'Truth-measured coast after the command stream ends on nav_empty' if loss
        else 'Truth-measured velocity-command phases on nav_empty',
        ['One run per cell', 'Flat floor'], ['scripts/sim_drive_check.py', 'scripts/sim_drive_check.sh']))
for path in [path for folder in MISSIONS for path in sorted(glob.glob(os.path.join(HERE, folder, '*_seed?.json')))]:
    folder = os.path.basename(os.path.dirname(path))
    robot, simulator = os.path.basename(path).split('_nav_obstacle')[0].rsplit('_', 1)
    sources = ['src/robot_lab_adapter/robot_lab_adapter/legged_policy.py',
               'src/robot_lab_adapter/robot_lab_adapter/legged_policy_controller.py']
    if folder in WHEELED:   # their files start with the simulator
        simulator, robot = os.path.basename(path).split('_nav_obstacle')[0].split('_', 1)
        sources = ['src/robot_lab_navigation/launch/navigation.launch.py']
        if simulator == 'pybullet':
            sources.append('src/robot_lab_pybullet/python/robot_lab_pybullet/pybullet_spawner.py')
    overlay = f'src/robot_lab_navigation/config/robots/{robot}.yaml'
    groups.append(group(
        path, 'mission_screen',
        {'robot_id': robot, 'environment_id': 'nav_obstacle', 'simulator': simulator,
         'task_type': 'navigation_mission'}, folder,
        'Nav2 cancel, resume and a goal near an obstacle on nav_obstacle, scored against simulator truth',
        [SEEDS.get(folder, 'Three seeds') + '; flat floor', 'The final heading is not scored'],
        ['scripts/sim_nav_mission.py', 'scripts/sim_nav_mission.sh',
         *([overlay] if os.path.exists(os.path.join(HERE, '../../../..', overlay)) else []), *sources]))
for folder in sorted(glob.glob(os.path.join(HERE, 'calibration*'))):
    folder = os.path.basename(folder)
    for path in sorted(glob.glob(os.path.join(HERE, folder, '*_r?.json'))):
        groups.append(group(
            path, 'calibration_screen',
            {'robot_id': 'bumperbot', 'environment_id': 'calibration_room',
             'simulator': os.path.basename(path).split('_')[0], 'task_type': 'camera_calibration'}, folder,
            'Stop-and-shoot views of 14 chessboards over two turns; a pinhole fit compared with the camera info',
            ['One run per simulator and round', 'A simulated pinhole camera without lens distortion'],
            CALIBRATION_FILES))

with open(os.path.join(HERE, 'failing-cells-batch.yaml'), 'w') as stream:
    yaml.safe_dump({'date': DATE, 'scope': 'Exact hashed named simulation screens through December 26; unlisted cells remain untested.',
                    'source_files': ['src/robot_lab_bringup/launch/simulated_robot.launch.py',
                                     'src/robot_lab_robots/config/robots.yaml'],
                    'groups': groups}, stream, sort_keys=False, width=1000)
print(len(groups))
