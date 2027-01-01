#!/usr/bin/env python3
"""Write failing-cells-batch.yaml for scripts/r9_3_index_missions.py from the reports beside this script."""
import glob
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
REL = 'docs/status/evidence/v13-failing-cells-2026-12-26'
DATE = '2026-12-26'
LATER = {'map_b2_nav': '2026-12-27', 'tiago_gain_nav': '2026-12-27', 'husky_slip_nav': '2026-12-31',
         'husky_slip_nav2': '2027-01-01', 'go2_amcl_nav': '2027-01-01'}
# Rounds driven with a patch applied: the commit that holds the files as they ran.
PATCHED = {'husky_slip_nav2': '755db6c4', 'go2_amcl_nav': '4a2f6261'}
QUEUED = ('turtlebot_nav', 'office_amcl', 'office_panels', 'vacuum_backoff', 'b2_amcl_odometry', 'b2_isaac_curves')   # dated by their last run
CALIBRATION_FILES = [
    'scripts/r7_2_calibration_room_check.sh', 'scripts/r7_2_calibration_room_check.py',
    'src/robot_lab_algorithms/robot_lab_algorithms/camera_calibration.py',
    'src/robot_lab_pybullet/python/robot_lab_pybullet/pybullet_spawner.py',
    'src/robot_lab_maps/maps/calibration_room/worlds/calibration_room.world',
    'src/robot_lab_maps/mjcf/calibration_room.xml',
    'src/robot_lab_models/models/robot_lab_calibration_board/meshes/board.dae']

# The index settles equal dates by order: a repeat comes after the round it repeats.
MISSIONS = ('a1_nav', 'b2_nav', 'b2_quiet_nav', 'stretch_nav', 'stretch_limits_nav', 'limits_nav', 'odometry_nav',
            'skid_tiago_nav', 'map_nav', 'map_b2_nav', 'tiago_gain_nav', 'turtlebot_nav', 'b2_amcl_odometry',
            'b2_isaac_curves', 'husky_slip_nav', 'husky_slip_nav2', 'go2_amcl_nav')
WHEELED = ('stretch_nav', 'stretch_limits_nav', 'limits_nav', 'odometry_nav', 'skid_tiago_nav', 'map_nav',
           'tiago_gain_nav', 'turtlebot_nav', 'husky_slip_nav', 'husky_slip_nav2')
SEEDS = {'b2_quiet_nav': 'Six seeds', 'stretch_limits_nav': 'Six seeds',
         'stretch_nav': 'Up to four seeds; the round was stopped',
         'limits_nav': 'One seed, and two more after a failure',
         'odometry_nav': 'Stretch 3 six seeds; TurtleBot 4 one, and two more after a failure',
         'map_nav': 'One seed; the TurtleBot3 Waffle on Gazebo six',
         'map_b2_nav': 'Six seeds on MuJoCo, three on Isaac',
         'turtlebot_nav': 'One, three or six seeds per cell, fixed in advance',
         'b2_amcl_odometry': 'Six seeds', 'b2_isaac_curves': 'Six seeds',
         'husky_slip_nav': 'Six seeds, driven without the wheel slip by mistake',
         'husky_slip_nav2': 'Six seeds, the same as in the two rounds before',
         'go2_amcl_nav': 'Six seeds on Gazebo, three on MuJoCo'}

# The repeats of four older failing cells: folder, file pattern, kind, identity, scope, limitations, source files.
REPEATS = (
    ('office_nav', '*_seed?.json', 'mission_screen',
     {'robot_id': 'bumperbot', 'environment_id': 'simple_office', 'task_type': 'navigation_mission'},
     'Nav2 cancel, resume and a goal near an obstacle in simple_office, scored against simulator truth',
     ['Six seeds on Gazebo and one on each other simulator', 'The final heading is not scored'],
     ['scripts/sim_nav_mission.py', 'scripts/sim_nav_mission.sh', 'src/robot_lab_maps/maps/simple_office/maps/map.pgm']),
    ('crab', 'crab_isaac_run?.json', 'navigation_screen',
     {'robot_id': 'four_wheel_steer_car', 'environment_id': 'nav_obstacle', 'task_type': 'navigation',
      'steering_mode': 'crab', 'simulator': 'isaac'},
     'One crab goal (4 m, 3 m, 90 deg) around the obstacles, truth-measured within 0.15 m and 5 deg',
     ['One route, three runs', 'Swept circular footprint against static boxes; no measured contacts'],
     ['scripts/sim_nav_check.py', 'scripts/sim_nav_check.sh', 'src/robot_lab_navigation/launch/navigation.launch.py']),
    ('vacuum', 'gazebo_celisca_rooms_run?.json', 'cleaning_screen',
     {'robot_id': 'oomwoo', 'environment_id': 'celisca_floor_1_furniture', 'task_type': 'vacuum_rooms',
      'simulator': 'gazebo'},
     'Two rooms named by points, edges first, with unreachable paths tried again at the end',
     ['Three runs'],
     ['scripts/sim_vacuum_mission.sh', 'src/robot_lab_vacuum_cleaning/robot_lab_vacuum_cleaning/mission.py',
      'src/robot_lab_vacuum_cleaning/robot_lab_vacuum_cleaning/planner.py']),
    ('anymal', 'asset_anymal_isaac_run?.json', 'drive_screen',
     {'robot_id': 'asset_anymal', 'environment_id': 'nav_empty', 'simulator': 'isaac',
      'task_type': 'trained_policy_drive_anymal_walk_r2'},
     'Truth-measured velocity-command phases on nav_empty with the policy trained here',
     ['Three runs', 'Flat floor'], ['scripts/sim_drive_check.py', 'scripts/sim_drive_check.sh']))


# Second rounds of the same cells, each with one more source file.
REPEATS += tuple(
    (folder, pattern, kind, identity, scope, limits, [*files, extra])
    for name, pattern, kind, identity, scope, limits, files in REPEATS
    for folder, first, limits, extra in (
        ('office_amcl', 'office_nav',
         ['Six seeds on Gazebo, three on MuJoCo and one on each other simulator', 'The final heading is not scored'],
         'src/robot_lab_localization/config/robots/bumperbot/simple_office.yaml'),
        ('office_panels', 'office_nav',
         ['Six seeds on Gazebo, three on MuJoCo and Isaac and one on PyBullet', 'The final heading is not scored'],
         'src/robot_lab_localization/config/robots/bumperbot/simple_office.yaml'),
        ('vacuum_backoff', 'vacuum', limits,
         'src/robot_lab_vacuum_cleaning/robot_lab_vacuum_cleaning/vacuum_cleaner.py'))
    if name == first)


def date(folder):
    if folder not in QUEUED:
        return LATER.get(folder, DATE)
    with open(os.path.join(HERE, folder, 'progress.txt')) as stream:
        return stream.read().split()[-1][:10]


def revision(folder):
    if folder in PATCHED:
        return PATCHED[folder]
    with open(os.path.join(HERE, folder, 'revision.txt')) as stream:
        return stream.read().strip()[:8]


def group(path, kind, identity, folder, scope, limitations, files):
    commit = revision(folder)
    return {'reports': [f'{REL}/{folder}/{os.path.basename(path)}'], 'date': date(folder), 'revision': commit,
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
        if folder in PATCHED:
            sources += ['src/robot_lab_description/launch/gazebo.launch.py',
                        'src/robot_lab_robots/config/installed_overlays.yaml',
                        'src/robot_lab_utils/robot_lab_utils/gazebo_display.py']
    if folder == 'go2_amcl_nav':
        sources.append('src/robot_lab_localization/config/robots/unitree_go2/nav_obstacle.yaml')
    overlay = f'src/robot_lab_navigation/config/robots/{robot}.yaml'
    groups.append(group(
        path, 'mission_screen',
        {'robot_id': robot, 'environment_id': 'nav_obstacle', 'simulator': simulator,
         'task_type': 'navigation_mission'}, folder,
        'Nav2 cancel, resume and a goal near an obstacle on nav_obstacle, scored against simulator truth',
        [SEEDS.get(folder, 'Three seeds') + '; flat floor', 'The final heading is not scored'],
        ['scripts/sim_nav_mission.py', 'scripts/sim_nav_mission.sh',
         *([overlay] if os.path.exists(os.path.join(HERE, '../../../..', overlay)) else []), *sources]))
for folder, pattern, kind, identity, *text in REPEATS:
    for path in sorted(glob.glob(os.path.join(HERE, folder, pattern))):
        groups.append(group(path, kind, {'simulator': os.path.basename(path).split('_')[0], **identity}, folder, *text))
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
    yaml.safe_dump({'date': DATE, 'scope': 'Exact hashed named simulation screens through January 1; unlisted cells remain untested.',
                    'source_files': ['src/robot_lab_bringup/launch/simulated_robot.launch.py',
                                     'src/robot_lab_robots/config/robots.yaml'],
                    'groups': groups}, stream, sort_keys=False, width=1000)
print(len(groups))
