#!/usr/bin/env python3
"""Count the rays a Bumperbot's Gazebo lidar reports as closer than its range, while it stands, turns and drives.

Every variant changes one thing of the source robot. The world has four walls 3 m away, so every ray has a range.
"""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory as share

WORLD = '''<sdf version="1.8"><world name="probe">
<physics name="p" type="ode"><max_step_size>0.002</max_step_size><real_time_factor>1</real_time_factor></physics>
<plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
<plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
<plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
<render_engine>{engine}</render_engine></plugin>
<light type="directional" name="sun"><cast_shadows>{shadows}</cast_shadows><pose>0 0 10 0 0 0</pose>
<direction>-0.5 0.1 -0.9</direction></light>
<model name="floor"><static>true</static><link name="l"><collision name="c"><geometry><plane/></geometry></collision>
<visual name="v"><geometry><plane><size>20 20</size></plane></geometry></visual></link></model>
{walls}</world></sdf>'''
WALL = '''<model name="wall{n}"><static>true</static><pose>{x} {y} 0.5 0 0 0</pose><link name="l"><collision name="c">
<geometry><box><size>{a} {b} 1</size></box></geometry></collision><visual name="v"><geometry><box><size>{a} {b} 1</size>
</box></geometry></visual></link></model>'''
DRIVE = '''<plugin filename="ignition-gazebo-diff-drive-system" name="ignition::gazebo::systems::DiffDrive">
<left_joint>wheel_left_joint</left_joint><right_joint>wheel_right_joint</right_joint><wheel_separation>0.17</wheel_separation>
<wheel_radius>0.033</wheel_radius><topic>/probe/cmd_vel</topic></plugin>'''
VARIANTS = ('camera', 'no-camera', 'no-camera-again', 'no-camera-not-visualized', 'no-camera-no-lidar-mesh',
            'no-camera-no-oakd-mesh', 'no-camera-no-shadows', 'no-camera-10hz', 'no-camera-half-turn-range',
            'small-camera', 'no-camera-ogre1')
PHASES = (('standing', 0.0, 0.0), ('turning', 0.0, 0.6), ('driving', 0.15, 0.0), ('stopped', 0.0, 0.0))


def robot(urdf, variant):
    """Return the robot's SDF model with the one change of the variant."""
    root = ET.parse(urdf).getroot()
    plain = variant.startswith('no-camera')
    for link, name in (('laser_link', 'no-lidar-mesh'), ('oakd_link', 'no-oakd-mesh')):
        if variant.endswith(name):
            element = root.find(f"link[@name='{link}']")
            element.remove(element.find('visual'))
    for gazebo in root.findall('gazebo'):
        for plugin in gazebo.findall('plugin'):
            gazebo.remove(plugin)
        for sensor in gazebo.findall('sensor'):
            kind = sensor.get('type')
            if kind == 'imu' or kind == 'rgbd_camera' and plain:
                gazebo.remove(sensor)
            elif kind == 'rgbd_camera':
                sensor.find('update_rate').text = '5'
                if variant == 'small-camera':
                    sensor.find('update_rate').text = '1'
                    sensor.find('camera/image/width').text = sensor.find('camera/image/height').text = '16'
            elif kind == 'gpu_lidar':
                sensor.find('topic').text = '/probe/scan'
                if variant.endswith('not-visualized'):
                    sensor.find('visualize').text = 'false'
                if variant.endswith('10hz'):
                    sensor.find('update_rate').text = '10'
                if variant.endswith('half-turn-range'):
                    sensor.find('lidar/scan/horizontal/min_angle').text = '-3.14'
                    sensor.find('lidar/scan/horizontal/max_angle').text = '3.14'
    for element in root.findall('ros2_control'):
        root.remove(element)
    path = urdf.with_name(variant + '.urdf')
    path.write_text(ET.tostring(root, encoding='unicode'))
    printed = subprocess.run(['ign', 'sdf', '-p', str(path)], check=True, capture_output=True, text=True).stdout
    sdf = ET.fromstring(printed)
    model = sdf.find('model')
    model.append(ET.fromstring(DRIVE))
    model.insert(0, ET.fromstring('<pose>0 0 0.1 0 0 0</pose>'))
    return ET.tostring(model, encoding='unicode')


def scan(environment):
    """Return the ranges of the next scan."""
    try:
        text = subprocess.run(['ign', 'topic', '-e', '-n', '1', '-t', '/probe/scan'], env=environment,
                              capture_output=True, text=True, timeout=15).stdout
    except subprocess.TimeoutExpired:
        return []
    return [float(value) for value in re.findall(r'^ranges: (\S+)$', text, re.M)]


def sector(values):
    """Count the rays below and above the range and name the first and last one below it."""
    close = [index for index, value in enumerate(values) if value == float('-inf')]
    return {'rays': len(values), 'too_close': len(close), 'first': close[0] if close else None,
            'last': close[-1] if close else None, 'no_return': sum(value == float('inf') for value in values)}


def run(urdf, variant, out):
    """Run one variant in a server of its own."""
    walls = ''.join(WALL.format(n=n, x=x, y=y, a=a, b=b) for n, (x, y, a, b) in enumerate(
        ((3, 0, .1, 6), (-3, 0, .1, 6), (0, 3, 6, .1), (0, -3, 6, .1))))
    world = WORLD.format(engine='ogre' if variant.endswith('ogre1') else 'ogre2', walls=walls + robot(urdf, variant),
                         shadows='false' if variant.endswith('no-shadows') else 'true')
    path = out / (variant + '.sdf')
    path.write_text(world)
    resources = os.pathsep.join(str(Path(share(name)).parent) for name in ('robot_lab_robots',))
    environment = dict(os.environ, IGN_PARTITION='sector_' + variant, IGN_GAZEBO_RESOURCE_PATH=resources)
    server = ['ign', 'gazebo', '-r', '-s', '-v', '2']
    if not variant.endswith('ogre1'):
        server.append('--headless-rendering')
    log = open(out / (variant + '.log'), 'w')
    process = subprocess.Popen(server + [str(path), '--force-version', '6'], env=environment, stdout=log,
                               stderr=subprocess.STDOUT, start_new_session=True)
    result = {}
    try:
        deadline = time.monotonic() + 60
        while not scan(environment) and time.monotonic() < deadline and process.poll() is None:
            pass
        for phase, forward, turn in PHASES:
            subprocess.run(['ign', 'topic', '-t', '/probe/cmd_vel', '-m', 'ignition.msgs.Twist', '-p',
                            f'linear: {{x: {forward}}}, angular: {{z: {turn}}}'], env=environment, check=False)
            time.sleep(1)
            result[phase] = [sector(scan(environment)) for _ in range(4)]
    finally:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()
        log.close()
    return result


def main():
    """Run the variants and write one report."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('urdf', type=Path, help='the robot, expanded with is_ignition:=true')
    parser.add_argument('out', type=Path)
    parser.add_argument('--only', nargs='+', choices=VARIANTS, default=VARIANTS)
    options = parser.parse_args()
    options.out.mkdir(parents=True, exist_ok=True)
    urdf = options.out / 'source.urdf'
    urdf.write_text(options.urdf.read_text())
    report = {}
    for variant in options.only:
        report[variant] = run(urdf, variant, options.out)
        print(variant, {phase: [entry['too_close'] for entry in scans] for phase, scans in report[variant].items()},
              flush=True)
        (options.out / 'report.json').write_text(json.dumps(report, indent=1) + '\n')


if __name__ == '__main__':
    main()
