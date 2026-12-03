"""Launch the experimental mounted F100 on its isolated Harmonic backend."""
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
from tempfile import mkdtemp
import uuid

from launch.actions import EmitEvent, ExecuteProcess
from launch.events import Shutdown
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from .prepare_f100_harmonic import prepare, stage_display_world


def display_actions(source, world, spawn, gui, use_sim_time, environment):
    root = Path(environment.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime')).resolve(strict=True)
    if root.stat().st_dev == Path('/').stat().st_dev:
        raise ValueError('Harmonic F100 sessions require the Robot Lab runtime on the mounted SSD.')
    harmonic = root / 'gazebo_harmonic'
    overlay = harmonic / 'gz_ros2_control-0.7.21/install/gz_ros2_control'
    if not (overlay / 'lib/libgz_ros2_control-system.so').is_file():
        raise ValueError('Provision the isolated Harmonic controller with scripts/provision_harmonic_ros2_control.sh.')

    output = Path(mkdtemp(prefix='f100-display-', dir=harmonic))
    (output / 'tmp').mkdir()
    (output / 'ros').mkdir()
    source = Path(source).resolve(strict=True)
    prepared = prepare(source, output, arm_control='native')
    stage = output / 'world.sdf'
    model, topics = stage_display_world(world, prepared, stage, spawn)
    (output / 'session.json').write_text(json.dumps({
        'source_world': str(Path(world).resolve()), 'source_world_sha256': sha256(Path(world).read_bytes()).hexdigest(),
        'staged_world_sha256': sha256(stage.read_bytes()).hexdigest(),
        'source_description_sha256': sha256(source.read_bytes()).hexdigest(),
        'prepared_model_sha256': sha256(prepared.read_bytes()).hexdigest(),
        'spawn': spawn, 'object_topics': topics,
    }, indent=2) + '\n')
    scoped = dict(GZ_PARTITION='robot_lab_f100_' + uuid.uuid4().hex,
                  GZ_DISCOVERY_MSG_PORT='10427', GZ_DISCOVERY_SRV_PORT='10428',
                  TMPDIR=str(output / 'tmp'), ROS_LOG_DIR=str(output / 'ros'))
    server_env = dict(scoped)
    for key, prefix in (('GZ_SIM_SYSTEM_PLUGIN_PATH', overlay / 'lib'),
                        ('LD_LIBRARY_PATH', overlay / 'lib'), ('AMENT_PREFIX_PATH', overlay)):
        server_env[key] = os.pathsep.join(filter(None, (str(prefix), environment.get(key))))

    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': ParameterValue((output / 'robot.urdf').read_text(), value_type=str),
                          'use_sim_time': use_sim_time}],
             additional_env=scoped),
        ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '-v', '3', '--physics-engine',
                            'gz-physics-bullet-featherstone-plugin', str(stage)], output='screen',
                       additional_env=server_env, on_exit=[EmitEvent(event=Shutdown(reason='Harmonic server exited'))]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', 'mecanum_wheel_controller',
                        '--controller-manager-timeout', '50', '--switch-timeout', '30'], additional_env=scoped),
        ExecuteProcess(cmd=[sys.executable, '-s', '-m', 'robot_lab_adapter.gz_f100_control',
                            '--model', model, '--asset-receipt', str(source.with_name('integration.json')),
                            '--body-topics', json.dumps(topics, sort_keys=True)], output='screen',
                       additional_env=scoped, on_exit=[EmitEvent(event=Shutdown(reason='Harmonic control exited'))]),
    ]
    if gui:
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-g', '-v', '3'], output='screen', additional_env=scoped))
    return actions
