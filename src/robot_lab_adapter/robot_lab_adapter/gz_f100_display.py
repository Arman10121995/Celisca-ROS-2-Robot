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
from robot_lab_utils.robot_description import resolve_relative_assets

from .prepare_f100_harmonic import prepare, stage_display_world


def display_actions(source, world, spawn, gui, use_sim_time, environment, profile, *,
                    pickup_pose=None, pickup_params=None):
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
    world = Path(world).resolve(strict=True)
    pick_place = profile.get('pick_place') if world.stem in profile.get('pick_place_maps', ()) else None
    if (pickup_pose is not None) != bool(pickup_params) or (pickup_params and not pick_place):
        raise ValueError('A pickup camera requires a calibrated pose, target bindings and a fetch profile.')
    prepared = prepare(source, output, arm_control='native', split_pads=bool(pick_place))
    stage = output / 'world.sdf'
    physics_hz = int(environment.get('ROBOT_LAB_F100_EXPERIMENT_HZ', '1000'))
    world_name, model, topics, collisions = stage_display_world(
        world, prepared, stage, spawn, physics_hz=physics_hz, pickup_pose=pickup_pose)
    control = [sys.executable, '-s', '-m', 'robot_lab_adapter.gz_f100_control', '--model', model,
               '--asset-receipt', str(source.with_name('integration.json')), '--body-topics', json.dumps(topics, sort_keys=True)]
    pad_config = None
    if pick_place:
        pads = json.loads((output / 'adaptations.json').read_text())['dedicated_pad_sensors']
        pad_config = dict(world=world_name, pads=pads, payloads=collisions)
        if pick_place.get('mobile', {}).get('align_live_grasp'):
            pad_config['tool_body'] = pick_place['tool_body']
        control += ['--pad-config', json.dumps(pad_config, sort_keys=True), '--arm-gravity-compensation']
    (output / 'session.json').write_text(json.dumps({
        'source_world': str(Path(world).resolve()), 'source_world_sha256': sha256(Path(world).read_bytes()).hexdigest(),
        'staged_world_sha256': sha256(stage.read_bytes()).hexdigest(),
        'source_description_sha256': sha256(source.read_bytes()).hexdigest(),
        'prepared_model_sha256': sha256(prepared.read_bytes()).hexdigest(),
        'pickup_rgbd_pose': pickup_pose, 'spawn': spawn, 'object_topics': topics, 'pad_contacts': pad_config, 'physics_hz': physics_hz,
    }, indent=2) + '\n')
    scoped = dict(GZ_PARTITION='robot_lab_f100_' + uuid.uuid4().hex,
                  GZ_DISCOVERY_MSG_PORT='10427', GZ_DISCOVERY_SRV_PORT='10428',
                  TMPDIR=str(output / 'tmp'), ROS_LOG_DIR=str(output / 'ros'))
    server_env = dict(scoped)
    for key, prefix in (('GZ_SIM_SYSTEM_PLUGIN_PATH', overlay / 'lib'),
                        ('LD_LIBRARY_PATH', overlay / 'lib'), ('AMENT_PREFIX_PATH', overlay)):
        server_env[key] = os.pathsep.join(filter(None, (str(prefix), environment.get(key))))

    # Gazebo reads native mesh paths from the staged SDF. RViz receives
    # only a string from robot_state_publisher and needs explicit file URIs.
    description = output / 'robot.urdf'
    rviz_description = resolve_relative_assets(description.read_text(), description)
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': ParameterValue(rviz_description, value_type=str),
                          'use_sim_time': use_sim_time}],
             additional_env=scoped),
        ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', '-v', '3',
                            *(['--headless-rendering'] if pickup_params else []), '--physics-engine',
                            'gz-physics-bullet-featherstone-plugin', str(stage)], output='screen',
                       additional_env=server_env, on_exit=[EmitEvent(event=Shutdown(reason='Harmonic server exited'))]),
        Node(package='controller_manager', executable='spawner', output='screen',
             arguments=['joint_state_broadcaster', 'mecanum_wheel_controller',
                        '--controller-manager-timeout', '50', '--switch-timeout', '30'], additional_env=scoped),
        ExecuteProcess(cmd=control, output='screen',
                       additional_env=scoped, on_exit=[EmitEvent(event=Shutdown(reason='Harmonic control exited'))]),
    ]
    if pickup_params:
        from robot_lab_utils.camera_model import WORKCELL_RGBD_FRAME
        x, y, z, qw, qx, qy, qz = map(str, pickup_pose)
        actions.extend([
            Node(package='tf2_ros', executable='static_transform_publisher', name='workcell_rgbd_transform',
                 arguments=['--frame-id', 'world', '--child-frame-id', WORKCELL_RGBD_FRAME,
                            '--x', x, '--y', y, '--z', z, '--qw', qw, '--qx', qx, '--qy', qy, '--qz', qz],
                 additional_env=scoped),
            ExecuteProcess(cmd=[sys.executable, '-s', '-m', 'robot_lab_adapter.gz_f100_camera'],
                           output='screen', additional_env=scoped,
                           on_exit=[EmitEvent(event=Shutdown(reason='Harmonic camera bridge exited'))]),
        ])
    if pick_place:
        actions.append(Node(package='robot_lab_bringup', executable='urdf_pick_place.py', output='screen',
                            additional_env=scoped, parameters=[{
                                'use_sim_time': use_sim_time, 'steady_command_timer': True,
                                'rgbd_simulator': 'gazebo', **(pickup_params or {}),
                                'model_path': str(source), 'world_path': str(world),
                                'articulation_config': json.dumps(profile['articulation'], sort_keys=True),
                                'pick_place_config': json.dumps(pick_place, sort_keys=True),
                                'base_x': spawn[0], 'base_y': spawn[1], 'base_z': spawn[2], 'base_yaw': spawn[5],
                            }]))
    if gui:
        actions.append(ExecuteProcess(cmd=['gz', 'sim', '-g', '-v', '3'], output='screen', additional_env=scoped))
    return actions
