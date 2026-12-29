"""MuJoCo launch adapter for Robot Lab."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _resolve_mujoco_xml(context, world_name):
    """Locate the MuJoCo MJCF/XML for the requested map.

    MJCF worlds are generated from the Gazebo ``.world`` files by
    ``robot_lab_maps/tools/gen_mjcf_worlds.py`` and named after the world.
    The ``world_path`` basename is tried as well so a map whose sim_maps key
    differs from its world name (``outdoor_terrain`` -> ``terrain_rough``)
    still finds its world.  Falling back to the empty stage is reported, not
    silent, because an unnoticed fallback looks exactly like a map that
    failed to load.
    """
    explicit = LaunchConfiguration("mujoco_world_xml", default="").perform(context).strip()
    if explicit:
        # A prepared MJCF world (e.g. a station-transfer scene with its payload).
        if not os.path.isfile(explicit):
            raise RuntimeError("mujoco_world_xml does not exist: " + explicit)
        return explicit
    maps_share = get_package_share_directory("robot_lab_maps")
    candidates = [world_name.perform(context)]
    world_path = LaunchConfiguration("world_path").perform(context)
    if world_path:
        candidate = os.path.join(os.path.dirname(os.path.dirname(world_path)),
                                 'mjcf', candidates[0] + '.xml')
        if os.path.isfile(candidate):
            return candidate
    if world_path:
        candidates.append(
            os.path.splitext(os.path.basename(world_path))[0])
    for name in candidates:
        if not name or name == "none":
            continue
        candidate = os.path.join(maps_share, "mjcf", name + ".xml")
        if os.path.exists(candidate):
            return candidate
    print("[robot_lab_mujoco] no MJCF world for %s; using the empty stage. "
          "Run robot_lab_maps/tools/gen_mjcf_worlds.py to generate it."
          % (candidates[0] or "<unnamed>"))
    return os.path.join(maps_share, "mjcf", "empty.xml")


def _build_mujoco_actions(context):
    """Construct MuJoCo nodes."""
    use_sim_time = LaunchConfiguration("use_sim_time")
    robot_package = LaunchConfiguration("robot_package")
    robot_xacro = LaunchConfiguration("robot_xacro")
    robot_name = LaunchConfiguration("robot_name")
    world_name = LaunchConfiguration("world_name")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")
    spawn_z = LaunchConfiguration("spawn_z")
    spawn_yaw = LaunchConfiguration("spawn_yaw")
    spawn_pitch = LaunchConfiguration("spawn_pitch")
    spawn_roll = LaunchConfiguration("spawn_roll")
    gui = LaunchConfiguration("gui")
    try:
        hold_position = LaunchConfiguration("hold_position")
    except Exception:
        hold_position = None

    actions = []

    # A robot-free display run (robot_model:=none) passes an empty model:
    # there is no description to publish and nothing to spawn, so only the
    # world is shown.  Building the xacro command anyway would fail the
    # whole launch.
    model_path = LaunchConfiguration("model").perform(context).strip()
    spawn_robot = bool(model_path) and model_path.lower() != "none"

    faults = context.launch_configurations.get('sensor_faults', '').strip()
    fault_remaps = []
    if faults:
        from robot_lab_utils.sensor_fault_relay import launch_actions
        fault_remaps, relay = launch_actions(faults, robot_name.perform(context), use_sim_time)
        actions.append(relay)
    native_mjcf = LaunchConfiguration('native_mjcf').perform(context).strip()
    if native_mjcf:
        return [*actions, Node(package='robot_lab_mujoco', executable='native_asset_display',
            output='screen', remappings=fault_remaps, parameters=[{
                'native_mjcf': native_mjcf, 'model': model_path,
                'arm_control': LaunchConfiguration('arm_control').perform(context),
                'locomotion_policy_config': LaunchConfiguration('locomotion_policy_config').perform(context),
                'mobile_control_config': LaunchConfiguration('mobile_control_config').perform(context),
                'native_task': LaunchConfiguration('native_task').perform(context),
                'native_camera_width':ParameterValue(LaunchConfiguration('native_camera_width',default='320'),value_type=int),
                'native_camera_height':ParameterValue(LaunchConfiguration('native_camera_height',default='240'),value_type=int),
                'articulation_control': ParameterValue(LaunchConfiguration('articulation_control'), value_type=bool),
                'adapter': LaunchConfiguration('hand_adapter').perform(context),
                'arm_planning_config': LaunchConfiguration('arm_planning_config').perform(context),
                'grasp_fixture': ParameterValue(LaunchConfiguration('grasp_fixture'), value_type=bool),
                'world_xml': _resolve_mujoco_xml(context, world_name),
                'gui': ParameterValue(gui, value_type=bool),
                'hold_position': LaunchConfiguration('hold_position').perform(context) != 'false',
                **{'spawn_'+axis: ParameterValue(LaunchConfiguration('spawn_'+axis), value_type=float)
                   for axis in ('x', 'y', 'z', 'yaw')},
            }])]

    if spawn_robot:
        # Robot description + state publisher (mirrors gazebo.launch.py).
        from robot_lab_utils.robot_description import load_description
        robot_description = ParameterValue(load_description(model_path), value_type=str)
        actions.append(
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[{
                    "robot_description": robot_description,
                    "use_sim_time": use_sim_time,
                }],
            )
        )

    mujoco_xml = _resolve_mujoco_xml(context, world_name)
    effort_config = LaunchConfiguration("effort_controller_config").perform(context)
    # BHL uses the same named effort stream as its Gazebo ros2_control profile.
    # Its balance law needs fresh state at 250 Hz; the wheel default is 50 Hz.
    bhl = "berkeley_humanoid_lite" in model_path.replace("\\", "/").split("/")
    if bhl and not effort_config:
        effort_config = os.path.join(get_package_share_directory("robot_lab_robots"),
                                     "berkeley_humanoid_lite", "config", "bhl_controllers.yaml")

    # MuJoCo physics engine + robot spawn
    high_rate_effort = bhl or bool(effort_config)
    spawner_params = {
        "model": LaunchConfiguration("model"),
        "effort_controller_config": effort_config,
        "physics_rate": 250.0 if high_rate_effort else 240.0,
        "physics_timestep": ParameterValue(
            LaunchConfiguration("physics_timestep"), value_type=float),
        "effort_joint_armature": ParameterValue(
            LaunchConfiguration("effort_joint_armature"), value_type=float),
        "perturbation_force_n": ParameterValue(
            LaunchConfiguration("perturbation_force_n"), value_type=float),
        "perturbation_start_s": ParameterValue(
            LaunchConfiguration("perturbation_start_s"), value_type=float),
        "perturbation_duration_s": ParameterValue(
            LaunchConfiguration("perturbation_duration_s"), value_type=float),
        "perturbation_axis": ParameterValue(
            LaunchConfiguration("perturbation_axis"), value_type=int),
        "publish_rate": 250.0 if high_rate_effort else 50.0,
        "world_xml": mujoco_xml,
        # Scripted <actor>s of the SDF world move as mocap bodies.
        "actor_world": LaunchConfiguration("world_path"),
        "actor_collisions": ParameterValue(LaunchConfiguration("actor_collisions"), value_type=bool),
        "noslip_iterations": ParameterValue(LaunchConfiguration('noslip_iterations'), value_type=int),
        "pickup_rgbd_pose": ParameterValue(LaunchConfiguration('pickup_rgbd_pose'), value_type=str),
        "workcell_rgbd_pose": ParameterValue(LaunchConfiguration('workcell_rgbd_pose'), value_type=str),
        "robot_name": robot_name,
        "robot_package": robot_package,
        "robot_xacro": robot_xacro,
        "spawn_x": ParameterValue(spawn_x, value_type=float),
        "spawn_y": ParameterValue(spawn_y, value_type=float),
        "spawn_z": ParameterValue(spawn_z, value_type=float),
        "spawn_yaw": ParameterValue(spawn_yaw, value_type=float),
        "spawn_pitch": ParameterValue(spawn_pitch, value_type=float),
        "spawn_roll": ParameterValue(spawn_roll, value_type=float),
        "initial_joint_positions": ParameterValue(
            LaunchConfiguration("initial_joint_positions"), value_type=str),
        "use_sim_time": use_sim_time,
        "gui": gui,
    }
    for drive_key in ("left_wheel_joint", "right_wheel_joint", "wheel_radius", "wheel_separation"):
        spawner_params[drive_key] = LaunchConfiguration(drive_key)
    # How many ticks a single loop iteration may replay to catch up with the
    # wall clock, so a heavy sensor tick cannot make the run play back slower
    # than real time.  0 disables catch-up.
    # Effort-driven legged/humanoid controllers close their loop on each new
    # joint/IMU sample. Replaying multiple physics ticks with one old torque
    # command turns a transient overrun into an open-loop fall. Keep catch-up
    # for wheel velocity drives, whose commands are safe to hold between ticks.
    spawner_params["max_catch_up_ticks"] = (
        0 if high_rate_effort else LaunchConfiguration("max_catch_up_ticks"))
    # The whole drive block as JSON (a car's steering joints and limits).
    spawner_params["drive_config"] = ParameterValue(
        LaunchConfiguration("drive_config"), value_type=str)
    spawner_params['articulation_config'] = ParameterValue(
        LaunchConfiguration('articulation_config'), value_type=str)
    # In-step joint PD for a model-matched legged policy (robot_lab_mujoco/
    # joint_pd.py); built and validated by the parent launch from the
    # policy's own contract.  Empty keeps the passive/effort plant.
    joint_pd_config = LaunchConfiguration("joint_pd_config").perform(context).strip()
    spawner_params["gait_contact_config"] = LaunchConfiguration("gait_contact_config").perform(context)
    spawner_params["track_config"] = LaunchConfiguration("track_config").perform(context)
    spawner_params["amphibious_config"] = LaunchConfiguration("amphibious_config").perform(context)
    spawner_params['gait_probe_config']=LaunchConfiguration('gait_probe_config').perform(context)
    spawner_params["gait_floor_reference"] = LaunchConfiguration("gait_floor_reference").perform(context)
    if joint_pd_config:
        spawner_params["joint_pd_config"] = joint_pd_config
        spawner_params["pd_joint_armature"] = ParameterValue(
            LaunchConfiguration("pd_joint_armature"), value_type=float)
    height_scan = LaunchConfiguration("height_scan").perform(context).strip()
    if height_scan:
        spawner_params["height_scan"] = height_scan
    # Static-world collision midphase (world_collision.py): 'auto' disables
    # it above the measured flex-element crossover, 'on'/'off' force it.
    spawner_params["world_midphase"] = LaunchConfiguration("world_midphase").perform(context)
    spawner_params["world_flex_culling"] = LaunchConfiguration("world_flex_culling").perform(context).lower() == "true"
    spawner_params["profile_period_s"] = ParameterValue(LaunchConfiguration("profile_period_s"), value_type=float)
    spawner_params["sensor_thread"] = LaunchConfiguration("sensor_thread").perform(context).lower() == "true"
    from robot_lab_utils.sensor_config import sensor_parameters
    spawner_params.update(sensor_parameters(
        LaunchConfiguration('sensor_config').perform(context),
        load_description(model_path) if spawn_robot else None))
    if hold_position is not None:
        try:
            spawner_params["hold_position"] = ParameterValue(hold_position, value_type=str)
        except Exception:
            pass
    engine_env = {}
    headroom = LaunchConfiguration('flex_headroom', default='false').perform(context).lower() == 'true'
    if LaunchConfiguration('static_flex_engine', default='false').perform(context).lower() == 'true':
        from robot_lab_utils.static_flex_registry import environment
        engine_env = environment(robot_name.perform(context), mujoco_xml, context.environment)
    elif headroom:
        raise ValueError('flex_headroom requires static_flex_engine')
    spawner_params['flex_headroom'] = headroom
    actions.append(
        Node(
            package="robot_lab_mujoco",
            executable="mujoco_spawner",
            additional_env=engine_env,
            name="mujoco_spawner",
            output="screen",
            remappings=fault_remaps,
            parameters=[spawner_params],
        )
    )

    # NOTE: The MuJoCo spawner already publishes joint_states, odom,
    # TF, scan, imu, and clock directly.  No separate sensor_bridge needed.

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("left_wheel_joint", default_value="wheel_left_joint"),
        DeclareLaunchArgument("right_wheel_joint", default_value="wheel_right_joint"),
        DeclareLaunchArgument("wheel_radius", default_value="0.033"),
        DeclareLaunchArgument("wheel_separation", default_value="0.17"),
        DeclareLaunchArgument("drive_config", default_value=""),
        DeclareLaunchArgument('articulation_config', default_value=''),
        DeclareLaunchArgument('sensor_config', default_value=''),
        DeclareLaunchArgument('workcell_rgbd_pose', default_value=''),
        DeclareLaunchArgument('pickup_rgbd_pose', default_value=''),
        DeclareLaunchArgument('noslip_iterations', default_value='-1'),
        DeclareLaunchArgument("world_name", default_value="empty"),
        DeclareLaunchArgument("world_package", default_value="robot_lab_maps"),
        DeclareLaunchArgument("world_path", default_value=""),
        DeclareLaunchArgument("mujoco_world_xml", default_value="",
                              description="Explicit MJCF world, e.g. a prepared scene with loose objects; overrides the map lookup."),
        DeclareLaunchArgument("model", default_value=""),
        DeclareLaunchArgument('native_mjcf', default_value=''),
        DeclareLaunchArgument('arm_control', default_value='none'),
        DeclareLaunchArgument('locomotion_policy_config', default_value=''),
        DeclareLaunchArgument('mobile_control_config', default_value=''),
        DeclareLaunchArgument('native_task', default_value='display'),
        DeclareLaunchArgument('native_camera_width',default_value='320'),
        DeclareLaunchArgument('native_camera_height',default_value='240'),
        DeclareLaunchArgument('articulation_control', default_value='false'),
        DeclareLaunchArgument('hand_adapter', default_value=''),
        DeclareLaunchArgument('arm_planning_config', default_value=''),
        DeclareLaunchArgument('grasp_fixture', default_value='false'),
        DeclareLaunchArgument("effort_controller_config", default_value=""),
        DeclareLaunchArgument("physics_timestep", default_value="0.0"),
        DeclareLaunchArgument(
            "max_catch_up_ticks", default_value="8",
            description="Extra physics ticks a loop iteration may replay when "
                        "it overran its wall-clock budget. Keeps simulated "
                        "time at real time instead of slow motion; 0 "
                        "disables catch-up."),
        DeclareLaunchArgument("effort_joint_armature", default_value="0.0"),
        DeclareLaunchArgument(
            "height_scan", default_value="",
            description="Height-scan spec (JSON) of a terrain-observing legged policy"),
        DeclareLaunchArgument(
            "joint_pd_config", default_value="",
            description="JSON in-step joint PD config (robot_lab_mujoco/"
                        "joint_pd.py) for a model-matched legged policy; "
                        "empty keeps the passive/effort plant."),
        DeclareLaunchArgument(
            "pd_joint_armature", default_value="0.01",
            description="Joint armature added for in-step PD joints that "
                        "have none in the model."),
        DeclareLaunchArgument(
            "world_midphase", default_value="auto",
            description="Static-flex collision midphase: 'auto' disables it "
                        "above the measured element crossover, 'on'/'off' "
                        "force it."),
        DeclareLaunchArgument(
            "world_flex_culling", default_value="true",
            description="Collide static world flexes only near moving geoms (same contacts, cheaper step)."),
        DeclareLaunchArgument('flex_headroom', default_value='false', choices=['true', 'false'],
                              description='Allow 1.05x wall-clock pacing on the private static flex engine'),
        DeclareLaunchArgument('static_flex_engine', default_value='false', choices=['true', 'false'],
                              description='Use a locally compared private engine for this static world'),
        DeclareLaunchArgument("profile_period_s", default_value="0.0",
                              description="> 0: log the physics thread's time per phase every this many seconds."),
        DeclareLaunchArgument("sensor_thread", default_value="true",
                              description="Scan and camera from state snapshots on their own thread."),
        DeclareLaunchArgument("perturbation_force_n", default_value="0.0"),
        DeclareLaunchArgument("perturbation_start_s", default_value="0.0"),
        DeclareLaunchArgument("perturbation_duration_s", default_value="0.0"),
        DeclareLaunchArgument("perturbation_axis", default_value="1"),
        DeclareLaunchArgument("initial_joint_positions", default_value=""),
        DeclareLaunchArgument("gait_contact_config", default_value=""),
        DeclareLaunchArgument("track_config", default_value=""),
        DeclareLaunchArgument("amphibious_config", default_value=""),
        DeclareLaunchArgument('gait_probe_config',default_value=''),
        DeclareLaunchArgument("gait_floor_reference", default_value=""),
        DeclareLaunchArgument("robot_package", default_value="robot_lab_robots"),
        DeclareLaunchArgument("robot_xacro", default_value=""),
        DeclareLaunchArgument("robot_name", default_value="bumperbot"),
        DeclareLaunchArgument("spawn_x", default_value="0.0"),
        DeclareLaunchArgument("spawn_y", default_value="0.0"),
        DeclareLaunchArgument("spawn_z", default_value="0.0"),
        DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
        DeclareLaunchArgument(
            "spawn_pitch", default_value="0.0",
            description="Spawn pitch (rad) about body y. Nonzero places a "
                        "fallen pose for get-up tests."),
        DeclareLaunchArgument(
            "spawn_roll", default_value="0.0",
            description="Spawn roll (rad) about body x. Nonzero places a "
                        "fallen pose for get-up tests."),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument('actor_collisions', default_value='false',
                              description='Scripted world actors push the robot (they are always seen by sensors).'),
        DeclareLaunchArgument('sensor_faults', default_value='',description='Seeded live sensor-fault scenario YAML'),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument(
            "hold_position", default_value="false",
            description="Display-mode joint hold: 'auto' holds only map-free "
                        "display, 'true' always holds joints at spawn, "
                        "'false' runs full physics.",
        ),
        OpaqueFunction(function=_build_mujoco_actions),
    ])
