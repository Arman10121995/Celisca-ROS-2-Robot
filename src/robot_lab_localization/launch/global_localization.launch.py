import os
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression


# Nav2's suggested values for AMCL's augmented-MCL recovery.
AMCL_RECOVERY_ALPHAS = {"recovery_alpha_slow": 0.001, "recovery_alpha_fast": 0.1}


def amcl_recovery_enabled(value):
    return str(value).strip().lower() in ("true", "1", "yes")


def amcl_overlays(config_dir, robot, world):
    """Apply robot defaults first, then a calibration for this particular room."""
    if not robot or robot in ('.', '..') or os.path.basename(robot) != robot:
        return []
    paths = [os.path.join(config_dir, 'robots', robot + '.yaml')]
    if world and world not in ('.', '..') and os.path.basename(world) == world:
        paths.append(os.path.join(config_dir, 'robots', robot, world + '.yaml'))
    return [path for path in paths if os.path.isfile(path)]


def generate_launch_description():
    map_name = LaunchConfiguration("map_name")
    map_yaml = LaunchConfiguration("map_yaml")
    use_sim_time = LaunchConfiguration("use_sim_time")
    amcl_config = LaunchConfiguration("amcl_config")
    robot_model = LaunchConfiguration("robot_model")
    initial_pose_x = LaunchConfiguration("initial_pose_x")
    initial_pose_y = LaunchConfiguration("initial_pose_y")
    initial_pose_yaw = LaunchConfiguration("initial_pose_yaw")
    lifecycle_nodes = ["map_server", "amcl"]

    map_name_arg = DeclareLaunchArgument(
        "map_name",
        default_value="small_house"  # celisca_floor_1, celisca_floor_2, small_house, small_warehouse
    )

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true"
    )

    map_yaml_arg = DeclareLaunchArgument(
        "map_yaml",
        default_value="auto",
        description="Full path to the Nav2 map YAML. 'auto' resolves from map_name."
    )

    amcl_config_arg = DeclareLaunchArgument(
        "amcl_config",
        default_value=os.path.join(
            get_package_share_directory("robot_lab_localization"),
            "config",
            "amcl.yaml"
        ),
        description="Full path to amcl yaml file to load"
    )

    initial_pose_x_arg = DeclareLaunchArgument(
        "initial_pose_x",
        default_value="0.0",
        description="Initial pose x"
    )
    initial_pose_y_arg = DeclareLaunchArgument(
        "initial_pose_y",
        default_value="0.0",
        description="Initial pose y"
    )
    initial_pose_yaw_arg = DeclareLaunchArgument(
        "initial_pose_yaw",
        default_value="0.0",
        description="Initial pose yaw"
    )

    def create_map_server(context):
        name = map_name.perform(context)
        configured_map_yaml = map_yaml.perform(context)
        if configured_map_yaml and configured_map_yaml.lower() != "auto":
            resolved_map_yaml = configured_map_yaml
        else:
            # Consolidated maps package: data lives under share/maps/maps/<name>/maps/map.yaml
            try:
                pkg_share = get_package_share_directory("robot_lab_maps")
                resolved_map_yaml = os.path.join(pkg_share, "maps", name, "maps", "map.yaml")
            except Exception:
                # Legacy fallback (robot_lab_mapping or old layout)
                try:
                    pkg_share = get_package_share_directory("robot_lab_mapping")
                    resolved_map_yaml = os.path.join(pkg_share, "maps", name, "map.yaml")
                except Exception:
                    pkg_share = get_package_share_directory("robot_lab_maps")
                    resolved_map_yaml = os.path.join(pkg_share, "maps", name, "maps", "map.yaml")
        if not os.path.exists(resolved_map_yaml):
            raise RuntimeError(f"Map YAML does not exist: {resolved_map_yaml}")
        use_sim_time_val = use_sim_time.perform(context).lower() in ("true", "1")
        return [
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[
                    {"yaml_filename": resolved_map_yaml},
                    {"use_sim_time": use_sim_time_val}
                ],
            )
        ]
    
    nav2_map_server = OpaqueFunction(function=create_map_server)

    def create_amcl(context):
        amcl_parameters = [
            amcl_config,
            {"use_sim_time": use_sim_time},
            {
                "initial_pose.x": initial_pose_x,
                "initial_pose.y": initial_pose_y,
                "initial_pose.z": 0.0,
                "initial_pose.yaw": initial_pose_yaw,
            },
        ]
        config_dir = os.path.join(get_package_share_directory("robot_lab_localization"), "config")
        amcl_parameters[1:1] = amcl_overlays(config_dir, robot_model.perform(context), map_name.perform(context))
        # The robot's root link, when the caller knows it, wins over the
        # overlay default (robots without an overlay used base_footprint,
        # a frame most of them do not have).
        base_frame = LaunchConfiguration("base_frame").perform(context).strip()
        if base_frame:
            amcl_parameters.append({"base_frame_id": base_frame})
        model = LaunchConfiguration("motion_model").perform(context).strip().lower()
        amcl_parameters.append({"robot_model_type": (
            "nav2_amcl::OmniMotionModel" if model.startswith("omni") else
            "nav2_amcl::DifferentialMotionModel")})
        # Opt-in kidnap recovery: AMCL injects random particles when the
        # short-term scan likelihood falls below the long-term one.  Off by
        # default (Nav2's 0.0); a 0.1 rad/s gyro bias left one V9 run 86 deg
        # off in yaw without it (2026-12-01).
        if amcl_recovery_enabled(LaunchConfiguration("amcl_recovery").perform(context)):
            amcl_parameters.append(AMCL_RECOVERY_ALPHAS)
        # Another localizer owns map -> odom (terrain_localization on generated
        # terrain); AMCL still publishes /amcl_pose for comparison.
        if not amcl_recovery_enabled(LaunchConfiguration("amcl_tf_broadcast").perform(context)):
            amcl_parameters.append({"tf_broadcast": False})
        nodes = [
            Node(
                package="nav2_amcl",
                executable="amcl",
                name="amcl",
                output="screen",
                emulate_tty=True,
                parameters=amcl_parameters,
            )
        ]
        # Opt-in monitor: scan-to-map agreement at AMCL's estimate on
        # /localization/health (V9, 2026-12-01). It reports only, unless
        # localization_relocalize also sends a better-fitting pose to AMCL.
        relocalize = amcl_recovery_enabled(LaunchConfiguration("localization_relocalize").perform(context))
        if relocalize or amcl_recovery_enabled(LaunchConfiguration("localization_health").perform(context)):
            nodes.append(Node(
                package="robot_lab_algorithms", executable="localization_health",
                name="localization_health", output="screen",
                parameters=[{"use_sim_time": use_sim_time,
                             "base_frame": base_frame or "base_footprint",
                             "relocalize": relocalize}]))
        return nodes

    nav2_amcl = OpaqueFunction(function=create_amcl)

    def start_manager(context):
        # The F100 graph can lose the very first change_state response
        # while discovering endpoints. Let the manager create its clients
        # before requesting STARTUP. Other profiles retain ordinary autostart.
        probe = robot_model.perform(context) == 'asset_elephant_myagv_pro_pro630_f100'
        actions = [Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager',
            name='lifecycle_manager_localization', output='screen',
            parameters=[{'node_names': lifecycle_nodes}, {'use_sim_time': use_sim_time},
                        {'autostart': not probe}])]
        if probe:
            actions.append(Node(package='robot_lab_localization', executable='start_localization.py',
                                output='screen'))
        return actions

    return LaunchDescription([
        map_name_arg,
        use_sim_time_arg,
        map_yaml_arg,
        amcl_config_arg,
        DeclareLaunchArgument(
            "robot_model",
            default_value="bumperbot",
            description="Robot id; loads config/robots/<robot_model>.yaml overlay if present",
        ),
        DeclareLaunchArgument(
            "base_frame",
            default_value="",
            description="Robot base frame for AMCL; empty keeps the overlay/default",
        ),
        DeclareLaunchArgument("motion_model", default_value="diff"),
        DeclareLaunchArgument("localization_health", default_value="false",
                              description="Publish scan-to-map agreement at the estimate on /localization/health"),
        DeclareLaunchArgument("localization_relocalize", default_value="false",
                              description="Health monitor: after 1 s below a 0.8 score (then every 2 s), search 1 m and every heading "
                                          "for a clearly better scan fit and send it to AMCL on /initialpose"),
        DeclareLaunchArgument("amcl_tf_broadcast", default_value="true",
                              description="false: AMCL publishes /amcl_pose only and another node owns map -> odom"),
        DeclareLaunchArgument("amcl_recovery", default_value="false",
                              description="Inject random particles when the scan likelihood drops "
                                          "(recovery_alpha_slow/fast 0.001/0.1)"),
        initial_pose_x_arg,
        initial_pose_y_arg,
        initial_pose_yaw_arg,
        nav2_map_server,
        nav2_amcl,
        OpaqueFunction(function=start_manager),
    ])
