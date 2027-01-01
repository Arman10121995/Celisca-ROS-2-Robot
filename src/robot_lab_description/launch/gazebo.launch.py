import hashlib
import json
import os
import re
import subprocess
import tempfile
import xml.etree.ElementTree as ET
import yaml
from os import pathsep
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# Fortress loads these when a world declares no systems of its own; adding
# any plugin to such a world would drop them.
_DEFAULT_SYSTEMS = (
    ('ignition-gazebo-physics-system', 'ignition::gazebo::systems::Physics'),
    ('ignition-gazebo-user-commands-system', 'ignition::gazebo::systems::UserCommands'),
    ('ignition-gazebo-scene-broadcaster-system', 'ignition::gazebo::systems::SceneBroadcaster'),
)
_CONTACT_SYSTEM = ('ignition-gazebo-contact-system', 'ignition::gazebo::systems::Contact')


def world_with_contact_system(path):
    """The world file, or a copy of it with the Contact system added.

    Contact sensors of a robot spawned into a running world (bumpers) only
    publish when the *world* loads the Contact system; a model-level Contact
    system never sees them (measured with oomwoo, 2026-11-10).  The copy keeps
    the default systems of a world that declares none, and makes relative
    <uri>s absolute so it can live in a temporary folder."""
    try:
        text = Path(path).read_text(encoding='utf-8')
    except OSError:
        return path
    if 'contact-system' in text or 'systems::Contact' in text:
        return path
    opening = re.search(r'<world\b[^>]*>', text)
    if not opening:
        return path
    # Only world-level plugins replace the defaults: a model's own plugin
    # (a Label system, say) must not leave the world without Physics.
    world_level = re.sub(r'<(model|actor|include)\b.*?</\1>', '', text, flags=re.S)
    systems = ([] if '<plugin' in world_level else list(_DEFAULT_SYSTEMS)) + [_CONTACT_SYSTEM]
    plugins = ''.join('\n    <plugin filename="%s" name="%s"/>' % item for item in systems)
    base = os.path.dirname(os.path.abspath(path))
    # Relative <uri>s and actor skin/animation <filename>s (an imported city's vehicle mesh was
    # "not found" from the temporary copy, 2026-11-13).
    text = re.sub(r'<(uri|filename)>(?!\w+://)(?!/)([^<]+)</\1>',
                  lambda m: '<%s>%s</%s>' % (m.group(1), os.path.join(base, m.group(2).strip()), m.group(1)), text)
    text = text[:opening.end()] + plugins + text[opening.end():]
    digest = hashlib.sha256(text.encode('utf-8')).hexdigest()[:12]
    out = os.path.join(tempfile.gettempdir(), 'robot_lab_world_%s_%s' % (digest, os.path.basename(path)))
    if not os.path.exists(out):
        Path(out).write_text(text, encoding='utf-8')
    return out


def world_with_seed(path, seed):
    """A copy of the world that seeds Gazebo's random generator (sensor noise) at load (R7)."""
    if isinstance(seed,bool) or (not isinstance(seed,str) and seed!=int(seed)):
        raise ValueError('sim_seed must be an integer in [0, 2^32)')
    seed=int(seed)
    if not 0<=seed<2**32:raise ValueError('sim_seed must be in [0, 2^32)')
    from ament_index_python.packages import get_package_prefix
    library = os.path.join(get_package_prefix('robot_lab_maps'), 'lib', 'librobot_lab_simulation_seed.so')
    if not os.path.isfile(library):
        raise RuntimeError('Build robot_lab_maps with the ignition-gazebo6 SDK for the simulation seed system')
    root=ET.parse(path).getroot()
    world=root.find('world')
    if world is None:
        raise ValueError('No <world> in ' + str(path))
    for existing in list(world.findall('plugin')):
        if existing.get('name')=='robot_lab::SimulationSeed':world.remove(existing)
    # A world that declares no systems gets the defaults; one more plugin must not remove them.
    if not world.findall('plugin'):
        for filename,name in _DEFAULT_SYSTEMS:ET.SubElement(world,'plugin',filename=filename,name=name)
    # Configure before sensor systems create their random noise/bias state.
    plugin=ET.Element('plugin',filename=library,name='robot_lab::SimulationSeed')
    world.insert(0,plugin)
    ET.SubElement(plugin,'seed').text=str(seed)
    base = os.path.dirname(os.path.abspath(path))
    for element in [*root.iter('uri'),*root.iter('filename')]:
        value=(element.text or '').strip()
        if value and not value.startswith('/') and not re.match(r'^[A-Za-z][A-Za-z0-9+.-]*:',value):
            element.text=os.path.join(base,value)
    text=ET.tostring(root,encoding='unicode')
    out = os.path.join(tempfile.gettempdir(), 'robot_lab_world_seed%d_%s_%s' % (
        int(seed), hashlib.sha256(text.encode('utf-8')).hexdigest()[:12], os.path.basename(path)))
    if not os.path.exists(out):
        descriptor,temporary=tempfile.mkstemp(prefix='robot_lab_seed_',suffix='.sdf',dir=os.path.dirname(out))
        try:
            with os.fdopen(descriptor,'w',encoding='utf-8') as stream:stream.write(text)
            os.replace(temporary,out)
        finally:
            if os.path.exists(temporary):os.unlink(temporary)
    return out


def world_with_force_pulse(path, model, force_n, start_s, duration_s, axis):
    """A copy of the world that pushes the model's base link once, along a world axis (R5.2 fall tests)."""
    from ament_index_python.packages import get_package_prefix
    library = os.path.join(get_package_prefix('robot_lab_maps'), 'lib', 'librobot_lab_force_pulse.so')
    if not os.path.isfile(library):
        raise RuntimeError('Build robot_lab_maps with the ignition-gazebo6 SDK for the force pulse system')
    if int(axis) not in (0, 1, 2):
        raise ValueError('perturbation_axis must be 0, 1 or 2')
    root = ET.parse(path).getroot()
    world = root.find('world')
    if world is None:
        raise ValueError('No <world> in ' + str(path))
    if not world.findall('plugin'):
        for filename, plugin_name in _DEFAULT_SYSTEMS:
            ET.SubElement(world, 'plugin', filename=filename, name=plugin_name)
    plugin = ET.SubElement(world, 'plugin', filename=library, name='robot_lab::ForcePulse')
    ET.SubElement(plugin, 'model').text = str(model)
    ET.SubElement(plugin, 'force').text = ' '.join('%g' % (float(force_n) if i == int(axis) else 0.) for i in range(3))
    ET.SubElement(plugin, 'start').text = '%g' % float(start_s)
    ET.SubElement(plugin, 'duration').text = '%g' % float(duration_s)
    base = os.path.dirname(os.path.abspath(path))
    for element in [*root.iter('uri'), *root.iter('filename')]:
        value = (element.text or '').strip()
        if value and not value.startswith('/') and not re.match(r'^[A-Za-z][A-Za-z0-9+.-]*:', value):
            element.text = os.path.join(base, value)
    text = ET.tostring(root, encoding='unicode')
    out = os.path.join(tempfile.gettempdir(), 'robot_lab_world_push_%s_%s' % (
        hashlib.sha256(text.encode('utf-8')).hexdigest()[:12], os.path.basename(path)))
    if not os.path.exists(out):
        Path(out).write_text(text, encoding='utf-8')
    return out


def world_with_actor_colliders(path):
    """A copy of the world where every scripted actor has a moving collision body (R6.2).

    Fortress actors are visual only. Each SDF actor with a waypoint script
    gets "<actor>__collider" (no visual, gravity off) that robot_lab::ActorColliders
    moves along the actor's scripted pose every step. Returns (path, colliders).
    """
    from ament_index_python.packages import get_package_prefix
    library = os.path.join(get_package_prefix('robot_lab_maps'), 'lib', 'librobot_lab_actor_colliders.so')
    if not os.path.isfile(library):
        raise RuntimeError('Build robot_lab_maps with the ignition-gazebo6 SDK for the actor collider system')
    root = ET.parse(path).getroot()
    world = root.find('world')
    if world is None:
        raise ValueError('No <world> in ' + str(path))
    added = []
    for actor in world.findall('actor'):
        if actor.find('script/trajectory/waypoint') is None:
            continue    # Classic <animation><script><control> actors do not move in Fortress either
        name = actor.get('name')
        if world.find("model[@name='%s__collider']" % name) is not None:
            continue
        # Shared with the other backends' moving actor bodies (robot_lab_utils.actor_motion).
        from robot_lab_utils.actor_motion import COLLIDERS, actor_kind, collider_geometry_sdf
        kind = actor_kind(actor)
        z, _, mass = COLLIDERS[kind]
        geometry = collider_geometry_sdf(kind)
        pose = (actor.findtext('pose') or '0 0 0 0 0 0').split()
        model = ET.fromstring(
            '<model name="%s__collider"><pose>%s %s %g 0 0 0</pose><link name="link"><gravity>false</gravity>'
            '<inertial><mass>%g</mass><inertia><ixx>%g</ixx><iyy>%g</iyy><izz>%g</izz></inertia></inertial>'
            '<collision name="collision"><geometry>%s</geometry></collision></link></model>'
            % (name, pose[0], pose[1], z, mass, mass, mass, mass, geometry))
        world.append(model)
        added.append(name)
    if not added:
        return str(path), []
    if not world.findall('plugin'):
        for filename, plugin_name in _DEFAULT_SYSTEMS:
            ET.SubElement(world, 'plugin', filename=filename, name=plugin_name)
    ET.SubElement(world, 'plugin', filename=library, name='robot_lab::ActorColliders')
    base = os.path.dirname(os.path.abspath(path))
    for element in [*root.iter('uri'), *root.iter('filename')]:
        value = (element.text or '').strip()
        if value and not value.startswith('/') and not re.match(r'^[A-Za-z][A-Za-z0-9+.-]*:', value):
            element.text = os.path.join(base, value)
    text = ET.tostring(root, encoding='unicode')
    out = os.path.join(tempfile.gettempdir(), 'robot_lab_world_actors_%s_%s' % (
        hashlib.sha256(text.encode('utf-8')).hexdigest()[:12], os.path.basename(path)))
    if not os.path.exists(out):
        Path(out).write_text(text, encoding='utf-8')
    return out, added


def generate_launch_description():
    robot_lab_description = get_package_share_directory("robot_lab_description")

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Use simulation (Gazebo) clock if true"
    )

    # Re-adding model_arg declaration without a default value
    model_arg = DeclareLaunchArgument(
        name="model",
        default_value="",
        description="Absolute path to robot urdf file. Empty with "
                    "spawn_robot:=false shows the world on its own."
    )

    scan_topic_arg = DeclareLaunchArgument(
        name="scan_topic", default_value="/scan",
        description="ROS topic of the robot's planar scan (/scan_raw when terrain_localization filters it)."
    )

    spawn_robot_arg = DeclareLaunchArgument(
        name="spawn_robot", default_value="true",
        description="Spawn a robot into the world. 'false' runs the world "
                    "alone (map-only display)."
    )

    world_package_arg = DeclareLaunchArgument(
        name="world_package", default_value="maps",
        description="Package containing the world file (used if world_path not provided)"
    )

    world_name_arg = DeclareLaunchArgument(name="world_name", default_value="empty")
    sim_seed_arg = DeclareLaunchArgument(
        name="sim_seed", default_value="",
        description="Seed Gazebo's random generator (sensor noise) at world load; empty keeps Gazebo's own")
    actor_collisions_arg = DeclareLaunchArgument(
        name="actor_collisions", default_value="false",
        description="Give every scripted actor a moving collision body (robot_lab::ActorColliders)")
    sensor_faults_arg = DeclareLaunchArgument(
        name="sensor_faults", default_value="",
        description="Scenario YAML for robot_lab_utils.sensor_fault_relay (seeded faults on live sensor topics)")
    world_path_arg = DeclareLaunchArgument(
        name="world_path", default_value="",
        description="Explicit full path to the world .world file. If set, overrides world_package+world_name."
    )

    spawn_x_arg = DeclareLaunchArgument(name="spawn_x", default_value="0.0")
    spawn_y_arg = DeclareLaunchArgument(name="spawn_y", default_value="0.0")
    spawn_z_arg = DeclareLaunchArgument(name="spawn_z", default_value="0.0")
    spawn_yaw_arg = DeclareLaunchArgument(name="spawn_yaw", default_value="0.0")
    spawn_pitch_arg = DeclareLaunchArgument(name="spawn_pitch", default_value="0.0")
    spawn_roll_arg = DeclareLaunchArgument(name="spawn_roll", default_value="0.0")
    perturbation_args = [
        DeclareLaunchArgument("perturbation_force_n", default_value="0.0",
                              description="Force pulse on the robot's base link in newtons; 0.0 disables it."),
        DeclareLaunchArgument("perturbation_start_s", default_value="0.0"),
        DeclareLaunchArgument("perturbation_duration_s", default_value="0.0"),
        DeclareLaunchArgument("perturbation_axis", default_value="1", description="World axis: 0=x, 1=y, 2=z."),
    ]
    robot_name_arg = DeclareLaunchArgument(
        name="robot_name", default_value="bumperbot",
        description="Name to use for the spawned Gazebo model and for sensor bridge prefixes"
    )

    robot_package_arg = DeclareLaunchArgument(
        name="robot_package", default_value="robots",
        description="Package name of the robot description (used to populate GZ resource path for meshes)"
    )

    gui_arg = DeclareLaunchArgument(
        name="gui",
        default_value="true",
        description="Show the Gazebo GUI. 'false' runs headless (server only).",
    )

    unpause_when_active_arg = DeclareLaunchArgument(
        name="unpause_when_active",
        default_value="",
        description=(
            "With paused:=true: a ros2_control controller name; the world is "
            "unpaused as soon as it is configured, so its activation happens "
            "on the first physics step (gazebo_unpause_when_ready.py)."),
    )

    paused_arg = DeclareLaunchArgument(
        name="paused",
        default_value="false",
        description=(
            "Start the simulation paused (world does not step until "
            "unpaused via /world/<name>/control). Useful when controllers "
            "must be active before the robot physics starts (e.g. the R5.3 "
            "Berkeley Humanoid Lite spawn-fall race)."
        ),
    )

    display_plugins_arg = DeclareLaunchArgument(
        name="display_plugins",
        default_value="false",
        description=(
            "Display runs: give a robot without <ros2_control> Gazebo's "
            "JointStatePublisher system and bridge it to /joint_states, so "
            "RViz places its links from the simulated joints."
        ),
    )
    display_hold_arg = DeclareLaunchArgument(
        name="display_hold",
        default_value="false",
        description=(
            "With display_plugins: hold every movable joint at its rest "
            "angle with a joint velocity servo, so legged and humanoid robots "
            "stand instead of collapsing (as in the other backends)."
        ),
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    world_package = LaunchConfiguration("world_package")
    world_path_lc = LaunchConfiguration("world_path")
    world_name = LaunchConfiguration("world_name")

    def resolve_world_path(context):
        explicit = world_path_lc.perform(context)
        if explicit:
            return explicit
        pkg = world_package.perform(context)
        name = world_name.perform(context)
        try:
            pkg_share = get_package_share_directory(pkg)
        except Exception:
            pkg_share = robot_lab_description
        if pkg in ("maps", "robot_lab_maps"):
            # Consolidated: maps/maps/<name>/worlds/<name>.world
            return os.path.join(pkg_share, "maps", name, "worlds", f"{name}.world")
        else:
            return os.path.join(pkg_share, "worlds", f"{name}.world")

    # For substitutions that need the string early we keep a base; gazebo include will use resolved via Opaque or expression fallback.
    # We will override gz_args construction for world via Opaque where needed.
    world_path = PythonExpression([
        "'", LaunchConfiguration("world_path"), "' if '", LaunchConfiguration("world_path"), "' else '",
        PathJoinSubstitution([
            robot_lab_description,
            "worlds",
            PythonExpression(expression=["'", LaunchConfiguration("world_name"), "'", " + '.world'"])
        ]),
        "'"
    ])

    # GZ_SIM_RESOURCE_PATH is now set inside make_gazebo (only when actually starting simulation)
    # to avoid hard failure when the package is not present for non-sim modes.

    ros_distro = os.environ["ROS_DISTRO"]
    is_ignition = "True" if ros_distro == "humble" else "False"

    robot_description = ParameterValue(
        Command([
            "xacro ",
            LaunchConfiguration("model"),
            " is_ignition:=",
            is_ignition,
            # Descriptions that publish truth under the spawned model name
            # read it (descriptions without the argument ignore it).
            " model_name:=",
            LaunchConfiguration("robot_name"),
        ]),
        value_type=str
    )

    spawn_robot = LaunchConfiguration("spawn_robot")

    def _truthy(name, context):
        return LaunchConfiguration(name).perform(context).strip().lower() in (
            "true", "1", "yes", "on")

    def make_robot_state_publisher(context):
        """robot_state_publisher, plus the display joint-state bridge.

        The spawned model is read from robot_description, so display
        plugins added here reach Gazebo as well as robot_state_publisher.
        """
        if not _truthy("spawn_robot", context):
            return []
        from robot_lab_utils.robot_description import load_description
        urdf = load_description(LaunchConfiguration("model").perform(context),
                                "is_ignition:=" + is_ignition,
                                # Truth under the spawned name (see robot_description above).
                                "model_name:=" + LaunchConfiguration("robot_name").perform(context))
        faults = LaunchConfiguration("sensor_faults").perform(context).strip()
        if faults:
            # R6.2/V9: a relayed controller topic (the diff-drive odometry) is
            # published inside Gazebo by ros2_control, not by the bridge.
            from robot_lab_utils.sensor_fault_relay import (
                controller_remappings, remap_ros2_control, ros2_control_controllers, scenario_remappings)
            moved = controller_remappings(scenario_remappings(faults), ros2_control_controllers(urdf))
            if moved:
                urdf = remap_ros2_control(urdf, moved)
        # Navigation runs without the display plugins, so this comes before that return.
        from robot_lab_utils.gazebo_display import wheel_slip
        urdf = wheel_slip(urdf, **json.loads(LaunchConfiguration("wheel_slip").perform(context) or '{"joints": [], "slip": 0}'))
        if not _truthy("display_plugins", context):
            return [Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": ParameterValue(urdf, value_type=str),
                             "use_sim_time": use_sim_time}])]
        from robot_lab_utils.gazebo_display import (
            add_display_plugins, balance_inertias, box_collisions, has_ros2_control, joint_state_topic)
        from robot_lab_utils.urdf_extent import package_resolver
        urdf = box_collisions(
            urdf, [link for link in LaunchConfiguration("box_collisions").perform(context).split(",") if link],
            package_resolver(get_package_share_directory, os.path.dirname(LaunchConfiguration("model").perform(context))))
        urdf, balanced = balance_inertias(urdf)
        groups = json.loads(LaunchConfiguration("coupled_joints").perform(context) or "{}")
        coupled_library = ""
        if groups:
            from ament_index_python.packages import get_package_prefix
            coupled_library = os.path.join(get_package_prefix("robot_lab_maps"), "lib", "librobot_lab_coupled_joints.so")
            if not os.path.isfile(coupled_library):
                raise RuntimeError("Build robot_lab_maps with the ignition-gazebo6 SDK for the coupled joints system")
        actions = [LogInfo(msg="Gazebo needs a valid inertia: added %.3g kg m^2 about each axis of %s" % (added, link))
                   for link, added in balanced.items()]
        actions += [Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{
                "robot_description": add_display_plugins(
                    urdf, hold=_truthy("display_hold", context),
                    model_name=LaunchConfiguration("robot_name").perform(context),
                    groups=groups, coupled_library=coupled_library),
                "use_sim_time": use_sim_time}])]
        if not has_ros2_control(urdf):
            topic = joint_state_topic(
                get_sdf_world_name(resolve_world_file(context),
                                   LaunchConfiguration("world_name").perform(context)),
                LaunchConfiguration("robot_name").perform(context))
            actions.append(Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="joint_state_bridge",
                arguments=[topic + "@sensor_msgs/msg/JointState[ignition.msgs.Model"],
                remappings=[(topic, "/joint_states")],
                parameters=[{"use_sim_time": use_sim_time}]))
        return actions

    robot_state_publisher_node = OpaqueFunction(function=make_robot_state_publisher)

    def get_sdf_world_name(world_file_path, fallback):
        try:
            root = ET.parse(world_file_path).getroot()
            world = root.find("world")
            if world is not None:
                return world.attrib.get("name", fallback)
        except (ET.ParseError, OSError):
            pass
        return fallback

    def create_gz_ros2_bridge(context):
        world_name = LaunchConfiguration("world_name").perform(context)
        world_pkg = LaunchConfiguration("world_package").perform(context)
        rname = LaunchConfiguration("robot_name").perform(context)
        explicit_world = ""
        try:
            explicit_world = LaunchConfiguration("world_path").perform(context)
        except Exception:
            pass
        # Resolve world file for parsing gz world name (used in bridge topics)
        world_file_path = None
        if explicit_world and os.path.exists(explicit_world):
            world_file_path = explicit_world
        else:
            try:
                wp_share = get_package_share_directory(world_pkg)
                if world_pkg == "maps":
                    candidate = os.path.join(wp_share, "maps", world_name, "worlds", f"{world_name}.world")
                else:
                    candidate = os.path.join(wp_share, "worlds", f"{world_name}.world")
                if os.path.exists(candidate):
                    world_file_path = candidate
            except Exception:
                pass
            if not world_file_path:
                world_file_path = os.path.join(robot_lab_description, "worlds", f"{world_name}.world")
        gz_world_name = get_sdf_world_name(world_file_path, world_name)
        oakd_gz_prefix = (
            f"/world/{gz_world_name}/model/{rname}/link/"
            "oakd_rgb_camera_frame/sensor/rgbd_camera"
        )
        workcell = LaunchConfiguration('workcell_rgbd_pose').perform(context)
        if workcell:
            oakd_gz_prefix = '/robot_lab/workcell'
        safe_world_name = "".join(
            char if char.isalnum() or char in ("-", "_") else "_"
            for char in world_name
        )
        bridge_config_path = os.path.join(
            tempfile.gettempdir(),
            # One file per launch: a shared per-world name let concurrent
            # sessions on the same world overwrite each other's bridge.
            f"bumperbot_ros_gz_bridge_{safe_world_name}_{rname}_{os.getpid()}.yaml"
        )
        # terrain_localization takes the raw scan and republishes /scan (V4, 2026-12-18).
        scan_topic = LaunchConfiguration("scan_topic").perform(context).strip() or "/scan"
        bridge_config = f"""\
            - ros_topic_name: "/odom/ground_truth"
              gz_topic_name: "/model/{rname}/odometry_truth"
              ros_type_name: "nav_msgs/msg/Odometry"
              gz_type_name: "gz.msgs.Odometry"
              direction: "GZ_TO_ROS"
            - ros_topic_name: "/clock"
              gz_topic_name: "/clock"
              ros_type_name: "rosgraph_msgs/msg/Clock"
              gz_type_name: "gz.msgs.Clock"
              direction: "GZ_TO_ROS"
            - ros_topic_name: "/imu/out"
              gz_topic_name: "/imu"
              ros_type_name: "sensor_msgs/msg/Imu"
              gz_type_name: "gz.msgs.IMU"
              direction: "GZ_TO_ROS"
            - ros_topic_name: "{scan_topic}"
              gz_topic_name: "/scan"
              ros_type_name: "sensor_msgs/msg/LaserScan"
              gz_type_name: "gz.msgs.LaserScan"
              direction: "GZ_TO_ROS"
            # MOLAR's reverse scanner (2026-12-09); idle for robots without it.
            - ros_topic_name: "/scan_rear"
              gz_topic_name: "/scan_rear"
              ros_type_name: "sensor_msgs/msg/LaserScan"
              gz_type_name: "gz.msgs.LaserScan"
              direction: "GZ_TO_ROS"
            # Robot-vacuum bumper and cliff sensors (oomwoo); idle for robots
            # without them.
            - ros_topic_name: "/bumper"
              gz_topic_name: "/world/{gz_world_name}/model/{rname}/link/bumper_link/sensor/bumper/contact"
              ros_type_name: "ros_gz_interfaces/msg/Contacts"
              gz_type_name: "gz.msgs.Contacts"
              direction: "GZ_TO_ROS"
            - ros_topic_name: "/cliff/front_left"
              gz_topic_name: "/cliff/front_left"
              ros_type_name: "sensor_msgs/msg/LaserScan"
              gz_type_name: "gz.msgs.LaserScan"
              direction: "GZ_TO_ROS"
            - ros_topic_name: "/cliff/front_right"
              gz_topic_name: "/cliff/front_right"
              ros_type_name: "sensor_msgs/msg/LaserScan"
              gz_type_name: "gz.msgs.LaserScan"
              direction: "GZ_TO_ROS"
            # Robot-vacuum front camera (oomwoo): RGB-D plus pixel-aligned
            # semantic labels for floor-object recognition.
            - ros_topic_name: "/vacuum/camera/image"
              gz_topic_name: "/vacuum_camera/image"
              ros_type_name: "sensor_msgs/msg/Image"
              gz_type_name: "gz.msgs.Image"
              direction: "GZ_TO_ROS"
            - ros_topic_name: "/vacuum/camera/depth"
              gz_topic_name: "/vacuum_camera/depth_image"
              ros_type_name: "sensor_msgs/msg/Image"
              gz_type_name: "gz.msgs.Image"
              direction: "GZ_TO_ROS"
            - ros_topic_name: "/vacuum/camera/camera_info"
              gz_topic_name: "/vacuum_camera/camera_info"
              ros_type_name: "sensor_msgs/msg/CameraInfo"
              gz_type_name: "gz.msgs.CameraInfo"
              direction: "GZ_TO_ROS"
            - ros_topic_name: "/vacuum/camera/labels"
              gz_topic_name: "/vacuum_labels/labels_map"
              ros_type_name: "sensor_msgs/msg/Image"
              gz_type_name: "gz.msgs.Image"
              direction: "GZ_TO_ROS"
            - ros_topic_name: "/oakd/rgb/image_raw"
              gz_topic_name: "{oakd_gz_prefix}/image"
              ros_type_name: "sensor_msgs/msg/Image"
              gz_type_name: "gz.msgs.Image"
              direction: "GZ_TO_ROS"
            - ros_topic_name: "/oakd/rgb/camera_info"
              gz_topic_name: "{oakd_gz_prefix}/camera_info"
              ros_type_name: "sensor_msgs/msg/CameraInfo"
              gz_type_name: "gz.msgs.CameraInfo"
              direction: "GZ_TO_ROS"
            - ros_topic_name: "/oakd/depth/image_raw"
              gz_topic_name: "{oakd_gz_prefix}/depth_image"
              ros_type_name: "sensor_msgs/msg/Image"
              gz_type_name: "gz.msgs.Image"
              direction: "GZ_TO_ROS"
            - ros_topic_name: "/oakd/points_gz"
              gz_topic_name: "{oakd_gz_prefix}/points"
              ros_type_name: "sensor_msgs/msg/PointCloud2"
              gz_type_name: "gz.msgs.PointCloudPacked"
              direction: "GZ_TO_ROS"
            """

        entries = yaml.safe_load(bridge_config)
        if _truthy('spawn_robot', context):
            from robot_lab_utils.robot_description import load_description
            from robot_lab_utils.vacuum_sensors import hazard_bridge_entries
            description = load_description(LaunchConfiguration('model').perform(context),
                'is_ignition:=' + is_ignition, 'model_name:=' + rname)
            from robot_lab_utils.sensor_config import mounted_rgbd_sensor
            mounted = mounted_rgbd_sensor(description)
            if mounted and not workcell:
                actual_prefix=f'/world/{gz_world_name}/model/{rname}/link/{mounted[0]}/sensor/{mounted[1]}'
                for entry in entries:
                    topic=entry['gz_topic_name']
                    if topic.startswith(oakd_gz_prefix):entry['gz_topic_name']=actual_prefix+topic[len(oakd_gz_prefix):]
            hazards = hazard_bridge_entries(description, gz_world_name, rname)
            overridden = {entry['ros_topic_name'] for entry in hazards}
            entries = [entry for entry in entries if entry['ros_topic_name'] not in overridden] + hazards
            # MOLAR's deck belt (TrackController on telescope_stage2), driven by molar_gazebo_control.
            if 'ignition::gazebo::systems::TrackController' in description and '<link>telescope_stage2</link>' in description:
                entries.append({'ros_topic_name': '/molar/belt_cmd_vel',
                                'gz_topic_name': '/model/%s/link/telescope_stage2/track_cmd_vel' % rname,
                                'ros_type_name': 'std_msgs/msg/Float64', 'gz_type_name': 'gz.msgs.Double',
                                'direction': 'ROS_TO_GZ'})
        relays = []
        faults = LaunchConfiguration('sensor_faults').perform(context).strip()
        if faults:
            # R6.2: the bridge publishes each relayed sensor under the relay's input
            # name; sensor_fault_relay republishes the original topic with seeded faults.
            from pathlib import Path as _Path
            from robot_lab_utils.sensor_fault_relay import validate
            scenario = validate(yaml.safe_load(_Path(faults).read_text()))
            inputs = {relay['output']: relay['input'] for relay in scenario['relays']}
            renamed = set()
            for entry in entries:
                if entry['ros_topic_name'] in inputs:
                    renamed.add(entry['ros_topic_name'])
                    entry['ros_topic_name'] = inputs[entry['ros_topic_name']]
            # Controller topics are moved by the ros2_control remapping
            # (make_robot_state_publisher), not by the bridge.
            from robot_lab_utils.sensor_fault_relay import controller_remappings, ros2_control_controllers
            controlled = {original for original, _ in controller_remappings(
                list(inputs.items()), ros2_control_controllers(description))}
            if renamed | controlled != set(inputs):
                raise ValueError('Sensor-fault outputs are neither bridged sensor topics nor controller topics: %s'
                                 % sorted(set(inputs) - renamed - controlled))
            trace = os.path.join(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'),
                                 'sensor_faults', '%s-%d.jsonl' % (rname, os.getpid()))
            os.makedirs(os.path.dirname(trace), exist_ok=True)
            relays.append(Node(package='robot_lab_utils', executable='sensor_fault_relay.py', name='sensor_fault_relay',
                               arguments=['--scenario', faults, '--trace', trace],
                               parameters=[{'use_sim_time': use_sim_time}], output='screen'))
        with open(bridge_config_path, "w", encoding="utf-8") as bridge_config_file:
            yaml.safe_dump(entries, bridge_config_file)

        from robot_lab_utils.camera_model import OAKD, WORKCELL_RGBD_FRAME
        relays.append(Node(
            package="robot_lab_description",
            executable="gz_pointcloud_to_optical.py",
            name="oakd_pointcloud_converter",
            output="screen",
            condition=IfCondition(spawn_robot),
            parameters=[{
                "input_topic": "/oakd/points_gz",
                "output_topic": "/oakd/points",
                "frame_id": WORKCELL_RGBD_FRAME if workcell else OAKD["optical_frame"],
                "use_sim_time": use_sim_time
            }]
        ))
        return relays + [Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{
                "config_file": bridge_config_path,
                "use_sim_time": use_sim_time
            }]
        )]

    def make_gazebo(context):
        # Determine effective world file path
        expl = ""
        try:
            expl = LaunchConfiguration("world_path").perform(context)
        except Exception:
            pass
        if expl and not os.path.isfile(expl):
            raise RuntimeError("Selected Gazebo world does not exist: " + expl)
        if expl:
            w = expl
        else:
            wname = LaunchConfiguration("world_name").perform(context)
            wpkg = LaunchConfiguration("world_package").perform(context)
            try:
                wshare = get_package_share_directory(wpkg)
                if wpkg in ("maps", "robot_lab_maps"):
                    w = os.path.join(wshare, "maps", wname, "worlds", f"{wname}.world")
                else:
                    w = os.path.join(wshare, "worlds", f"{wname}.world")
            except Exception:
                w = os.path.join(robot_lab_description, "worlds", f"{wname}.world")
            if not os.path.exists(w):
                raise RuntimeError("Selected Gazebo world does not exist: " + w)
        w = world_with_contact_system(w)
        workcell = LaunchConfiguration('workcell_rgbd_pose').perform(context)
        if workcell:
            from robot_lab_utils.gazebo_physics_world import stage_workcell_camera
            w = stage_workcell_camera(w, json.loads(workcell))
        seed = LaunchConfiguration('sim_seed').perform(context).strip()
        if seed:
            w = world_with_seed(w, int(seed))
        if LaunchConfiguration('actor_collisions').perform(context).strip().lower() == 'true':
            w, colliders = world_with_actor_colliders(w)
            print('[gazebo.launch] actor colliders: %s' % (', '.join(colliders) or 'none (no scripted actors)'))

        push = {key: float(LaunchConfiguration('perturbation_' + key).perform(context))
                for key in ('force_n', 'start_s', 'duration_s', 'axis')}
        if push['force_n'] > 0. and push['duration_s'] > 0.:
            w = world_with_force_pulse(w, LaunchConfiguration('robot_name').perform(context), **push)

        # Build GZ_SIM_RESOURCE_PATH (only executed for actual simulation)
        try:
            gazebo_models_share = get_package_share_directory("robot_lab_models")
            model_path = str(Path(gazebo_models_share).parent.resolve())
            model_path += pathsep + os.path.join(gazebo_models_share, "models")
        except Exception:
            # Fallback if gazebo_models package is not present (will likely fail later when gz tries to load models)
            model_path = ""
        # legacy support from robot_lab_description if anything is still there
        model_path += pathsep + os.path.dirname(robot_lab_description)
        model_path += pathsep + os.path.join(robot_lab_description, "models")
        model_path += pathsep + os.path.join(robot_lab_description, "meshes")
        # Include the robot package share dir (parent) so model://<robot_pkg>/... and package:// URIs for meshes resolve in Gazebo
        try:
            rpkg = LaunchConfiguration("robot_package").perform(context)
            if rpkg:
                rshare = get_package_share_directory(rpkg)
                model_path += pathsep + os.path.dirname(rshare)
        except Exception:
            pass
        # Consolidated robots sub packages (add parent dir so package://robot_lab_robots/... resolves)
        try:
            robots_share = get_package_share_directory("robot_lab_robots")
            model_path += pathsep + os.path.dirname(robots_share)
        except Exception:
            pass
        # Consolidated maps package (for world meshes like celisca buildings)
        try:
            maps_share = get_package_share_directory("robot_lab_maps")
            model_path += pathsep + os.path.dirname(maps_share)
            model_path += pathsep + os.path.join(maps_share, "maps")
        except Exception:
            pass

        # Update current process env so nested OpaqueFunctions (ros_gz_sim's gz_sim.launch.py)
        # that read os.environ directly will see the paths for both Ignition and GZ.
        # Also set via launch action below for the spawned processes.
        cur_gz = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
        os.environ["GZ_SIM_RESOURCE_PATH"] = pathsep.join([p for p in (cur_gz, model_path) if p])
        cur_ign = os.environ.get("IGN_GAZEBO_RESOURCE_PATH", "")
        os.environ["IGN_GAZEBO_RESOURCE_PATH"] = pathsep.join([p for p in (cur_ign, model_path) if p])

        # Ensure ros2_control plugins (ign_ros2_control / gz_ros2_control) can be found by Gazebo
        gz_plugin_path = pathsep.join(
            [p for p in ["/opt/ros/humble/lib", os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", ""), os.environ.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", "")] if p]
        )
        # A description with a TrackController (the MOLAR deck belt) needs the
        # private DART plugin; without it the belt is silently inactive.
        engine_args = ''
        engine_env = []
        if _truthy('spawn_robot', context):
            from robot_lab_utils.robot_description import load_description
            description = load_description(LaunchConfiguration('model').perform(context),
                'is_ignition:=' + is_ignition,
                'model_name:=' + LaunchConfiguration("robot_name").perform(context))
            if 'ignition::gazebo::systems::TrackController' in description:
                from robot_lab_utils.gazebo_physics_world import track_physics_engine
                engine = track_physics_engine()
                if engine:
                    engine_args = ' --physics-engine ' + engine['engine']
                    engine_env = [SetEnvironmentVariable('LD_LIBRARY_PATH', pathsep.join(
                        engine['library_paths'] + [os.environ.get('LD_LIBRARY_PATH', '')]))]
                else:
                    print('[robot_lab] TrackController in the description, but the private DART engine is '
                          'not provisioned (python3 scripts/provision_tracked_physics.py): belts/tracks will not move')
        actions = engine_env + [
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.environ["GZ_SIM_RESOURCE_PATH"]),
            SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", os.environ["IGN_GAZEBO_RESOURCE_PATH"]),
            SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", gz_plugin_path),
            SetEnvironmentVariable("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", gz_plugin_path),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([os.path.join(
                    get_package_share_directory("ros_gz_sim"), "launch"), "/gz_sim.launch.py"]),
                launch_arguments={
                    "gz_args": (
                        f"{w} -v 4 "
                        f"{'-s' if LaunchConfiguration('gui').perform(context) == 'false' else ''}"
                        f"{'' if LaunchConfiguration('paused').perform(context) == 'true' else ' -r'}"
                        f"{engine_args}"
                    ),
                    "on_exit_shutdown": "True"
                }.items()
            )
        ]
        gz_world_name = get_sdf_world_name(w, LaunchConfiguration("world_name").perform(context))
        actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            arguments=[f'/world/{gz_world_name}/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
            output='screen'))
        unpause_controller = LaunchConfiguration('unpause_when_active').perform(context).strip()
        if unpause_controller and LaunchConfiguration('paused').perform(context) == 'true':
            actions.append(Node(
                package="robot_lab_description",
                executable="gazebo_unpause_when_ready.py",
                name="gazebo_unpause_when_ready",
                parameters=[{"world_name": gz_world_name, "controller": unpause_controller}],
                output="screen",
            ))
        actions.append(Node(
            package="robot_lab_description",
            executable="gazebo_reset_bridge.py",
            name="gazebo_reset_bridge",
            parameters=[{"world_name": gz_world_name,
                         'use_sim_time': LaunchConfiguration('use_sim_time'),
                         'robot_name': LaunchConfiguration('robot_name'),
                         'spawn_x': LaunchConfiguration('spawn_x'),
                         'spawn_y': LaunchConfiguration('spawn_y'),
                         'spawn_yaw': LaunchConfiguration('spawn_yaw')}],
            output="screen",
        ))
        return actions

    gazebo = OpaqueFunction(function=make_gazebo)

    def resolve_world_file(context):
        """The world file Gazebo loads (explicit path, else package lookup)."""
        wname = LaunchConfiguration("world_name").perform(context)
        wpkg = LaunchConfiguration("world_package").perform(context)
        explicit_world = LaunchConfiguration("world_path").perform(context)
        if explicit_world and os.path.exists(explicit_world):
            return explicit_world
        try:
            wp_share = get_package_share_directory(wpkg)
            if wpkg in ("maps", "robot_lab_maps"):
                candidate = os.path.join(wp_share, "maps", wname, "worlds", f"{wname}.world")
            else:
                candidate = os.path.join(wp_share, "worlds", f"{wname}.world")
            if os.path.exists(candidate):
                return candidate
        except Exception:
            pass
        return os.path.join(robot_lab_description, "worlds", f"{wname}.world")

    def spawn_entity_function(context):
        # Resolve the actual world name from SDF
        wname = LaunchConfiguration("world_name").perform(context)
        wpkg = LaunchConfiguration("world_package").perform(context)
        explicit_world = ""
        try:
            explicit_world = LaunchConfiguration("world_path").perform(context)
        except Exception:
            pass
        world_file_path = None
        if explicit_world and os.path.exists(explicit_world):
            world_file_path = explicit_world
        else:
            try:
                wp_share = get_package_share_directory(wpkg)
                if wpkg in ("maps", "robot_lab_maps"):
                    candidate = os.path.join(wp_share, "maps", wname, "worlds", f"{wname}.world")
                else:
                    candidate = os.path.join(wp_share, "worlds", f"{wname}.world")
                if os.path.exists(candidate):
                    world_file_path = candidate
            except Exception:
                pass
            if not world_file_path:
                world_file_path = os.path.join(robot_lab_description, "worlds", f"{wname}.world")
        
        gz_world_name = get_sdf_world_name(world_file_path, wname)
        rname = LaunchConfiguration("robot_name").perform(context)

        if LaunchConfiguration("spawn_robot").perform(context).lower() \
                not in ("true", "1", "yes", "on"):
            return []

        return [Node(
            package="ros_gz_sim",
            executable="create",
            output="screen",
            arguments=["-world", gz_world_name,
                       "-topic", "robot_description",
                       "-name", rname,
                       "-x", LaunchConfiguration("spawn_x"),
                       "-y", LaunchConfiguration("spawn_y"),
                       "-z", LaunchConfiguration("spawn_z"),
                       "-R", LaunchConfiguration("spawn_roll"),
                       "-P", LaunchConfiguration("spawn_pitch"),
                       "-Y", LaunchConfiguration("spawn_yaw")],
            parameters=[{"use_sim_time": use_sim_time}]
        )]

    gz_spawn_entity = TimerAction(
        period=1.5,
        actions=[OpaqueFunction(function=spawn_entity_function)]
    )

    gz_ros2_bridge = OpaqueFunction(function=create_gz_ros2_bridge)

    return LaunchDescription([
        use_sim_time_arg,
        model_arg, # Re-added model_arg
        spawn_robot_arg,
        scan_topic_arg,
        DeclareLaunchArgument('workcell_rgbd_pose', default_value=''),
        DeclareLaunchArgument('coupled_joints', default_value='',
                              description='JSON of robot_lab_utils.gazebo_display.mechanical_groups'),
        DeclareLaunchArgument('box_collisions', default_value='',
                              description='Comma-separated links that collide as the bounding box of their mesh'),
        DeclareLaunchArgument('wheel_slip', default_value='',
                              description='JSON arguments of robot_lab_utils.gazebo_display.wheel_slip'),
        world_name_arg,
        sensor_faults_arg,
        sim_seed_arg,
        actor_collisions_arg,
        world_package_arg,
        world_path_arg,
        spawn_x_arg,
        spawn_y_arg,
        spawn_z_arg,
        spawn_yaw_arg,
        spawn_pitch_arg,
        spawn_roll_arg,
        *perturbation_args,
        robot_name_arg,
        robot_package_arg,
        gui_arg,
        paused_arg,
        unpause_when_active_arg,
        display_plugins_arg,
        display_hold_arg,
        robot_state_publisher_node,
        gazebo,
        gz_spawn_entity,
        gz_ros2_bridge,
    ])
