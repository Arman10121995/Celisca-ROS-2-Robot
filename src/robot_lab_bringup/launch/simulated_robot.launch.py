import json
import os
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue

try:
    import yaml
except ImportError:
    yaml = None


MODE_ALIASES = {
    "nave": "nav",
}

# How long the localization/mapping/navigation stack waits for the simulator
# before starting anyway (the wait is a gate, not a hard requirement).
SIMULATOR_READY_TIMEOUT = 180

# Maps simulator name → (package_share_key, launch_file_relative_path)
_SIMULATOR_DISPATCH = {
    "gazebo": ("robot_lab_description", "gazebo.launch.py"),
    "isaac": ("robot_lab_isaac", "isaac_simulator.launch.py"),
    "pybullet": ("robot_lab_pybullet", "pybullet_simulator.launch.py"),
    "mujoco": ("robot_lab_mujoco", "mujoco_simulator.launch.py"),
}

_VALID_SIMULATORS = frozenset(_SIMULATOR_DISPATCH)

# Drive keys the simulator launch files declare as arguments of their own.
_DIFF_DRIVE_KEYS = ("left_wheel_joint", "right_wheel_joint",
                    "wheel_radius", "wheel_separation")

# Canonical algorithm categories (identical to the registry taxonomy and to
# the `algorithm_category` of every selectable step in sim_modes.yaml).  Each
# is a launch argument: `<category>:=<algorithm id>`, or `auto` to take the
# mode's declared default, or `none` to run the mode without that stage.
# Stack defaults, used when neither an explicit *_plugin argument nor a
# planner selection pins the nav2 plugin class.
_DEFAULT_GLOBAL_PLANNER_PLUGIN = "nav2_smac_planner/SmacPlanner2D"

# Backends whose in-step PD path runs an rl_sar legged policy, and the modes
# in which the policy walks the robot on /cmd_vel for mapping/navigation
# (localization keeps its own per-backend default, see the policy block).
_LEGGED_POLICY_SIMULATORS = ("mujoco", "isaac", "gazebo", "pybullet")
# Bullet's contacts need shorter steps than the policies were trained with: at
# 200 Hz the Go2 reached half the commanded speed and sank to 0.21 m, at 500 Hz
# three quarters and 0.31 m (2027-01-01).  robots.yaml pybullet_legged_physics_rate
# raises it for one robot.
_PYBULLET_LEGGED_PHYSICS_RATE = 500.0
_LEGGED_WALKING_MODES = ("slam", "nav")
_DEFAULT_LOCAL_PLANNER_PLUGIN = (
    "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
)

ALGORITHM_CATEGORIES = (
    "perception",
    "localization",
    "state_estimation",
    "sensor_fusion",
    "global_planning",
    "local_planning",
    "control",
)

# Sentinel selections for the robot / map slots.  Display mode is allowed to
# run with only a robot (no world) or only a world (no robot), so the GUI can
# visualize either one on its own in any simulator backend.
_NONE_VALUES = ("none", "None", "— None —", "")


def _is_none(value):
    return str(value).strip() in _NONE_VALUES or str(value).strip().lower() == "none"


def _package_file(package_name, relative_path):
    if not relative_path:
        return ""

    path = Path(str(relative_path))
    if path.is_absolute():
        return str(path)

    return os.path.join(get_package_share_directory(package_name), *path.parts)


def _strip_yaml_comment(line):
    quote = None
    escaped = False
    for index, char in enumerate(line):
        if escaped:
            escaped = False
            continue
        if char == "\\":
            escaped = True
            continue
        if char in ("'", '"'):
            if quote == char:
                quote = None
            elif quote is None:
                quote = char
            continue
        if char == "#" and quote is None:
            return line[:index]
    return line


def _split_inline_list(value):
    items = []
    current = []
    quote = None
    escaped = False
    for char in value:
        if escaped:
            current.append(char)
            escaped = False
            continue
        if char == "\\":
            current.append(char)
            escaped = True
            continue
        if char in ("'", '"'):
            current.append(char)
            if quote == char:
                quote = None
            elif quote is None:
                quote = char
            continue
        if char == "," and quote is None:
            items.append("".join(current).strip())
            current = []
            continue
        current.append(char)
    items.append("".join(current).strip())
    return items


def _parse_yaml_scalar(value):
    value = value.strip()
    if not value:
        return {}

    if len(value) >= 2 and value[0] == value[-1] and value[0] in ("'", '"'):
        return value[1:-1]

    if value.startswith("[") and value.endswith("]"):
        content = value[1:-1].strip()
        if not content:
            return []
        return [_parse_yaml_scalar(item) for item in _split_inline_list(content)]

    normalized = value.lower()
    if normalized in ("true", "yes", "on"):
        return True
    if normalized in ("false", "no", "off"):
        return False
    if normalized in ("null", "none", "~"):
        return None
    return value


def _load_simple_yaml(text, path):
    root = {}
    stack = [(-1, root)]

    for line_number, raw_line in enumerate(text.splitlines(), start=1):
        line = _strip_yaml_comment(raw_line).rstrip()
        if not line.strip():
            continue

        if "\t" in line[:len(line) - len(line.lstrip())]:
            raise RuntimeError(f"{path}:{line_number}: tabs are not supported in YAML indentation")

        indent = len(line) - len(line.lstrip(" "))
        stripped = line.strip()
        if stripped.startswith("- "):
            raise RuntimeError(f"{path}:{line_number}: block lists require PyYAML")
        if ":" not in stripped:
            raise RuntimeError(f"{path}:{line_number}: expected 'key: value'")

        key, value = stripped.split(":", 1)
        key = key.strip()
        if len(key) >= 2 and key[0] == key[-1] and key[0] in ("'", '"'):
            key = key[1:-1]
        if not key:
            raise RuntimeError(f"{path}:{line_number}: empty YAML key")

        while stack and indent <= stack[-1][0]:
            stack.pop()
        if not stack:
            raise RuntimeError(f"{path}:{line_number}: invalid YAML indentation")

        parsed_value = _parse_yaml_scalar(value)
        stack[-1][1][key] = parsed_value
        if isinstance(parsed_value, dict) and not value.strip():
            stack.append((indent, parsed_value))

    return root


def _load_yaml(path):
    with open(path, "r", encoding="utf-8") as yaml_file:
        if yaml is not None:
            return yaml.safe_load(yaml_file) or {}
        return _load_simple_yaml(yaml_file.read(), path)



_URDF_TEXT_CACHE = {}


def _xacro_urdf(model_path):
    """Expanded URDF text for *model_path* ('' when xacro fails).

    Cached: the same description is inspected for ros2_control, spawn
    clearance and the RViz fixed frame during one launch.
    """
    import subprocess
    if not model_path:
        return ""
    if model_path not in _URDF_TEXT_CACHE:
        try:
            _URDF_TEXT_CACHE[model_path] = subprocess.run(
                ["xacro", model_path], capture_output=True, text=True,
                check=True, timeout=60).stdout
        except Exception:
            _URDF_TEXT_CACHE[model_path] = ""
    return _URDF_TEXT_CACHE[model_path]


def _description_has_ros2_control(model_path):
    """Whether the robot description (after xacro) has a <ros2_control> block."""
    return "<ros2_control" in _xacro_urdf(model_path)


def _rviz_fixed_frame(model_path):
    """RViz fixed frame for a robot description ('' when unknown).

    The shipped RViz configs use ``base_footprint``, the root link of the
    wheeled robots.  A description rooted at ``base``/``trunk`` (Unitree, the
    Berkeley Humanoid Lite) has no such frame: TF never contains it, so RViz
    reports "Fixed Frame [base_footprint] does not exist" and draws neither
    the model nor its joint states.  Pass the description's own root link to
    RViz in that case.
    """
    urdf = _xacro_urdf(model_path)
    if not urdf:
        return ""
    try:
        root = ET.fromstring(urdf)
    except ET.ParseError:
        return ""
    links = [link.get("name") for link in root.findall("link") if link.get("name")]
    if "base_footprint" in links:
        return "base_footprint"
    children = set()
    for joint in root.findall("joint"):
        child = joint.find("child")
        if child is not None and child.get("link"):
            children.add(child.get("link"))
    roots = [name for name in links if name not in children]
    return roots[0] if roots else ""


def _clear_spawn_height(model_path, spawn_z, ground_z=0.0):
    """Spawn height keeping the robot's rest-pose collision geometry above the ground (z=ground_z)."""
    from robot_lab_utils.urdf_extent import (
        clear_spawn_z, lowest_collision_z, package_resolver)
    try:
        urdf = _xacro_urdf(model_path)
        if not urdf:
            return spawn_z
        lowest = lowest_collision_z(urdf, package_resolver(
            get_package_share_directory, os.path.dirname(model_path)))
    except Exception as exc:
        print("[robot_lab] spawn clearance not computed (%s)" % exc)
        return spawn_z
    return float(ground_z) + clear_spawn_z(float(spawn_z) - float(ground_z), lowest)


def _urdf_root_link(model_path):
    """Root link of the robot description, or '' when it cannot be read."""
    import subprocess
    from robot_lab_utils.sim_frames import urdf_link_frames
    try:
        urdf = subprocess.run(["xacro", model_path], capture_output=True,
                              text=True, check=True, timeout=60).stdout
        return urdf_link_frames(urdf)[1] or ""
    except Exception:
        return ""


def _launch_file(package_share, *path_parts):
    return os.path.join(package_share, "launch", *path_parts)


def _run_id_actions():
    """Give this run an id and start the watcher that stops its leftovers.

    Every process this launch starts carries the run id, and a detached
    watcher stops whatever still carries it once the launch has exited (see
    robot_lab_utils.partition_reaper): Gazebo servers, state publishers, Nav2
    or a PX4 SITL left behind by a killed launch otherwise keep running and
    publishing into the next run's ROS graph.
    """
    from robot_lab_utils.partition_reaper import start_run_reaper
    return [SetEnvironmentVariable("ROBOT_LAB_RUN_ID", start_run_reaper())]


def _launch_value(context, name):
    return LaunchConfiguration(name).perform(context)


def _coupled_joints(robot_config):
    """gazebo.launch.py ``coupled_joints``: the groups one motor drives together, or empty."""
    from robot_lab_utils.gazebo_display import mechanical_groups
    groups = mechanical_groups(robot_config.get("articulation"))
    return json.dumps(groups, sort_keys=True) if groups else ""


def _wheel_slip(robot_config):
    """gazebo.launch.py ``wheel_slip``: the drive wheels and their sideways slip, or empty."""
    slip = robot_config.get("gazebo_wheel_slip")
    if slip is None:
        return ""
    drive = robot_config["drive"]
    return json.dumps({"joints": [*drive["left_wheel_joints"], *drive["right_wheel_joints"]], "slip": slip})


def _is_auto(value):
    return str(value).strip().lower() in ("", "auto")


def _localization_motion_model(drive_type, motion_model):
    """The AMCL odometry model for a drive.

    Skid-steer wheels slide sideways in a turn. The differential model reads
    1 cm of that in one update as a 90 degree turn, a drive and a turn back,
    and scatters its particles; the omnidirectional model has a strafe term.
    Planning still uses the differential limits.
    """
    return "omni" if drive_type == "skid_steer" else motion_model


def _no_spin_in_place(context, robot_config, map_config=None):
    """Whether navigation must treat the robot as unable to turn on the spot.

    robots.yaml ``no_spin_in_place`` lists the backends where the robot's
    default controller cannot, and ``no_spin_policies`` the legged policies
    that cannot on any backend (the Go2's go2_himloco).
    ``forward_arcs_on_terrain`` lists robots that can, but on a generated
    terrain must plan with their whole body: only the forward-arc planner
    checks the footprint, and a goal beside a steep slope fits few headings.
    ``spin_in_place:=true`` overrides it for a controller measured to turn
    in place there (a trained policy, R12); ``false`` forces forward arcs.
    """
    choice = str(_launch_value(context, "spin_in_place") or "auto").strip().lower()
    if choice not in ("auto", "true", "false"):
        raise ValueError("spin_in_place must be auto, true or false, not %r" % choice)
    if choice != "auto":
        return choice == "false"
    policy = os.path.basename(str(_launch_value(context, "legged_policy") or "").rstrip("/"))
    if policy in ((robot_config or {}).get("no_spin_policies") or []):
        return True
    if (robot_config or {}).get("forward_arcs_on_terrain") and ((map_config or {}).get("terrain") or {}).get("manifest"):
        return True
    return _launch_value(context, "simulator") in ((robot_config or {}).get("no_spin_in_place") or [])


def _config_value(context, launch_argument, default):
    value = _launch_value(context, launch_argument)
    if _is_auto(value):
        return default
    return value


def _as_float(value, default=0.0):
    """Coerce a launch substitution/string value to float.

    Node parameters arrive as strings; declaring them as DOUBLE/DOUBLE_ARRAY
    would reject a plain string, so numeric recovery parameters are converted
    here instead of relying on ``declare_parameter`` type inference.
    """
    if value is None:
        return default
    try:
        return float(str(value).strip())
    except (TypeError, ValueError):
        return default


def _as_bool(value, default=False):
    if value is None:
        return default
    if isinstance(value, bool):
        return value

    normalized = str(value).strip().lower()
    if normalized in ("true", "1", "yes", "on"):
        return True
    if normalized in ("false", "0", "no", "off"):
        return False
    return default


def _terrain_localization(context, map_config, mode_config):
    """(manifest, localize) for terrain_localization on a generated terrain, or ('', False) when it is off.

    On a generated terrain a planar scan hits the hills: AMCL and the costmaps
    read those returns as walls, and on open hills there is nothing else to
    match (V4, 2026-12-18).  'auto' localizes on the terrain surface and
    filters the ground returns, in the modes that localize on its map;
    'filter' only filters, and AMCL localizes.
    """
    choice = _launch_value(context, "terrain_localization").strip().lower()
    if choice not in ("auto", "filter", "false"):
        raise ValueError("terrain_localization must be auto, filter or false")
    manifest = str((map_config.get("terrain") or {}).get("manifest") or "")
    if choice == "false" or not manifest or not _section_enabled(mode_config.get("global_localization")):
        return "", False
    return manifest, choice == "auto"


def _section_enabled(section, default=False):
    if isinstance(section, dict):
        return _as_bool(section.get("enabled"), default)
    return _as_bool(section, default)


def _auto_bool(context, launch_argument, default):
    value = _launch_value(context, launch_argument)
    if _is_auto(value):
        return default
    return _as_bool(value, default)


def _resolve_mode_config(mode_configs, requested_mode):
    mode_name = MODE_ALIASES.get(requested_mode, requested_mode)
    modes = mode_configs.get("modes", {})
    if mode_name not in modes:
        valid_modes = sorted(set(modes.keys()) | set(MODE_ALIASES.keys()))
        raise RuntimeError(
            f"Unknown mode '{requested_mode}'. Add it to sim_modes.yaml or use one of: {valid_modes}"
        )
    return mode_name, modes[mode_name]


def _resolve_map_config(map_configs, map_name):
    maps = map_configs.get("maps", {})
    if map_name not in maps:
        raise RuntimeError(
            f"Unknown map '{map_name}'. Add it to sim_maps.yaml or use one of: {sorted(maps.keys())}"
        )
    return maps[map_name]


def _resolve_robot_config(robot_configs, robot_model, explicit_robot_xacro):
    robots = robot_configs.get("robots", {})
    if robot_model in robots:
        return robots[robot_model]

    if not _is_auto(explicit_robot_xacro):
        return {}

    raise RuntimeError(
        f"Unknown robot_model '{robot_model}'. Add it to robots/config/robots.yaml "
        f"or use one of: {sorted(robots.keys())}"
    )


def _validate_robot_for_mode(robot_model, robot_config, mode_name, mode_config,
                             simulator=None):
    if not robot_config:
        return

    supported_modes = robot_config.get("supported_modes", [])
    if supported_modes and mode_name not in supported_modes:
        raise RuntimeError(
            f"Robot '{robot_model}' does not support mode '{mode_name}'. "
            f"Supported modes: {supported_modes}"
        )

    from robot_lab_utils.mode_capability import describe_missing, missing_features
    missing = missing_features(robot_config, mode_name, simulator, mode_config)
    if missing:
        raise RuntimeError(
            f"Robot '{robot_model}' cannot run mode '{mode_name}' in "
            f"{simulator or 'this simulator'}: {describe_missing(missing)}"
        )


def _resolve_asset_override(value, package):
    """Accept absolute/local files and the resolver's package-relative paths."""
    if not value or Path(str(value)).is_absolute():
        return value
    if Path(str(value)).is_file():
        return str(Path(str(value)).resolve())
    return _package_file(package, value)


def _resolve_world_path(gazebo_config):
    world_path = gazebo_config.get("world_path", "")
    if not world_path:
        return ""
    if Path(str(world_path)).is_absolute():
        return str(world_path)
    return _package_file(gazebo_config.get("world_package", "robot_lab_maps"), world_path)


def _resolve_map_yaml(map_name, map_config):
    map_file_config = map_config.get("map", {})
    map_path = map_file_config.get("path", "")
    if not map_path:
        map_path = f"maps/{map_name}/maps/map.yaml"
    if Path(str(map_path)).is_absolute():
        return str(map_path)
    return _package_file(map_file_config.get("package", "robot_lab_maps"), map_path)


def _map_has_2d_map(map_name, map_config, map_yaml):
    map_file_config = map_config.get("map", {})
    configured = map_file_config.get("has_2d_map")
    if configured is not None:
        return _as_bool(configured, False) and os.path.exists(map_yaml)
    return os.path.exists(map_yaml)


def _resolve_rviz_config(mode_config, rviz_override):
    if not _is_auto(rviz_override):
        return rviz_override

    rviz_config = mode_config.get("rviz", {})
    if not _section_enabled(rviz_config, True):
        return ""

    package_name = rviz_config.get("package")
    relative_path = rviz_config.get("path")
    if not package_name or not relative_path:
        return ""
    return _package_file(package_name, relative_path)


def _load_algorithm_dispatch(bringup_share):
    """Load config/algorithm_dispatch.yaml (category -> id -> how to apply)."""
    path = os.path.join(bringup_share, "config", "algorithm_dispatch.yaml")
    if not os.path.isfile(path):
        return {}
    return (_load_yaml(path) or {}).get("algorithms", {}) or {}


def _mode_step_defaults(mode_config):
    """category -> default algorithm id declared by the mode's steps."""
    defaults = {}
    for step in mode_config.get("steps") or []:
        if not isinstance(step, dict):
            continue
        category = step.get("algorithm_category")
        default = step.get("default_algorithm")
        if category in ALGORITHM_CATEGORIES and default:
            defaults.setdefault(category, str(default))
    return defaults


def _mode_step_categories(mode_config):
    """Categories the mode actually runs, in declaration order."""
    categories = []
    for step in mode_config.get("steps") or []:
        if not isinstance(step, dict):
            continue
        category = step.get("algorithm_category")
        if category in ALGORITHM_CATEGORIES and category not in categories:
            categories.append(category)
    return categories


def _resolve_algorithm_selection(context, mode_config, dispatch, robot_config=None, map_config=None):
    """Resolve every algorithm launch argument into a concrete decision.

    Returns ``(selection, plugins, nodes, notes)``:

    * ``selection`` - category -> algorithm id actually in force ('' when the
      stage is switched off or the mode does not run that category);
    * ``plugins``   - category -> nav2 plugin class for stack plugin switches;
    * ``nodes``     - list of ``(category, algorithm id, node spec)`` to start;
    * ``notes``     - human-readable lines describing where each selection
      takes effect, logged so a launch never silently drops a choice.

    Raises RuntimeError when a selection cannot be honoured, rather than
    starting a simulation that quietly ignores it.
    """
    from robot_lab_utils.mode_capability import stack_off_reason
    mode_categories = _mode_step_categories(mode_config)
    defaults = _mode_step_defaults(mode_config)
    # A robot can replace a mode default it cannot use (a car's local
    # planner must not turn it on the spot): robots.yaml default_algorithms.
    for category, algorithm in ((robot_config or {}).get("default_algorithms") or {}).items():
        if category in defaults:
            defaults[category] = str(algorithm)
    # A robot that turns only while moving forward in this backend
    # (no_spin_in_place + forward_arc_radius; navigation motion model
    # forward_arc) plans curvature-limited paths by default.
    if ((robot_config or {}).get("forward_arc_radius") and "global_planning" in defaults
            and _no_spin_in_place(context, robot_config, map_config)):
        defaults["global_planning"] = "hybrid_a_star_planner"
    selection, plugins, nodes, notes = {}, {}, [], []

    # Backwards compatibility: the deprecated single `algorithm:=` argument
    # fills the mode's first selectable category when that category was left
    # on 'auto'.
    legacy = str(_launch_value(context, "algorithm") or "auto").strip()
    legacy_category = mode_categories[0] if mode_categories else None

    for category in ALGORITHM_CATEGORIES:
        requested = str(_launch_value(context, category) or "auto").strip()
        if _is_auto(requested) and category == legacy_category \
                and not _is_auto(legacy) and not _is_none(legacy):
            requested = legacy
            notes.append("legacy algorithm:=%s applied to %s"
                         % (legacy, category))
        if _is_auto(requested):
            requested = defaults.get(category, "none")
        if _is_none(requested):
            selection[category] = ""
            continue
        if category not in mode_categories:
            raise RuntimeError(
                "Algorithm '%s' was selected for category '%s', but the "
                "current mode does not run that category. Mode categories: %s"
                % (requested, category, mode_categories or "(none)")
            )
        rules=(robot_config or {}).get('algorithm_allowlist_by_mode') or {}
        allow=rules.get(_launch_value(context,'mode'),{}) if rules else {}
        if category in allow and requested not in allow[category]:
            raise RuntimeError('Native robot workflow does not implement '+category+'='+requested)
        entry = (dispatch.get(category) or {}).get(requested)
        if entry is None:
            known = sorted((dispatch.get(category) or {}).keys())
            raise RuntimeError(
                "Unknown %s algorithm '%s'. Known: %s"
                % (category, requested, known)
            )
        if entry.get("unavailable"):
            raise RuntimeError(
                "%s algorithm '%s' cannot be launched: %s"
                % (category, requested, entry["unavailable"])
            )
        stack_off = stack_off_reason(entry, mode_config)
        if stack_off:
            raise RuntimeError("%s algorithm '%s' cannot run here: %s" % (category, requested, stack_off))
        required = set(entry.get('required_features') or [])
        missing = required-set((robot_config or {}).get('features') or [])
        drive_types = entry.get('for_drive_types') or []
        allowed_modes = entry.get('for_modes') or []
        requested_mode = _launch_value(context, 'mode') if allowed_modes else ''
        if allowed_modes and MODE_ALIASES.get(requested_mode, requested_mode) not in allowed_modes:
            raise RuntimeError("%s algorithm '%s' requires mode %s" % (category, requested, allowed_modes))
        if missing or (drive_types and (robot_config or {}).get('drive', {}).get('type') not in drive_types):
            raise RuntimeError("%s algorithm '%s' requires %s and drive type %s" %
                (category, requested, sorted(required), drive_types))
        unsuitable = set(entry.get("not_for_features") or []) \
            & set((robot_config or {}).get("features") or [])
        if unsuitable:
            raise RuntimeError(
                "%s algorithm '%s' cannot drive this robot (%s): %s"
                % (category, requested, ", ".join(sorted(unsuitable)),
                   entry.get("not_for_reason", "incompatible motion model")))
        selection[category] = requested
        if entry.get("plugin"):
            plugins[category] = str(entry["plugin"])
            notes.append("%s=%s -> plugin %s"
                         % (category, requested, entry["plugin"]))
        elif entry.get("node"):
            nodes.append((category, requested, entry["node"]))
            notes.append("%s=%s -> node %s/%s"
                         % (category, requested,
                            entry["node"].get("package"),
                            entry["node"].get("executable")))
        elif entry.get("stack"):
            notes.append("%s=%s -> %s stack"
                         % (category, requested, entry["stack"]))
    return selection, plugins, nodes, notes


def _robot_tracking_parameters(robot_model):
    """Footprint radius and speed for the robot_lab FollowPath adapter.

    Read from the robot's navigation overlay (local costmap robot_radius,
    FollowPath desired_linear_vel), so the adapter keeps the same clearance
    and speed as the Nav2 controller it replaces.  Empty when unknown.
    """
    try:
        overlay = os.path.join(get_package_share_directory("robot_lab_navigation"),
                               "config", "robots", "%s.yaml" % robot_model)
        data = _load_yaml(overlay) if os.path.isfile(overlay) else {}
    except Exception:
        return {}
    params = {}
    local = ((data.get("local_costmap") or {}).get("local_costmap") or {}).get("ros__parameters") or {}
    if isinstance(local.get("robot_radius"), (int, float)):
        params["robot_radius"] = float(local["robot_radius"])
    follow = ((data.get("controller_server") or {}).get("ros__parameters") or {}).get("FollowPath") or {}
    if isinstance(follow.get("desired_linear_vel"), (int, float)):
        params["max_linear"] = float(follow["desired_linear_vel"])
    return params


def _algorithm_nodes(nodes, use_sim_time, robot_model="", robot_config=None):
    """Node actions for every selection that runs as its own process."""
    actions = []
    for category, algorithm_id, spec in nodes:
        package = spec.get("package")
        executable = spec.get("executable")
        if not package or not executable:
            continue
        parameters = [{"use_sim_time": _as_bool(use_sim_time, True)}]
        if executable == 'nav2_bicycle':
            configuration = robot_config or {}
            if configuration.get('drive', {}).get('type') != 'ackermann':
                raise RuntimeError('The bicycle controller needs a source Ackermann drive profile.')
            overlay = _load_yaml(str(Path(get_package_share_directory('robot_lab_navigation'))/
                'config'/'robots'/(robot_model+'.yaml')))
            local = overlay['local_costmap']['local_costmap']['ros__parameters']
            footprint = json.loads(local['footprint']) if isinstance(local['footprint'], str) else local['footprint']
            profile = dict(robot=robot_model, drive=configuration['drive'],
                base_frame=local['robot_base_frame'], footprint=footprint)
            parameters.append(dict(source_profile=ParameterValue(json.dumps(profile), value_type=str)))
        if executable == "nav2_local_planner" and robot_model:
            tracking = _robot_tracking_parameters(robot_model)
            if tracking:
                parameters.append(tracking)
        extra = spec.get("parameters")
        if isinstance(extra, dict) and extra:
            parameters.append(dict(extra))
        # Upstream nodes with fixed topic names are wired with remappings.
        remappings = [(str(k), str(v)) for k, v in (spec.get("remappings") or {}).items()]
        actions.append(
            Node(
                package=package,
                executable=executable,
                name=spec.get("name") or ("%s_%s" % (category, algorithm_id)),
                output="screen",
                parameters=parameters,
                remappings=remappings,
            )
        )
    return actions


def _build_simulation_actions(context):

    description_share = get_package_share_directory("robot_lab_description")
    controller_share = get_package_share_directory("robot_lab_controller")
    localization_share = get_package_share_directory("robot_lab_localization")
    mapping_share = get_package_share_directory("robot_lab_mapping")
    navigation_share = get_package_share_directory("robot_lab_navigation")

    map_configs = _load_yaml(_launch_value(context, "sim_maps_config"))
    mode_configs = _load_yaml(_launch_value(context, "sim_modes_config"))
    robot_configs = _load_yaml(_launch_value(context, "sim_robots_config"))
    from robot_lab_utils.installed_assets import merge_installed_profiles
    robot_configs = merge_installed_profiles(robot_configs, 'robots')
    map_configs = merge_installed_profiles(map_configs, 'maps')

    bringup_share = get_package_share_directory("robot_lab_bringup")

    requested_mode = _launch_value(context, "mode")
    mode_name, mode_config = _resolve_mode_config(mode_configs, requested_mode)
    if mode_name != 'display' and any(_as_bool(_launch_value(context, option))
            for option in ('enable_native_locomotion', 'enable_native_articulation', 'enable_native_mobile')):
        raise ValueError('Experimental native policy/articulation controllers currently require Display mode')

    # A map-free run is only meaningful in display mode: the robot is shown
    # in an empty world of the selected simulator.  Every other mode needs a
    # world (and loc/nav additionally need its occupancy map).
    map_name = _launch_value(context, "map_name")
    map_free = _is_none(map_name)
    if map_free and mode_name != "display":
        raise RuntimeError(
            "map_name:=none is only supported in mode:=display; mode '%s' "
            "needs a world. Select a map or switch to display mode."
            % mode_name
        )
    map_config = {} if map_free else _resolve_map_config(map_configs, map_name)

    use_sim_time = _launch_value(context, "use_sim_time")

    # A robot-free run shows the world on its own (display mode only), so a
    # map can be inspected in any simulator without spawning a robot.
    robot_model = _launch_value(context, "robot_model")
    robot_free = _is_none(robot_model)
    if robot_free and mode_name != "display":
        raise RuntimeError(
            "robot_model:=none is only supported in mode:=display; mode '%s' "
            "needs a robot. Select a robot or switch to display mode."
            % mode_name
        )
    if robot_free and map_free:
        raise RuntimeError(
            "robot_model:=none together with map_name:=none leaves nothing "
            "to display. Select at least a robot or a map."
        )

    if robot_free:
        robot_config = {}
        robot_package = ""
        robot_xacro = ""
        robot_name = "none"
        model_path = ""
    else:
        robot_config = _resolve_robot_config(
            robot_configs,
            robot_model,
            _launch_value(context, "robot_xacro"),
        )
        from robot_lab_utils.asset_support import experimental_asset_profile
        robot_config = experimental_asset_profile(robot_config,
            _as_bool(_launch_value(context, 'allow_experimental_assets')),
            _launch_value(context, 'simulator'))
        _validate_robot_for_mode(robot_model, robot_config, mode_name, mode_config,
                                 _launch_value(context, "simulator"))
        if robot_config.get('tracked_model'):
            # Gazebo's contact-surface tracks, the ported MuJoCo/PyBullet track
            # plant (robot_lab_utils.track_drive), or Isaac's PhysX surface velocity.
            if _launch_value(context,'simulator') not in ('gazebo','mujoco','pybullet','isaac'):raise RuntimeError('Tracks run on Gazebo, MuJoCo, PyBullet or Isaac')
            selected,plugins,nodes,notes=_resolve_algorithm_selection(context,mode_config,_load_algorithm_dispatch(bringup_share),robot_config)
            if nodes:raise RuntimeError('Tracked workflow only implements its declared native stacks and Nav2 plugins')
            tracked_args=dict(robot_model=robot_model,simulator=_launch_value(context,'simulator'),task=mode_name,map_name='empty' if map_free else map_name,
                gui=_config_value(context,'gui','true'),rviz='true' if _auto_bool(context,'start_rviz',True) else 'false')
            for category,key in (('global_planning','global_planner_plugin'),('local_planning','local_planner_plugin')):
                configured=_launch_value(context,key)
                tracked_args[key]=plugins.get(category,'auto') if _is_auto(configured) else configured
            for note in notes:print('[robot_lab tracked] '+note)
            if _is_auto(tracked_args['gui']):tracked_args['gui']='true' if os.environ.get('DISPLAY') else 'false'
            for axis in ('x','y','z','yaw'):
                supplied=_launch_value(context,'spawn_'+axis)
                if not _is_auto(supplied):tracked_args['spawn_'+axis]=supplied
            return _run_id_actions()+[IncludeLaunchDescription(PythonLaunchDescriptionSource(
                _launch_file(bringup_share,'tracked_simulator.launch.py')),launch_arguments=tracked_args.items())]
        if robot_config.get('gait_model'):
            if _launch_value(context, 'simulator') not in ('mujoco','pybullet','isaac','gazebo') or mode_name not in ('display', 'gait'):
                raise RuntimeError('Source multi-leg gait requires an implemented backend and Display/Gait mode')
            gait_args = dict(robot_model=robot_model,simulator=_launch_value(context,'simulator'), map_name='empty' if map_free else map_name,
                task=_config_value(context, 'gait_task', 'gait'),
                map_yaml=_config_value(context, 'gait_map_yaml', ''),
                database=_config_value(context, 'gait_database', ''),
                localization=_config_value(context, 'gait_localization', 'false'),
                control='true' if mode_name == 'gait' else 'false', gui=_config_value(context, 'gui', 'true'),
                rviz='true' if _auto_bool(context, 'start_rviz', True) else 'false')
            if _is_auto(gait_args['gui']):
                gait_args['gui'] = 'true' if os.environ.get('DISPLAY') else 'false'
            for axis in ('x', 'y', 'z', 'yaw'):
                supplied = _launch_value(context, 'spawn_' + axis)
                if not _is_auto(supplied):gait_args['spawn_' + axis] = supplied
            return _run_id_actions() + [IncludeLaunchDescription(PythonLaunchDescriptionSource(
                _launch_file(bringup_share, 'gait_simulator.launch.py')), launch_arguments=gait_args.items())]
        if robot_config.get('marine_model'):
            # Ported water plants: the ROV/USV plant nodes and the amphibious rover's spawner plant
            # (marine_simulator.launch.py validates the exact robot/backend pair).
            ported = robot_model in ('lab_rov', 'lab_usv', 'lab_amphibious')
            if (_launch_value(context, 'simulator') not in (('gazebo', 'mujoco', 'pybullet', 'isaac') if ported else ('gazebo',))
                    or mode_name not in ('display', 'marine')):
                raise RuntimeError('The laboratory ROV currently supports Gazebo Display/Marine only')
            selected_map = ('amphibious_shore' if robot_model=='lab_amphibious' else 'marine_tank') if map_free else map_name
            if not map_configs['maps'].get(selected_map, {}).get('marine') and robot_model!='lab_amphibious':
                raise RuntimeError('Choose a marine water world for the laboratory ROV')
            marine_args = dict(map_name=selected_map, control='true' if mode_name == 'marine' else 'false',
                slam=_config_value(context, 'marine_slam', 'false'), database=_config_value(context, 'marine_database', ''),
                localization=_config_value(context, 'marine_localization', 'false'),
                gui=_config_value(context, 'gui', 'true'), rviz='true' if _auto_bool(context, 'start_rviz', True) else 'false')
            if robot_model != 'tethys_auv':marine_args['robot_model']=robot_model
            if ported:marine_args['simulator']=_launch_value(context, 'simulator')
            if _is_auto(marine_args['gui']):
                marine_args['gui'] = 'true' if os.environ.get('DISPLAY') else 'false'
            for axis in ('x', 'y', 'z', 'yaw'):
                supplied = _launch_value(context, 'spawn_' + axis)
                if not _is_auto(supplied):
                    marine_args['spawn_' + axis] = supplied
            return _run_id_actions() + [IncludeLaunchDescription(PythonLaunchDescriptionSource(
                _launch_file(bringup_share, 'auv_simulator.launch.py' if robot_model == 'tethys_auv' else 'marine_simulator.launch.py')), launch_arguments=marine_args.items())]
        if robot_model in ('px4_x500', 'px4_iris'):
            spawn = map_config.get('spawn', {})
            flight_spawn = map_config.get('flight_spawn', {}) if robot_model == 'px4_x500' else {}
            python = os.environ.get('PX4_PYTHON', '/workspace/molar/robot_lab_runtime/px4/venv/bin/python3')
            if not Path(python).is_file():
                raise RuntimeError('PX4 Python environment is missing: '+python+'; see docs/tutorials/px4_x500.md')
            command = [python, '-m', 'robot_lab_adapter.px4_sitl_runtime',
                       '--world', _resolve_world_path(map_config.get('gazebo', {})),
                       '--gui', _launch_value(context, 'gui'),
                       '--flight-enabled', 'true' if mode_name == 'flight' else 'false',
                       '--rviz', 'true' if _auto_bool(context, 'start_rviz', True) else 'false']
            # RGB-D variant and RTAB-Map 3D mapping (R5.10, experimental).
            vehicle = _launch_value(context, 'px4_vehicle') or 'x500'
            mapping = _launch_value(context, 'aerial_mapping') or 'none'
            obstacles = _launch_value(context, 'aerial_obstacles') or 'none'
            database = _launch_value(context, 'aerial_map_database')
            if vehicle not in ('x500', 'x500_depth') or mapping not in ('none', 'rtabmap'):
                raise RuntimeError('px4_vehicle must be x500 or x500_depth; aerial_mapping none or rtabmap')
            if mapping != 'none' and (vehicle != 'x500_depth' or mode_name != 'flight'):
                raise RuntimeError('aerial_mapping:=rtabmap needs px4_vehicle:=x500_depth in mode:=flight')
            if database and (mapping == 'none' or not Path(database).is_file()):
                raise RuntimeError('aerial_map_database needs aerial_mapping:=rtabmap and an existing file: '+database)
            if obstacles not in ('none', 'mapped_depth') or obstacles != 'none' and (mapping != 'rtabmap' or mode_name != 'flight'):
                raise RuntimeError('aerial_obstacles must be none or mapped_depth with RGB-D RTAB-Map Flight')
            if robot_model == 'px4_iris':
                # MuJoCo, PyBullet or Isaac Iris plant through PX4's simulator interface (no camera yet).
                if _launch_value(context, 'simulator') not in ('mujoco', 'pybullet', 'isaac'):
                    raise RuntimeError('px4_iris flies in MuJoCo, PyBullet or Isaac; the Gazebo drone is px4_x500')
                if vehicle != 'x500' or mapping != 'none' or obstacles != 'none':
                    raise RuntimeError('px4_iris has no camera yet: no px4_vehicle, aerial_mapping or aerial_obstacles')
                command += ['--plant', _launch_value(context, 'simulator')]
            command += ['--vehicle', vehicle, '--mapping', mapping]
            command += ['--obstacles', obstacles]
            if database:
                command += ['--map-database', database]
            spawn_xy = [_config_value(context, 'spawn_'+axis, flight_spawn.get(axis, spawn.get(axis, '0.0')))
                        for axis in ('x', 'y')]
            on_flight_pad = flight_spawn and all(float(value) == float(flight_spawn[axis])
                                                for axis, value in zip(('x', 'y'), spawn_xy))
            # Upstream landing gear sits on the selected floor or pad. Ground
            # robot base-height offsets are irrelevant to the drone model. A
            # generated terrain records the ground under its spawn (ground_z);
            # elsewhere on it, pass spawn_ground_z (or spawn_z) explicitly.
            on_map_spawn = all(float(value) == float(spawn.get(axis, '0.0'))
                               for axis, value in zip(('x', 'y'), spawn_xy))
            ground_z = _config_value(context, 'spawn_ground_z',
                                     spawn.get('ground_z', '0.0') if on_map_spawn else '0.0')
            spawn_z = _config_value(context, 'spawn_z', flight_spawn['z'] if on_flight_pad else ground_z)
            for axis, value in zip(('x', 'y', 'z'), (*spawn_xy, spawn_z)):
                command.extend(['--spawn-'+axis, str(value)])
            if flight_spawn.get('pad_width') is not None:
                command.extend(['--takeoff-pad', *(str(flight_spawn[key]) for key in
                                                 ('x', 'y', 'z', 'pad_width', 'pad_base_z'))])
            # The runtime lands the vehicle and stops PX4/Gazebo on SIGINT;
            # give that cleanup time before launch escalates.  This branch
            # used to return before the run id was set: on 12 October a
            # flight's PX4 and Harmonic server outlived their launch for
            # hours.  The run id lets the reaper stop such leftovers.
            return _run_id_actions() + [ExecuteProcess(cmd=command, output='screen',
                                                       sigterm_timeout='30')]
        robot_package = _config_value(context, "robot_package", robot_config.get("package", "robot_lab_robots"))
        robot_xacro = _config_value(context, "robot_xacro", robot_config.get("xacro", ""))
        robot_name = _config_value(context, "robot_name", robot_config.get("name", robot_model))
        model_path = _package_file(robot_package, robot_xacro)
        if (robot_config.get('articulation') or {}).get('fixed_base') and model_path:
            # A mounted robot whose source URDF has no 'world' anchor: every
            # bridge gets a copy fixed to the world at the spawn pose (R3.6).
            from robot_lab_utils.robot_description import load_description
            from robot_lab_utils.urdf_base import fixed_to_world, mount_to_world
            text = load_description(model_path)
            if not fixed_to_world(text):
                import hashlib
                mounted = mount_to_world(text, float(robot_config['articulation'].get('fixed_base_height', 0.)))
                folder = Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime')) / 'mounted_models'
                folder.mkdir(parents=True, exist_ok=True)
                target = folder / ('%s_%s.urdf' % (robot_model, hashlib.sha256(mounted.encode()).hexdigest()[:16]))
                if not target.is_file():
                    target.write_text(mounted)
                model_path = str(target)

    # The simulator bridges take the differential-drive keys as arguments
    # and the whole drive block (a car's steering too) as JSON; see
    # robot_lab_utils.drive_kinematics.
    drive_config = robot_config.get("drive", {}) or {}
    if LaunchConfiguration('implicit_wheels', default='false').perform(context).lower() == 'true':
        if _launch_value(context, 'simulator') != 'mujoco' or robot_model not in ('labbot', 'bumperbot'):
            raise ValueError('implicit_wheels requires MuJoCo Labbot or Bumperbot')
        drive_config = dict(drive_config, mujoco_implicit_wheel_control=True)
    if (mode_name == 'nav' and _launch_value(context, 'simulator') == 'pybullet'
            and robot_config.get('pybullet_nav_roller_anchors') is True):
        drive_config = dict(drive_config, pybullet_roller_anchors=True)
    # Optional per-launch steering-pattern override for the four-wheel-
    # steered base (R5.6): ackermann (opposite-phase), in_phase, crab,
    # pivot or swerve.  Empty keeps the profile default from robots.yaml.
    steering_mode = _launch_value(context, "steering_mode")
    if steering_mode and str(drive_config.get("type", "")) == "four_wheel_steer":
        drive_config = dict(drive_config)
        drive_config["steering_mode"] = str(steering_mode)
    drive_args = {key: str(value) for key, value in drive_config.items()
                  if key in _DIFF_DRIVE_KEYS}
    drive_args["drive_config"] = json.dumps(drive_config, sort_keys=True)
    # A mobile pickup camera is a second, world-fixed stream. Neither the
    # robot camera nor the existing fixed-base workcell stream is replaced.
    pickup_params = {}
    pick = robot_config.get('pick_place') or {}
    pickup = map_config.get('pickup_rgbd')
    if (pickup and pick.get('mobile') and pick.get('overhead_pickup') is True
            and mode_name in ('display', 'nav')
            and (_launch_value(context, 'simulator') in ('pybullet', 'mujoco', 'isaac')
                 or (_launch_value(context, 'simulator') == 'gazebo' and robot_config.get('harmonic_f100_worlds')))):
        drive_args['pickup_rgbd_pose'] = json.dumps(pickup['pose'])
        pickup_params = dict(workcell_rgbd=True, rgbd_bindings=_package_file(
            map_config['gazebo']['world_package'], pickup['bindings']))
    # Empty for robots without an articulation: the spawners treat any
    # non-empty string, even "{}", as a configuration to load.
    articulation = robot_config.get('articulation')
    nav_damping = robot_config.get('mujoco_nav_servo_damping')
    if articulation and nav_damping and mode_name == 'nav' and _launch_value(context, 'simulator') == 'mujoco':
        articulation = dict(articulation, mujoco_joint_servo_damping=nav_damping)
    drive_args["articulation_config"] = json.dumps(articulation, sort_keys=True) if articulation else ""
    # Explicit imported sensors carry their actual mounting frame and source
    # calibration into each physics bridge. Empty retains existing defaults.
    drive_args['sensor_config'] = json.dumps(robot_config.get('sensor_config', {}), sort_keys=True)
    if _launch_value(context, "simulator") == "isaac" and robot_config.get("pick_place") and model_path:
        # Isaac reports the true tool and finger poses (/simulation/link_poses)
        # so a pick and place can compare them with its kinematic estimate.
        import xml.etree.ElementTree as _ET
        from robot_lab_utils.robot_description import load_description
        _place = robot_config["pick_place"]
        _fingers = set(_place.get("finger_joints", []))
        _links = [_place["tool_body"]] + [j.find("child").get("link") for j in
                  _ET.fromstring(load_description(model_path)).findall("joint") if j.get("name") in _fingers]
        drive_args["trace_links"] = ",".join(_links)
    if _launch_value(context, "simulator") == "isaac" and robot_config.get("isaac_physics_rate"):
        # A heavy robot on a few hard contacts needs a finer step than the default 60 Hz.
        drive_args["physics_rate"] = str(robot_config["isaac_physics_rate"])
    drive_type = str(drive_config.get("type", "diff"))
    # Localization runs in the robot's own root frame (base_footprint for
    # the wheeled bases, 'base' or 'pelvis' for legged and humanoid ones).
    base_frame = "" if robot_free or mode_name == "display" else _urdf_root_link(model_path)

    gazebo_config = map_config.get("gazebo", {})
    # Robot-level spawn overrides win over map defaults. Needed for robots
    # whose base frame does not sit at sole level (e.g. the R5.3 BHL biped,
    # whose foot soles are +0.076 m above the base origin at the URDF rest
    # pose): spawning it at the map default drops the model onto the ground
    # and the slam topples it before the balance loop can react.
    spawn_config = dict(map_config.get("spawn", {}))
    spawn_config.update(robot_config.get("spawn", {}))
    from robot_lab_utils.robot_spawn import map_spawn_override
    spawn_config.update(map_spawn_override(robot_config, map_name))

    world_package = _config_value(context, "world_package", gazebo_config.get("world_package", "robot_lab_maps"))
    # A map-free display run still needs a ground plane to stand on, so it
    # falls back to the always-present 'empty' world of the maps package.
    default_world_name = "empty" if map_free else gazebo_config.get("world_name", map_name)
    world_name = _config_value(context, "world_name", default_world_name)
    if map_free:
        configured_world_path = _package_file(
            "robot_lab_maps", "maps/empty/worlds/empty.world")
    else:
        configured_world_path = _resolve_world_path(
            {**gazebo_config, "world_package": world_package})
    world_path = _resolve_asset_override(
        _config_value(context, "world_path", configured_world_path), world_package)
    # A robot that declares a bound on the Gazebo integration step (the
    # measured TurtleBot4 Create3 suspension/caster case above) launches a
    # cached capped derivative of the *selected* world; every other robot,
    # every other backend and worlds already inside the bound are unchanged.
    from robot_lab_utils.gazebo_physics_world import bounded_world_for_robot
    world_path = bounded_world_for_robot(
        world_path, robot_config, _launch_value(context, "simulator"))
    # Both the Display and active simulator includes need the staged
    # collisions. Keep the original path for sensors and planning scenes.
    simulator_world = world_path
    if _launch_value(context, 'simulator') == 'gazebo' and world_path and not map_free:
        gazebo_map = map_config.get('gazebo', {})
        two_sided = bool(gazebo_map.get('two_sided_collisions'))
        wall_bases = robot_model in gazebo_map.get('wall_bases_for', ())
        if wall_bases or two_sided or gazebo_map.get('mesh_collision_stl'):
            from robot_lab_utils.gazebo_physics_world import stage_mesh_collisions
            simulator_world = stage_mesh_collisions(
                world_path, two_sided=two_sided, wall_bases=wall_bases,
                default_step_s=gazebo_map.get('mesh_step_by_robot', {}).get(robot_model))
    configured_map_yaml = "" if map_free else _resolve_map_yaml(map_name, map_config)
    map_yaml = _resolve_asset_override(
        _config_value(context, "map_yaml", configured_map_yaml),
        map_config.get("map", {}).get("package", "robot_lab_maps"))
    if not map_free and _as_bool(mode_config.get("requires_2d_map"), False) \
            and not _map_has_2d_map(map_name, map_config, map_yaml):
        raise RuntimeError(
            f"Mode '{mode_name}' requires a valid 2D map, but map '{map_name}' does not have one. "
            "Use mode:=slam to create one first, then save it into the maps package and set has_2d_map: true."
        )

    spawn_x = str(float(_config_value(context, "spawn_x", spawn_config.get("x", "0.0"))))
    spawn_y = str(float(_config_value(context, "spawn_y", spawn_config.get("y", "0.0"))))
    spawn_z = str(float(_config_value(context, "spawn_z", spawn_config.get("z", "0.0"))))
    spawn_yaw = str(float(_config_value(context, "spawn_yaw", spawn_config.get("yaw", "0.0"))))
    # Ground height under the spawn: generated terrains record it in their map
    # profile. Every backend lifts a robot clear of z=0 only, so on raised
    # ground a trunk-rooted robot (legs below its root) would start with its
    # feet inside the terrain; the launch clears it above this ground instead.
    spawn_ground_z = float(_config_value(context, "spawn_ground_z", spawn_config.get("ground_z", "0.0")))
    terrain_scan_manifest, terrain_localize = ("", False) if map_free else _terrain_localization(
        context, map_config, mode_config)
    # Optional spawn attitude for a *placed* fallen pose (get-up tests): a
    # perturbed robot here either stays upright or rolls fully over, so the
    # only way to exercise a recovery sequence is to spawn it already down.
    spawn_pitch = str(float(_config_value(context, "spawn_pitch", "0.0")))
    spawn_roll = str(float(_config_value(context, "spawn_roll", "0.0")))

    if (_launch_value(context, "simulator") == "gazebo" or spawn_ground_z != 0.) and not robot_free:
        # The other backends lift a robot whose legs start inside the floor
        # from their own collision bounds, but only above z=0; Gazebo spawns
        # blind. So the root height is raised here from the description's
        # collision geometry on Gazebo, and on raised ground everywhere.
        cleared = _clear_spawn_height(model_path, float(spawn_z), spawn_ground_z)
        if cleared > float(spawn_z) + 1e-4:
            print("[robot_lab] spawn z %.3f -> %.3f m: keeps %s's lowest "
                  "collision point above the floor" % (float(spawn_z), cleared, robot_model))
            spawn_z = str(cleared)

    initial_pose_x = str(float(_config_value(context, "initial_pose_x", spawn_x)))
    initial_pose_y = str(float(_config_value(context, "initial_pose_y", spawn_y)))
    initial_pose_yaw = str(float(_config_value(context, "initial_pose_yaw", spawn_yaw)))

    actions = _run_id_actions()
    if _launch_value(context, "simulator") == "gazebo":
        # GUI/server/bridges must share a transport partition, but must not
        # discover a previous launch's world. Respect explicitly supplied IDs.
        partition = (context.environment.get("IGN_PARTITION") or
                     context.environment.get("GZ_PARTITION") or
                     "robot_lab_" + uuid.uuid4().hex)
        actions.extend([SetEnvironmentVariable("IGN_PARTITION", partition),
                        SetEnvironmentVariable("GZ_PARTITION", partition)])

    # Older Cyclone builds exhaust their automatic participant range in a
    # full Nav2/SLAM graph. Preserve any operator-supplied discovery config.
    relay_env = {}
    if not context.environment.get("CYCLONEDDS_URI"):
        discovery = ('<Discovery><ParticipantIndex>auto</ParticipantIndex>'
                     '<MaxAutoParticipantIndex>99</MaxAutoParticipantIndex></Discovery>')
        actions.append(SetEnvironmentVariable(
            "CYCLONEDDS_URI", f'<CycloneDDS><Domain>{discovery}</Domain></CycloneDDS>'))
        # Only the Display arm relay owns a reliable writer per joint. Once
        # the bridge exits, lingering separately on every final setpoint
        # can outlast the launch shutdown deadline.
        relay_env['CYCLONEDDS_URI'] = (
            f'<CycloneDDS><Domain>{discovery}<Internal><WriterLingerDuration>50 ms'
            '</WriterLingerDuration></Internal></Domain></CycloneDDS>')

    if mode_name == "display":
        # Display mode visualizes what was selected in the chosen simulator's
        # own viewer, with RViz alongside it.  All three combinations are
        # supported in every backend:
        #   robot + map  - robot spawned in the world
        #   robot only   - robot in the simulator's empty world (map_name:=none)
        #   map only     - the world on its own (robot_model:=none)
        # No physics stack, controllers or localization run here.
        simulator = _launch_value(context, "simulator")
        if simulator not in _VALID_SIMULATORS:
            raise RuntimeError(
                f"Unknown simulator '{simulator}'. "
                f"Choose from: {sorted(_VALID_SIMULATORS)}"
            )
        gui_value = _launch_value(context, "gui")
        if _is_auto(gui_value):
            gui_value = "true" if os.environ.get("DISPLAY") else "false"
        rviz_config = _resolve_rviz_config(mode_config, _launch_value(context, "rviz_config"))
        start_rviz = _auto_bool(context, "start_rviz", True)
        # RViz needs a fixed frame that exists in TF.  The configs ship with
        # 'base_footprint' (the wheeled robots' root link); a description
        # rooted at 'base'/'trunk' has no such frame, and RViz then reports
        # "Fixed Frame [base_footprint] does not exist" and draws nothing —
        # however fresh the simulator's joint states are.
        rviz_arguments = ["-d", rviz_config]
        rviz_frame = ("" if robot_free else "native_body_1" if robot_config.get('native_mjcf')
                      else _rviz_fixed_frame(model_path))
        if rviz_frame:
            rviz_arguments += ["-f", rviz_frame]

        native_locomotion = _as_bool(_launch_value(context, 'enable_native_locomotion'))
        native_articulation = _as_bool(_launch_value(context, 'enable_native_articulation'))
        native_mobile = _as_bool(_launch_value(context, 'enable_native_mobile'))
        if native_mobile and (simulator != 'mujoco' or not robot_config.get('mobile_control_config')):
            raise ValueError('Native mobile control requires an installed exact-source Stretch on MuJoCo Display')
        if sum((native_mobile, native_articulation, native_locomotion)) > 1:
            raise ValueError('Choose one native controller to own this robot')
        if native_articulation and (simulator != 'mujoco' or not robot_config.get('native_articulation')):
            raise ValueError('Native articulation requires a supported fixed-base native position-actuator model')
        if native_locomotion and (simulator != 'mujoco' or not robot_config.get('locomotion_policy_config')):
            raise ValueError('Native locomotion requires an installed exact-policy model on MuJoCo Display')
        if not robot_free and (robot_config.get('drive_in_display') or native_locomotion or native_mobile):
            # Imported mobile descriptions with a measured base controller
            # also accept the GUI /key_vel in Display. Retain the same input
            # priorities as normal modes; the actual controller owns timeout.
            actions.append(Node(
                package='twist_mux', executable='twist_mux',
                parameters=[os.path.join(controller_share, 'config', 'twist_mux_topics.yaml'),
                            {'use_sim_time': _as_bool(use_sim_time, True)}],
                remappings=[('cmd_vel_out', '/robot_lab_controller/cmd_vel_unstamped')],
                output='screen'))

        workcell_pose = map_config.get('workcell_rgbd_pose') if (
            not robot_free and robot_config.get('articulation')
            and robot_config.get('pick_place') and not robot_config['pick_place'].get('mobile')) else None
        if simulator == "gazebo":
            # Gazebo runs for every display selection, like the other
            # backends: a robot without a map is spawned into the empty
            # world (it used to get only the RViz joint-slider preview, so
            # Gazebo never opened).  Joint states come from the simulation.
            if start_rviz and rviz_config and not robot_free:
                actions.append(
                    Node(
                        package="rviz2",
                        executable="rviz2",
                        arguments=rviz_arguments,
                        output="screen",
                        parameters=[{"use_sim_time": _as_bool(use_sim_time, True)}],
                    )
                )
            harmonic_worlds = robot_config.get('harmonic_f100_worlds')
            if harmonic_worlds:
                if ('none' if map_free else map_name) not in harmonic_worlds:
                    raise ValueError('Experimental Harmonic F100 Display supports ' + ', '.join(harmonic_worlds))
                from robot_lab_adapter.gz_f100_display import display_actions
                return actions + display_actions(
                    model_path, world_path, tuple(map(float, (spawn_x, spawn_y, spawn_z, spawn_roll, spawn_pitch, spawn_yaw))),
                    _as_bool(gui_value), _as_bool(use_sim_time, True), context.environment, robot_config,
                    pickup_pose=pickup['pose'] if pickup_params else None, pickup_params=pickup_params)
            gazebo_args = {
                "world_name": world_name,
                "world_package": world_package,
                "world_path": simulator_world,
                "use_sim_time": use_sim_time,
                "gui": gui_value,
            }
            if workcell_pose:
                from robot_lab_utils.camera_model import WORKCELL_RGBD_FRAME
                gazebo_args['workcell_rgbd_pose'] = json.dumps(workcell_pose)
                x, y, z, qw, qx, qy, qz = map(str, workcell_pose)
                actions.append(Node(package='tf2_ros', executable='static_transform_publisher',
                    name='workcell_rgbd_transform', arguments=[
                        '--frame-id', 'world', '--child-frame-id', WORKCELL_RGBD_FRAME,
                        '--x', x, '--y', y, '--z', z, '--qw', qw, '--qx', qx, '--qy', qy, '--qz', qz]))
            if not robot_free:
                hold = _launch_value(context, "display_hold").strip().lower()
                gazebo_args.update({
                    # Joint states for robots without ros2_control, and
                    # the same display hold as the other backends
                    # ('auto' is harmless for ros2_control robots, whose
                    # controllers own their joints).
                    "display_plugins": "true",
                    "display_hold": "false" if hold == "false" else "true",
                    "coupled_joints": _coupled_joints(robot_config),
                    "box_collisions": ",".join(
                        (robot_config.get("articulation") or {}).get("gazebo_box_collisions") or ()),
                    "wheel_slip": _wheel_slip(robot_config),
                    "model": model_path,
                    "robot_package": robot_package,
                    "robot_xacro": robot_xacro,
                    "robot_name": robot_name,
                    "spawn_x": spawn_x,
                    "spawn_y": spawn_y,
                    "spawn_z": spawn_z,
                    "spawn_yaw": spawn_yaw,
                })
            else:
                gazebo_args["spawn_robot"] = "false"
            if _launch_value(context, "sensor_faults").strip():
                gazebo_args["sensor_faults"] = _launch_value(context, "sensor_faults").strip()
            if _launch_value(context, "sim_seed").strip():
                gazebo_args["sim_seed"] = _launch_value(context, "sim_seed").strip()
            if _launch_value(context, "actor_collisions").strip().lower() == "true":
                gazebo_args["actor_collisions"] = "true"
            actions.append(
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        _launch_file(description_share, "gazebo.launch.py")),
                    launch_arguments=gazebo_args.items(),
                )
            )
            # Robots that declare their own ros2_control stack (e.g. the
            # R5.3 Berkeley Humanoid Lite sim profile, whose controllers
            # are parameterized by the gz_ros2_control plugin inside the
            # description) get their controllers spawned here, on top of
            # the simulator bringup. The shared controller layer is
            # display-skipped, so without this the bringup reaches
            # controller_manager but never activates a controller.
            display_controllers = robot_config.get("controllers", [])
            molar_model = Path(str(model_path)).name.startswith(('molar_hri.', 'probot_l.'))
            if robot_config.get('articulation') and molar_model:
                actions.append(Node(package='robot_lab_bringup', executable='molar_gazebo_control.py',
                    parameters=[{'use_sim_time': _as_bool(use_sim_time, True),
                                 'model_path': model_path,
                                 'articulation_config': json.dumps(robot_config['articulation'], sort_keys=True)}],
                    output='screen'))
            elif robot_config.get('articulation') and not robot_free \
                    and not _description_has_ros2_control(model_path):
                # Other URDF robots: the shared contract drives the display
                # hold's per-joint JointPositionControllers (R5.7).
                joints = sorted(set(robot_config['articulation']['joints'])
                                | set(robot_config['articulation'].get('couplings', {})))
                from robot_lab_utils.gazebo_display import hold_command_topic
                actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                    arguments=['%s@std_msgs/msg/Float64]ignition.msgs.Double' % hold_command_topic(robot_name, joint)
                               for joint in joints]))
                actions.append(Node(package='robot_lab_bringup', executable='urdf_gazebo_articulation.py',
                    additional_env=relay_env,
                    parameters=[{'use_sim_time': _as_bool(use_sim_time, True), 'model_path': model_path,
                                 'robot_name': robot_name,
                                 'articulation_config': json.dumps(robot_config['articulation'], sort_keys=True)}],
                    output='screen'))
                if robot_config.get('pick_place'):
                    actions.append(Node(package='robot_lab_bringup', executable='urdf_pick_place.py', output='screen',
                        parameters=[{'use_sim_time': _as_bool(use_sim_time, True), 'model_path': model_path,
                                     'articulation_config': json.dumps(robot_config['articulation'], sort_keys=True),
                                     'pick_place_config': json.dumps(robot_config['pick_place'], sort_keys=True),
                                     'rgbd_simulator': simulator,
                                     'workcell_rgbd': bool(workcell_pose),
                                     'world_path': world_path or '', 'base_x': float(spawn_x), 'base_y': float(spawn_y),
                                     'base_z': float(spawn_z), 'base_yaw': float(spawn_yaw)}]))
            if world_path and os.path.isfile(str(world_path)):
                from robot_lab_utils.sdf_world import extract_dynamic_bodies, uri_resolver
                resolve = uri_resolver(package_share=get_package_share_directory)
                if extract_dynamic_bodies(str(world_path), resolve_mesh=resolve):
                    # Truth for loose world objects, as on the other backends.
                    actions.append(Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                        arguments=['/world/%s/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'
                                   % world_name]))
                    actions.append(Node(package='robot_lab_bringup', executable='gazebo_free_bodies.py',
                        parameters=[{'use_sim_time': _as_bool(use_sim_time, True), 'world_path': str(world_path),
                                     'world_name': world_name}], output='screen'))
            # Decided by the description itself: a profile can list the
            # ros2_control feature for a model that carries no
            # <ros2_control> block, and a spawner for it only waits and fails.
            if not display_controllers and not robot_free \
                    and _description_has_ros2_control(model_path):
                display_controllers = ["joint_state_broadcaster"]
            for _robot_controller in display_controllers:
                actions.append(
                    Node(
                        package="controller_manager",
                        executable="spawner",
                        # Large worlds run Gazebo well below real time: the
                        # default 5 s switch timed out joint_state_broadcaster
                        # on celisca_floor_1_detailed (2026-11-17), as it did
                        # for MOLAR's nav-mode controllers (2026-11-15).
                        arguments=[
                            _robot_controller,
                            "--controller-manager-timeout", "60", "--switch-timeout", "60",
                        ],
                        output="screen",
                    )
                )
            if robot_config.get('drive_in_display') and drive_type in ('mecanum','four_wheel_steer'):
                # Joint group activation alone cannot turn GUI Twist input
                # into the source wheel targets. Preserve the normal stamped API.
                actions += [Node(package='robot_lab_controller',executable='twist_relay',
                    parameters=[{'use_sim_time':_as_bool(use_sim_time,True)}],output='screen'),
                    Node(package='robot_lab_controller',executable='holonomic_controller.py',
                    parameters=[{'use_sim_time':_as_bool(use_sim_time,True),
                                 'drive_config':json.dumps(drive_config,sort_keys=True)}],output='screen')]
            return actions

        # PyBullet / MuJoCo / Isaac: their own viewer renders both the world
        # and the robot, so the simulator launch is included directly.
        # Display is passive visualization: joints hold their spawn pose so
        # legged/humanoid robots do not collapse or jump under gravity while
        # RViz reflects the simulator's joint_states (the pre-regression
        # behaviour).  MuJoCo/Isaac honour the flag; PyBullet already has it.
        sim_pkg, sim_launch = _SIMULATOR_DISPATCH[simulator]
        sim_share = get_package_share_directory(sim_pkg)
        marker_config=_launch_value(context,'object_markers')
        if marker_config=='auto':marker_config=map_config.get('object_markers','') if native_mobile else ''
        rgbd_config=_launch_value(context,'object_rgbd')
        if rgbd_config=='auto':rgbd_config=map_config.get('object_rgbd','') if native_mobile else ''
        display_args = {
            "world_name": world_name,
            "world_package": world_package,
            "world_path": world_path,
            "model": model_path,
            "robot_package": robot_package,
            "robot_xacro": robot_xacro,
            "robot_name": robot_name,
            "spawn_x": spawn_x,
            "spawn_y": spawn_y,
            "spawn_z": spawn_z,
            "spawn_yaw": spawn_yaw,
            "use_sim_time": use_sim_time,
            "gui": gui_value,
        }
        if _launch_value(context, "sensor_faults").strip():
            display_args["sensor_faults"] = _launch_value(context, "sensor_faults").strip()
        if simulator in ("mujoco", "pybullet", "isaac"):
            display_args["actor_collisions"] = _launch_value(context, "actor_collisions").strip().lower() or "false"
        display_args.update(drive_args)
        if workcell_pose:
            display_args['workcell_rgbd_pose'] = json.dumps(workcell_pose)
        if simulator == 'mujoco' and 'noslip_iterations' in map_config.get('mujoco', {}):
            display_args['noslip_iterations'] = str(map_config['mujoco']['noslip_iterations'])
        planning = _launch_value(context, 'arm_planning').strip().lower()
        if planning == 'auto':
            planning = robot_config.get('arm_planning', 'none')
        native_planning_model = None
        if robot_config.get('native_mjcf'):
            display_args['native_mjcf'] = robot_config['native_mjcf']
            if native_locomotion:
                display_args['locomotion_policy_config'] = robot_config['locomotion_policy_config']
            if native_mobile:
                display_args['mobile_control_config'] = robot_config['mobile_control_config']
                display_args['native_task'] = _launch_value(context, 'native_task')
                if (marker_config and marker_config!='none') or (rgbd_config and rgbd_config!='none'):
                    display_args.update(native_camera_width='640',native_camera_height='480')
            if native_articulation:
                display_args['articulation_control'] = 'true'
            arm = _launch_value(context, 'arm_control').strip().lower()
            if arm == 'auto':
                arm = robot_config.get('arm_control', 'none')
            if arm != 'none' and (arm != 'panda' or robot_model != 'menagerie_franka_emika_panda'):
                raise ValueError('Native Panda control is available only for menagerie_franka_emika_panda')
            display_args['arm_control'] = arm
            display_args['grasp_fixture'] = _launch_value(context, 'grasp_fixture')
            if _as_bool(display_args['grasp_fixture']) and robot_config.get('native_hand'):
                if not native_articulation:
                    raise ValueError('Native hand object fixture requires enabled native joint controls')
                display_args['hand_adapter'] = robot_config['native_hand']['adapter']
            if planning == 'native_moveit':
                from robot_lab_utils.native_planning_description import ARM_FRAMES, fixed_arm_planning_model
                if (simulator != 'mujoco' or not native_articulation or robot_model not in ARM_FRAMES
                        or native_mobile or native_locomotion or arm != 'none'
                        or _as_bool(display_args['grasp_fixture'])):
                    raise ValueError('Experimental native MoveIt requires a compatible fixed arm with native joint controls on MuJoCo Display')
                runtime = Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))
                runtime.mkdir(parents=True, exist_ok=True)
                if runtime.stat().st_dev == Path('/').stat().st_dev:
                    raise ValueError('Native planning exports must be on the workspace SSD')
                native_planning_model = fixed_arm_planning_model(robot_config['native_mjcf'],
                    runtime/'arm_planning'/uuid.uuid4().hex, ARM_FRAMES[robot_model],
                    tuple(float(display_args['spawn_'+axis]) for axis in ('x', 'y', 'z', 'yaw')))
                display_args['arm_planning_config'] = native_planning_model['config']
        if simulator in ("mujoco", "isaac"):
            display_args["hold_position"] = _launch_value(context, "display_hold")
        elif simulator == "pybullet":
            display_args["hold_position"] = _launch_value(context, "display_hold")
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(sim_share, sim_launch)),
                launch_arguments=display_args.items(),
            )
        )
        # Fixed URDF arms with a pick_place description get the backend-neutral
        # pick-and-place node (R5.7). It plans privately and moves the arm only
        # through the spawner's articulation contract, and only on an explicit
        # /pick_place/request.
        if robot_config.get('pick_place') and robot_config.get('articulation') and not robot_free:
            actions.append(Node(package='robot_lab_bringup', executable='urdf_pick_place.py', output='screen',
                parameters=[{'use_sim_time': _as_bool(use_sim_time, True), 'model_path': model_path,
                             'articulation_config': json.dumps(robot_config['articulation'], sort_keys=True),
                             'pick_place_config': json.dumps(robot_config['pick_place'], sort_keys=True),
                             'rgbd_simulator': simulator,
                             'workcell_rgbd': bool(workcell_pose), **pickup_params,
                             'world_path': world_path or '', 'base_x': float(spawn_x), 'base_y': float(spawn_y),
                             'base_z': float(spawn_z), 'base_yaw': float(spawn_yaw)}]))
        # Owned articulation for Gazebo only (line ~1046, provisioned): Gazebo has
        # no spawner-side plant loop, so molar_gazebo_control.py relays controller
        # commands. PyBullet/MuJoCo/Isaac spawners receive articulation_config via
        # drive_args and host their own ArticulationROS; a second node here would
        # duplicate /molar/articulation/state publishers and make the GUI's
        # single-publisher identity check fail (gid=None -> ready never True).
        if planning == 'native_moveit':
            if not native_planning_model:
                raise ValueError('Native planning requires an installed compatible native arm')
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(bringup_share, 'native_arm_planning.launch.py')),
                launch_arguments=dict(planning_config=native_planning_model['config'], world_path=world_path,
                    use_sim_time=use_sim_time, spawn_z=spawn_z).items()))
        elif planning != 'none':
            if (planning != 'moveit' or simulator != 'mujoco'
                    or robot_model != 'menagerie_franka_emika_panda'
                    or display_args.get('arm_control') != 'panda'):
                raise ValueError('MoveIt planning requires native Panda control on MuJoCo Display')
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(bringup_share, 'panda_planning.launch.py')),
                launch_arguments={
                    'native_mjcf': robot_config['native_mjcf'], 'world_path': world_path,
                    'use_sim_time': use_sim_time,
                    'grasp_fixture': display_args.get('grasp_fixture', 'false'),
                    **{'spawn_'+axis: display_args['spawn_'+axis] for axis in ('x', 'y', 'z', 'yaw')},
                }.items()))
        native_task = _launch_value(context, 'native_task')
        object_camera_parameters = {'use_sim_time': True, 'use_native_scene_camera': native_task != 'display'}
        if marker_config and marker_config!='none':
            if not native_mobile:raise ValueError('Camera object targets currently require native mobile controls')
            if not Path(marker_config).is_file():raise ValueError('Object marker binding file is unavailable: '+marker_config)
            actions.append(Node(package='robot_lab_utils',executable='fiducial_object_pose.py',
                name='fiducial_object_pose',output='screen',parameters=[dict(object_camera_parameters, bindings=marker_config)]))
        if rgbd_config and rgbd_config!='none':
            if not native_mobile:raise ValueError('RGB-D object targets currently require native mobile controls')
            if not Path(rgbd_config).is_file():raise ValueError('RGB-D object binding file is unavailable: '+rgbd_config)
            actions.append(Node(package='robot_lab_utils',executable='rgbd_object_pose.py',
                name='rgbd_object_pose',output='screen',parameters=[dict(object_camera_parameters, bindings=rgbd_config)]))
        if native_task != 'display':
            if not native_mobile or map_free:
                raise ValueError('Native workflow requires enabled native mobile control and a selected world')
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(bringup_share, 'native_mobile_workflow.launch.py')),
                launch_arguments=dict(native_task=native_task, robot_model=robot_model,
                    map_yaml=map_yaml, map_name=map_name, spawn_x=spawn_x, spawn_y=spawn_y,
                    spawn_yaw=spawn_yaw).items()))
            if start_rviz:
                native_config = _resolve_rviz_config(mode_configs['modes'][native_task], 'auto')
                if native_config:
                    actions.append(Node(package='rviz2', executable='rviz2',
                        arguments=['-d', native_config, '-f', 'map'],
                        parameters=[{'use_sim_time': _as_bool(use_sim_time, True)}], output='screen'))
        elif start_rviz and rviz_config and not robot_free:
            actions.append(
                Node(
                    package="rviz2",
                    executable="rviz2",
                    arguments=rviz_arguments,
                    output="screen",
                    parameters=[{"use_sim_time": _as_bool(use_sim_time, True)}],
                )
            )
        return actions

    # Resolve every algorithm selection BEFORE anything is started, so an
    # unrunnable choice fails loudly here instead of producing a simulation
    # that silently ignores it.
    dispatch = _load_algorithm_dispatch(bringup_share)
    algorithm_selection, algorithm_plugins, algorithm_nodes, algorithm_notes = \
        _resolve_algorithm_selection(context, mode_config, dispatch, robot_config, map_config)
    for note in algorithm_notes:
        print("[robot_lab] algorithm %s" % note)

    legged_active = False  # a learned legged policy owns the joints (below)
    gazebo_enabled = _auto_bool(
        context,
        "start_gazebo",
        _section_enabled(mode_config.get("gazebo"), True),
    )
    if gazebo_enabled:
        simulator = _launch_value(context, "simulator")
        if simulator not in _VALID_SIMULATORS:
            raise RuntimeError(
                f"Unknown simulator '{simulator}'. "
                f"Choose from: {sorted(_VALID_SIMULATORS)}"
            )

        # Determine the mode-config allowed simulators (if listed).
        allowed = mode_config.get("simulators")
        if allowed and simulator not in allowed:
            raise RuntimeError(
                f"Simulator '{simulator}' is not supported in mode '{mode_name}'. "
                f"Allowed: {allowed}"
            )

        sim_pkg, sim_launch = _SIMULATOR_DISPATCH[simulator]
        sim_share = get_package_share_directory(sim_pkg)

        # Forward the gui argument: auto→true if DISPLAY set, else false
        gui_value = _launch_value(context, "gui")
        if gui_value == "auto":
            gui_value = "true" if os.environ.get("DISPLAY") else "false"

        # The simulated BHL is an effort-driven biped. In localization mode
        # the GUI Drive pad publishes /key_vel, which twist_mux forwards to
        # the policy; the simulator's passive joint hold must be off so the
        # policy can move the legs. Start the controller before the backend
        # so it is ready for the first joint/IMU measurements. The
        # bhl_enable_policy flag (default true, the integrated GUI-drive
        # path) lets a stance-only run skip the policy node; the launch then
        # falls back to the same passive spawn hold as display mode.
        bhl_policy_active = (
            robot_model == "berkeley_humanoid_lite_sim"
            and simulator == "mujoco" and mode_name == "loc"
            and _as_bool(_launch_value(context, "bhl_enable_policy"), True)
        )
        # Model-matched rl_sar legged policy (robot_lab_adapter/legged_policy)
        # in localization mode.  The policy's own PD law runs inside the
        # simulator at every physics step - MuJoCo general actuators
        # (robot_lab_mujoco/joint_pd.py) or PhysX joint drives carrying its
        # gains (robot_lab_isaac) - so it replaces the passive hold and any
        # effort controller on the same joints.  In Gazebo an effort
        # joint_trajectory_controller (ign_ros2_control) carries the same
        # gains, for descriptions with a ros2_control block.  MuJoCo
        # localization: opt-in via legged_policy:=<name|path>.  Isaac and
        # Gazebo have no other stance for a dog (Isaac's pose hold let them
        # drift and tip, 2026-09-23), and mapping/navigation need the robot
        # to walk on /cmd_vel, so there the robot's provisioned policy is
        # selected unless legged_policy:=none.  A get-up policy has nothing
        # to hand back to without one, so naming it selects the walk too.
        legged_policy_name = _launch_value(context, "legged_policy").strip()
        if not legged_policy_name and (
                _launch_value(context, "legged_recovery_policy").strip() or
                (simulator in ("isaac", "gazebo") and mode_name == "loc")
                or (simulator in _LEGGED_POLICY_SIMULATORS
                    and mode_name in _LEGGED_WALKING_MODES)):
            from robot_lab_adapter.legged_policy import default_policy_for
            legged_policy_name = default_policy_for(robot_model)
        if _is_none(legged_policy_name) or legged_policy_name.lower() == "none":
            legged_policy_name = ""
        if _launch_value(context, "legged_recovery_policy").strip() and not legged_policy_name:
            raise RuntimeError(
                "legged_recovery_policy needs a walk policy to hand back to: "
                "name one with legged_policy:= (robot_model:=%s has none selected)"
                % robot_model)
        legged_policy_dir = ""
        legged_pd_config = ""
        legged_height_scan = ""
        legged_initial_positions = ""
        legged_physics_rate = ""
        legged_controller_params = ""
        legged_active = False
        if legged_policy_name:
            if (simulator not in _LEGGED_POLICY_SIMULATORS
                    or mode_name not in ("loc",) + _LEGGED_WALKING_MODES):
                raise RuntimeError(
                    "legged_policy:=%s needs mode:=loc, slam or nav in MuJoCo, "
                    "Isaac, Gazebo or PyBullet; the rl_sar contract runs through "
                    "their in-step PD paths only. Other backends/modes have no "
                    "actuation path for it." % legged_policy_name)
            if simulator == "gazebo" and not _description_has_ros2_control(model_path):
                raise RuntimeError(
                    "legged_policy:=%s in Gazebo needs a ros2_control block in "
                    "the %s description for its effort PD controller."
                    % (legged_policy_name, robot_model))
            from robot_lab_adapter.legged_policy import (
                PolicyContract, mujoco_pd_config,
            )
            policy_dir = legged_policy_name
            if not os.path.isdir(policy_dir):
                policy_dir = os.path.join(
                    get_package_share_directory("robot_lab_adapter"), "policies",
                    "rl_sar", legged_policy_name)
            try:
                legged_contract = PolicyContract.load(policy_dir)
            except (OSError, ValueError, KeyError) as exc:
                raise RuntimeError(
                    "legged_policy:=%s is not a provisioned rl_sar policy "
                    "directory: %s" % (legged_policy_name, exc))
            bound_model = str(legged_contract.source.get("profile", ""))
            if bound_model != robot_model:
                raise RuntimeError(
                    "legged_policy:=%s was trained for %s, not robot_model:=%s; "
                    "a model-matched checkpoint is never reused across robots."
                    % (legged_policy_name, bound_model or "<unrecorded>",
                       robot_model))
            legged_policy_dir = policy_dir
            # Contacts that hold the feet on a slope (MuJoCo), per robot
            # (robots.yaml).
            sticking = (_launch_value(context, "mujoco_sticking_contacts").strip().lower()
                        or str(robot_config.get("mujoco_sticking_contacts", False)).lower())
            if sticking not in ("true", "false"):
                raise RuntimeError("mujoco_sticking_contacts must be true or false")
            legged_pd_config = json.dumps(dict(mujoco_pd_config(legged_contract),
                                               sticking_contacts=sticking == "true"))
            legged_initial_positions = json.dumps({
                name: float(value)
                for name, value in zip(legged_contract.training_joint_names(),
                                       legged_contract.default_dof_pos)})
            legged_physics_rate = "%g" % (
                max(1.0/legged_contract.dt,
                    float(robot_config.get("pybullet_legged_physics_rate", _PYBULLET_LEGGED_PHYSICS_RATE)))
                if simulator == "pybullet" else 1.0/legged_contract.dt)
            legged_active = True
            if legged_contract.height_scan is not None:
                # A policy that observes terrain heights needs the simulator's
                # height scan, published by the MuJoCo bridge only so far.
                if simulator != "mujoco":
                    raise RuntimeError(
                        "legged_policy:=%s observes terrain heights (height_scan); only "
                        "MuJoCo publishes them so far" % legged_policy_name)
                legged_height_scan = json.dumps(legged_contract.height_scan)
            if simulator == "gazebo":
                import tempfile
                import yaml as _yaml
                from robot_lab_adapter.legged_policy import ros2_control_pd_parameters
                handle, legged_controller_params = tempfile.mkstemp(
                    prefix="legged_pd_controller_", suffix=".yaml")
                with os.fdopen(handle, "w") as stream:
                    _yaml.safe_dump(ros2_control_pd_parameters(legged_contract), stream)
            if simulator == "isaac":
                # Isaac spawns where it is told; keep the straight-legged
                # rest pose above the floor before the PD drives fold it
                # into the policy's standing pose.
                cleared = _clear_spawn_height(model_path, float(spawn_z), spawn_ground_z)
                if cleared > float(spawn_z) + 1e-4:
                    spawn_z = str(cleared)
        go2_controller_active = (
            robot_model == "unitree_go2"
            and simulator == "mujoco" and mode_name == "loc"
            and not legged_active
        )
        go2_mujoco = robot_model == "unitree_go2" and simulator == "mujoco"
        go2_policy_path = _launch_value(context, "go2_policy_path") if go2_controller_active else ""
        if go2_policy_path == "auto":
            go2_policy_path = os.path.join(
                get_package_share_directory("robot_lab_adapter"), "policies",
                "go2_velocity_flat", "policy.onnx")
        go2_recovery_path = (_launch_value(context, "go2_recovery_policy_path")
                             if go2_controller_active else "")
        if go2_recovery_path == "auto":
            go2_recovery_path = os.path.join(
                get_package_share_directory("robot_lab_adapter"), "policies",
                "go2_recovery_nju", "policy.onnx")
        go2_initial_positions = json.dumps({
            f"{leg}_{kind}_joint": value
            for leg in ("FL", "FR", "RL", "RR")
            for kind, value in (("hip", (-0.1 if leg.endswith("L") else 0.1)
                                  if go2_policy_path else 0.0),
                                ("thigh", 0.9 if go2_policy_path else 0.72),
                                ("calf", -1.8 if go2_policy_path else -1.45))
        }) if go2_mujoco else ""
        if bhl_policy_active:
            bhl_policy_dir = _launch_value(context, "bhl_policy_dir")
            if bhl_policy_dir == "auto":
                bhl_policy_dir = os.path.join(get_package_share_directory("robot_lab_adapter"),
                                              "policies", "bhl_firefighter_f3")
            elif bhl_policy_dir == "vendor":
                bhl_policy_dir = ""
            bhl_yaw_servo = _launch_value(context, "bhl_enable_yaw_servo")
            actions.append(
                Node(
                    package="robot_lab_adapter",
                    executable="humanoid-policy-controller",
                    output="screen",
                    parameters=[{
                        "use_sim_time": _as_bool(use_sim_time, True),
                        "cmd_vel_topic": "/robot_lab_controller/cmd_vel_unstamped",
                        # -1: the policy directory's lab_adapter.yaml decides.
                        "yaw_servo_gain": (
                            -1.0 if bhl_yaw_servo == "auto"
                            else 4.0 if _as_bool(bhl_yaw_servo) else 0.0),
                        "torque_filter_enabled": _as_bool(
                            _launch_value(context, "bhl_enable_torque_filter")),
                        "policy_dir": bhl_policy_dir,
                    }],
                )
            )
        if go2_controller_active:
            actions.append(Node(
                package="robot_lab_adapter",
                executable="go2-stance-gait-controller",
                output="screen",
                parameters=[{
                    "use_sim_time": _as_bool(use_sim_time, True),
                    "cmd_vel_topic": "/robot_lab_controller/cmd_vel_unstamped",
                    "enable_experimental_gait": _as_bool(
                        _launch_value(context, "go2_enable_experimental_gait")),
                    "policy_path": go2_policy_path,
                    "recovery_policy_path": go2_recovery_path,
                    "reverse_command_map": _launch_value(
                        context, "go2_reverse_command_map"),
                    "enable_fall_recovery": _as_bool(
                        _launch_value(context, "enable_fall_recovery")),
                    "fall_recovery_timeout_s": _as_float(
                        _launch_value(context, "fall_recovery_timeout_s"), 4.0),
                    "fall_recovery_start_delay_s": _as_float(
                        _launch_value(context, "fall_recovery_start_delay_s"), 0.0),
                    "fall_recovery_gain_scale": _as_float(
                        _launch_value(context, "fall_recovery_gain_scale"), 0.5),
                    "fall_recovery_damping_scale": _as_float(
                        _launch_value(context, "fall_recovery_damping_scale"), 0.5),
                    # Opt-in lateral hip input for the roll phase (0.0 = the
                    # qualified sagittal-only brace); the sign is a measurement
                    # question, so it is never a default.
                    "fall_recovery_roll_brace_hip_rad": _as_float(
                        _launch_value(context,
                                      "fall_recovery_roll_brace_hip_rad"), 0.0),
                    "fall_recovery_roll_free_hip_rad": _as_float(
                        _launch_value(context,
                                      "fall_recovery_roll_free_hip_rad"), 0.0),
                }],
            ))
        if legged_active:
            actions.append(Node(
                package="robot_lab_adapter",
                executable="legged-policy-controller",
                output="screen",
                parameters=[{
                    "use_sim_time": _as_bool(use_sim_time, True),
                    "policy": legged_policy_dir,
                    "trajectory_topic": ("/legged_pd_controller/joint_trajectory"
                                         if simulator == "gazebo" else ""),
                    "fall_tilt_rad": _as_float(
                        _launch_value(context, "legged_policy_fall_tilt_rad"),
                        1.0),
                    "recovery_policy": _launch_value(context, "legged_recovery_policy").strip(),
                    "gains_in_targets": simulator in ("mujoco", "pybullet"),
                }],
            ))

        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(sim_share, sim_launch)),
                launch_arguments={
                    "world_name": world_name,
                    "world_package": world_package,
                    "world_path": simulator_world,
                    "model": model_path,
                    "robot_package": robot_package,
                    "robot_xacro": robot_xacro,
                    "robot_name": robot_name,
                    "spawn_x": spawn_x,
                    "spawn_y": spawn_y,
                    "spawn_z": spawn_z,
                    "spawn_yaw": spawn_yaw,
                    # Placed-fallen-pose spawn attitude; PyBullet takes yaw only.
                    **({"spawn_pitch": spawn_pitch, "spawn_roll": spawn_roll}
                       if simulator != "pybullet" else {}),
                    # Gazebo + legged policy: start paused and step only once
                    # the PD controller is configured (no limp fall at spawn).
                    **({"paused": "true", "unpause_when_active": "legged_pd_controller"}
                       if legged_active and simulator == "gazebo" else {}),
                    "use_sim_time": use_sim_time,
                    "gui": gui_value,
                    # A robot without drive wheels (a humanoid or dog in
                    # loc) stands on the same joint hold as in display mode;
                    # otherwise it collapses and scans the floor.  Wheeled
                    # robots are never held ('auto' in the spawners).
                    "hold_position": ("false" if (bhl_policy_active or go2_controller_active
                                                 or legged_active) else
                                      _launch_value(context, "display_hold")),
                    **({"effort_controller_config": os.path.join(
                        get_package_share_directory("robot_lab_robots"),
                        "unitree", "go2_description", "config", "go2_controllers.yaml")}
                       if go2_controller_active else {}),
                    # The legged policy's own default pose is the spawn pose;
                    # otherwise the Go2 go2_policy_path-aware JSON applies.
                    **({"initial_joint_positions": (legged_initial_positions
                                                    if legged_active
                                                    else go2_initial_positions)}
                       if (go2_mujoco or legged_active) else {}),
                    **({"height_scan": legged_height_scan} if legged_height_scan else {}),
                    **({"joint_pd_config": legged_pd_config,
                        "pd_joint_armature": _launch_value(
                            context, "legged_policy_pd_armature")}
                       if legged_active else {}),
                    **({"physics_rate": legged_physics_rate}
                       if legged_active and simulator in ("isaac", "pybullet") else {}),
                    # Per-robot Isaac contact/actuator settings (robots.yaml
                    # isaac_pd_joint_armature / isaac_ground_material), which
                    # the launch arguments override.
                    **({"isaac_pd_joint_armature": (
                            _launch_value(context, "isaac_legged_pd_armature")
                            or str(robot_config.get("isaac_pd_joint_armature", 0.0))),
                        "isaac_pd_actuator": (
                            _launch_value(context, "isaac_legged_pd_actuator")
                            or str(robot_config.get("isaac_pd_actuator", "implicit"))),
                        "ground_material": (
                            _launch_value(context, "isaac_ground_material")
                            or (json.dumps(robot_config["isaac_ground_material"])
                                if robot_config.get("isaac_ground_material") else ""))}
                       if legged_active and simulator == "isaac" else {}),
                    **({"render_subframes": _launch_value(context, "isaac_render_subframes"),
                        "rtx_settings": _launch_value(context, "isaac_rtx_settings"),
                        "app_settings": _launch_value(context, "isaac_app_settings")}
                       if simulator == "isaac" else {}),
                    **({"physics_timestep": "0.001"}
                       if go2_controller_active else {}),
                    **({"effort_joint_armature": "0.01"}
                       if go2_controller_active else {}),
                    **({"perturbation_force_n": _launch_value(
                         context, "go2_perturbation_force_n"),
                         "perturbation_start_s": _launch_value(
                             context, "go2_perturbation_start_s"),
                         "perturbation_duration_s": _launch_value(
                             context, "go2_perturbation_duration_s"),
                         "perturbation_axis": _launch_value(
                             context, "go2_perturbation_axis")}
                       # Also for a trained legged policy (the R5.2 get-up
                       # screen's pushes).
                       if go2_controller_active or (legged_active and simulator != "pybullet") else {}),
                    **({"physics_timestep": _launch_value(
                        context, "bhl_physics_timestep")}
                       if bhl_policy_active else {}),
                    **({"scan_topic": "/scan_raw"} if terrain_scan_manifest and simulator == "gazebo" else {}),
                    **({"wheel_slip": _wheel_slip(robot_config)} if simulator == "gazebo" else {}),
                    **drive_args,
                }.items(),
            )
        )
        if terrain_scan_manifest and simulator != "gazebo":
            # The simulator's scan is renamed; terrain_localization republishes /scan without ground returns.
            # Gazebo takes scan_topic instead: a scoped group hides its launch configurations from the event
            # handlers it registers ("launch configuration 'spawn_robot' does not exist", 2026-12-18).
            actions[-1] = GroupAction([SetRemap(src="/scan", dst="/scan_raw"), actions[-1]], scoped=True)
        # Mobile manipulators with a pick_place description fetch with Nav2
        # transit legs in these modes (R5.9); Display keeps the straight legs.
        if (simulator != "gazebo" and robot_config.get('pick_place') and robot_config.get('articulation')
                and not robot_free):
            # A loaded Nav2 graph can take over 0.5 wall seconds per 0.1 s
            # simulated waypoint. Service the lease independently of waypoint
            # advancement for profiles that have opted into the steady timer.
            steady_nav = mode_name == 'nav' and robot_config['pick_place'].get('steady_nav_timer') is True
            actions.append(Node(package='robot_lab_bringup', executable='urdf_pick_place.py', output='screen',
                parameters=[{'use_sim_time': _as_bool(use_sim_time, True), 'model_path': model_path,
                             'steady_command_timer': steady_nav, **pickup_params,
                             'articulation_config': json.dumps(robot_config['articulation'], sort_keys=True),
                             'pick_place_config': json.dumps(robot_config['pick_place'], sort_keys=True),
                             'rgbd_simulator': simulator,
                             'world_path': world_path or '', 'base_x': float(spawn_x), 'base_y': float(spawn_y),
                             'base_z': float(spawn_z), 'base_yaw': float(spawn_yaw)}]))
        # MOLAR-family robots (an owned articulation) bring their own
        # ros2_control controllers (robot_config 'controllers') and
        # molar_gazebo_control in every Gazebo mode, not the shared wheel
        # controller their descriptions do not define. In these modes the EKF
        # owns odom -> base_link, so the diff-drive TF is off and its odometry
        # is relayed to /robot_lab_controller/odom.
        if simulator == "gazebo" and robot_config.get('articulation') and not robot_free:
            import tempfile
            import yaml
            no_tf = tempfile.NamedTemporaryFile('w', suffix='_no_odom_tf.yaml', delete=False)
            yaml.safe_dump({name: {'ros__parameters': {'enable_odom_tf': False}}
                            for name in robot_config.get('controllers', []) if name.endswith('_base_controller')},
                           no_tf)
            no_tf.close()
            for _robot_controller in robot_config.get('controllers', []):
                actions.append(Node(
                    package="controller_manager", executable="spawner",
                    # Four concurrent switches on a slow detailed floor exceed the 5 s default.
                    arguments=[_robot_controller, "--controller-manager-timeout", "60", "--switch-timeout", "60"]
                              + (["--param-file", no_tf.name] if _robot_controller.endswith('_base_controller') else []),
                    output="screen"))
            actions.append(Node(package='robot_lab_bringup', executable='molar_gazebo_control.py',
                parameters=[{'use_sim_time': _as_bool(use_sim_time, True),
                             'model_path': model_path, 'relay_odom': True,
                             'articulation_config': json.dumps(robot_config['articulation'], sort_keys=True)}],
                output='screen'))
        if legged_active and simulator == "gazebo":
            # The description's ros2_control plugin owns the joints; the
            # policy's PD runs in an effort trajectory controller loaded
            # with the policy gains.
            # The world starts paused (below) so the robot does not fall limp
            # while these load; activation waits for the first step.
            for spawner_arguments in (
                    ["joint_state_broadcaster"],
                    ["legged_pd_controller", "-t",
                     "joint_trajectory_controller/JointTrajectoryController",
                     "-p", legged_controller_params]):
                actions.append(Node(
                    package="controller_manager", executable="spawner",
                    arguments=spawner_arguments + ["--controller-manager-timeout", "120",
                                                   "--switch-timeout", "90"],
                    output="screen"))

    controller_config = mode_config.get("controller", {})
    # ros2_control (controller_manager + robot_lab_controller + joint_state_broadcaster)
    # is only provided by the Gazebo backend (gz_ros2_control).  Alternate
    # backends (Isaac/PyBullet/MuJoCo) are self-contained: their spawners
    # subscribe /cmd_vel and publish /odom + /joint_states + /clock directly,
    # so launching a controller layer would hang forever waiting for
    # /controller_manager.  In display mode the Gazebo controller layer is
    # likewise skipped — there is nothing to drive yet.
    _sim_for_controller = _launch_value(context, "simulator")
    # A legged policy's own PD controller replaces the wheeled controller layer.
    if (_section_enabled(controller_config) and _sim_for_controller == "gazebo"
            and not legged_active and not robot_config.get('articulation')):
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(controller_share, "controller.launch.py")),
                launch_arguments={
                    **{key: value for key, value in drive_args.items()
                       if key in ("wheel_radius", "wheel_separation")},
                    "drive_type": drive_type,
                    "drive_config": drive_args["drive_config"],
                    "use_simple_controller": str(controller_config.get("use_simple_controller", "False")),
                    "use_python": str(controller_config.get("use_python", "False")),
                    "use_sim_time": use_sim_time,
                }.items(),
            )
        )

    if _section_enabled(mode_config.get("joystick")):
        # enable_joystick:=false drops only the joystick nodes: the same
        # include carries twist_mux/twist_relay, Gazebo's only path from Nav2
        # and the GUI to the base controller (the V11 Gazebo jobs never moved).
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(controller_share, "joystick_teleop.launch.py")),
                launch_arguments={"use_sim_time": use_sim_time,
                                  "enable_joystick": LaunchConfiguration('enable_joystick')}.items(),
            )
        )

    # Localization, mapping and navigation all need the simulator running:
    # PyBullet, MuJoCo and Isaac build their model asynchronously (seconds to
    # tens of seconds) and only start publishing /clock, TF and joint states
    # once the robot exists.  A nav2 stack started first never recovers —
    # its costmaps time out on map->base_footprint forever and every goal is
    # rejected — so these sections are gated on the simulator's first
    # /joint_states instead of racing its load.  Gazebo loads in seconds and
    # starts everything at once, as before.
    gated_actions = []

    # A robot that cannot turn on the spot in this backend (and declares the
    # radius it turns at while walking) plans forward-only curves.
    forward_arc = (_no_spin_in_place(context, robot_config, map_config)
                   and robot_config.get("forward_arc_radius"))
    motion_model = ("ackermann" if drive_type == "ackermann" else
                    "omni" if drive_type == "mecanum" or drive_type == "four_wheel_steer" and
                        drive_config.get("steering_mode") == "swerve" else
                    "omni_parallel" if drive_type == "four_wheel_steer" and
                        drive_config.get("steering_mode") in ("crab", "in_phase") else
                    "forward_arc" if forward_arc else
                    "diff")

    if terrain_scan_manifest:
        gated_actions.append(Node(
            package="robot_lab_algorithms",
            executable="terrain_localization",
            output="screen",
            parameters=[{
                "use_sim_time": _as_bool(use_sim_time, True),
                "terrain_manifest": terrain_scan_manifest,
                "base_frame": base_frame,
                # Walking robots rest on their feet; others on their base frame.
                "robot_description": _xacro_urdf(model_path) if legged_active else "",
                "initial_pose": [float(initial_pose_x), float(initial_pose_y), float(initial_pose_yaw)],
                # The MuJoCo, PyBullet and Isaac bridges cast level rays; Gazebo's lidar tilts with the body.
                "level_scan": _launch_value(context, "simulator") != "gazebo",
                # Gazebo's GPU lidar beams point 0.40 deg below its scan plane (fitted on a ground-truth
                # generated_hills line, 2026-12-18; Isaac 0.001 deg).
                "beam_pitch_deg": 0.4 if _launch_value(context, "simulator") == "gazebo" else 0.0,
                "localize": terrain_localize,
            }],
        ))

    if _section_enabled(mode_config.get("global_localization")):
        gated_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(localization_share, "global_localization.launch.py")),
                launch_arguments={
                    "map_name": map_name,
                    "map_yaml": map_yaml,
                    "use_sim_time": use_sim_time,
                    "robot_model": robot_model,
                    "base_frame": base_frame,
                    "initial_pose_x": initial_pose_x,
                    "initial_pose_y": initial_pose_y,
                    "initial_pose_yaw": initial_pose_yaw,
                    "motion_model": _localization_motion_model(drive_type, motion_model),
                    "amcl_recovery": _launch_value(context, "amcl_recovery"),
                    "localization_health": _launch_value(context, "localization_health"),
                    "localization_relocalize": _launch_value(context, "localization_relocalize"),
                    # terrain_localization owns map -> odom on generated terrain.
                    "amcl_tf_broadcast": "false" if terrain_localize else "true",
                }.items(),
            )
        )

    # EKF odom0: Gazebo uses the SimpleController wheel estimate; self-contained
    # spawners (PyBullet/MuJoCo/Isaac) publish perfect odometry on /odom/ground_truth.
    # A walking robot has no wheels: leg kinematic odometry (joint states +
    # IMU + description, robot_lab_algorithms.leg_odometry) replaces both,
    # in every backend.
    _sim = _launch_value(context, "simulator")
    _odom0_topic = "/robot_lab_controller/odom" if _sim == "gazebo" else "/odom/ground_truth"
    # The self-contained bridges have no wheel controller: wheel odometry
    # from the measured joint states takes its topic, for estimators and,
    # with odometry_source:=wheels, for the EKF.
    if (_sim != "gazebo" and not legged_active and drive_config
            and _section_enabled(mode_config.get("local_localization"))):
        # A fault scenario that relays /robot_lab_controller/odom moves this
        # publisher to the relay's input, as the simulators' own sensors are.
        _faults = _launch_value(context, "sensor_faults").strip()
        if _faults:
            from robot_lab_utils.sensor_fault_relay import scenario_remappings
        gated_actions.append(Node(
            package="robot_lab_algorithms",
            executable="wheel_odometry",
            output="screen",
            remappings=scenario_remappings(_faults) if _faults else [],
            parameters=[{
                "use_sim_time": _as_bool(use_sim_time, True),
                "drive_config": drive_args["drive_config"],
                **{key: (float(value) if key in ("wheel_radius", "wheel_separation") else value)
                   for key, value in drive_args.items() if key in _DIFF_DRIVE_KEYS},
                "base_frame": base_frame or "base_footprint",
            }],
        ))
        if _launch_value(context, "odometry_source").strip().lower() == "wheels":
            _odom0_topic = "/robot_lab_controller/odom"
    if legged_active and _section_enabled(mode_config.get("local_localization")):
        _odom0_topic = "/leg_odometry"
        gated_actions.append(Node(
            package="robot_lab_algorithms",
            executable="leg_odometry",
            output="screen",
            parameters=[{
                "use_sim_time": _as_bool(use_sim_time, True),
                "robot_description": _xacro_urdf(model_path),
                "base_link": base_frame,
            }],
        ))

    if _section_enabled(mode_config.get("local_localization")):
        gated_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(localization_share, "local_localization.launch.py")),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "robot_model": robot_model,
                    "base_frame": base_frame,
                    "odom0": _odom0_topic,
                }.items(),
            )
        )

    if _section_enabled(mode_config.get("slam")):
        slam_args = {
            "use_sim_time": use_sim_time,
            "robot_model": robot_model,
            "base_frame": base_frame,
        }
        slam_backend = algorithm_selection.get("localization", "")
        if slam_backend:
            slam_args["slam_backend"] = slam_backend
        gated_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(mapping_share, "slam.launch.py")),
                launch_arguments=slam_args.items(),
            )
        )

    rtabmap_config = mode_config.get("rtabmap", {})
    if _section_enabled(rtabmap_config):
        gated_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(mapping_share, "rtabmap.launch.py")),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "map_name": map_name,
                    "robot_name": robot_name,
                    "rgb_topic": _config_value(context, "rgb_topic", rtabmap_config.get("rgb_topic", "/oakd/rgb/image_raw")),
                    "depth_topic": _config_value(context, "depth_topic", rtabmap_config.get("depth_topic", "/oakd/depth/image_raw")),
                    "camera_info_topic": _config_value(
                        context,
                        "camera_info_topic",
                        rtabmap_config.get("camera_info_topic", "/oakd/rgb/camera_info"),
                    ),
                    "odom_topic": _config_value(context, "odom_topic", rtabmap_config.get("odom_topic", "/odom")),
                    "frame_id": _config_value(context, "rtabmap_frame_id", base_frame or rtabmap_config.get("frame_id", "base_footprint")),
                    "map_frame_id": _config_value(context, "rtabmap_map_frame_id", rtabmap_config.get("map_frame_id", "map")),
                    "rtabmap_config": _config_value(context, "rtabmap_config", "auto"),
                    "rtabmap_database_path": _config_value(context, "rtabmap_database_path", "auto"),
                    "delete_db_on_start": _config_value(context, "delete_db_on_start", "true"),
                    "start_visual_odometry": _config_value(
                        context,
                        "start_visual_odometry",
                        rtabmap_config.get("start_visual_odometry", "false"),
                    ),
                    "start_rtabmap_viz": _config_value(
                        context,
                        "start_rtabmap_viz",
                        rtabmap_config.get("start_rtabmap_viz", "false"),
                    ),
                }.items(),
            )
        )

    if _section_enabled(mode_config.get("navigation")):
        # The resolved planner selections decide the active nav2 plugins.
        # An explicit *_plugin argument still wins, so a caller can pin a
        # plugin class the registry does not model yet.
        global_plugin = _launch_value(context, "global_planner_plugin")
        local_plugin = _launch_value(context, "local_planner_plugin")
        if _is_auto(global_plugin):
            global_plugin = algorithm_plugins.get(
                "global_planning", _DEFAULT_GLOBAL_PLANNER_PLUGIN)
        if _is_auto(local_plugin):
            local_plugin = algorithm_plugins.get(
                "local_planning", _DEFAULT_LOCAL_PLANNER_PLUGIN)
        nav_args = {
            "use_sim_time": use_sim_time,
            "robot_model": robot_model,
            "base_frame": base_frame,
            "global_planner_plugin": global_plugin,
            "local_planner_plugin": local_plugin,
            "motion_model": motion_model,
            "omni_dwb_motion_scale": str(robot_config.get("omni_dwb_motion_scale", 1.0)),
            # A robot that cannot turn on the spot in this backend backs up
            # instead of running Nav2's Spin recovery.
            "spin_recovery": "false" if _no_spin_in_place(context, robot_config, map_config) else "true",
            "turning_radius": str(robot_config.get("forward_arc_radius") or 0.4),
            "recovery_speed": str(robot_config.get("recovery_speed") or 0.0),
            # Without ground returns the scan never shows a slope the map blocks.
            "local_static_map": "true" if terrain_scan_manifest else "false",
            "footprint_clearing": (_launch_value(context, "terrain_footprint_clearing")
                                   if terrain_scan_manifest else "false"),
        }
        # A node planner that serves a Nav2 action replaces the plugin
        # server's in the navigator's tree (robot_lab_algorithms.nav2_adapters);
        # selecting it used to start a side node while the plugin drove.
        # A path-tracking controller (control category, R7.8) comes last: when
        # selected, it drives FollowPath instead of the local planner.
        for category, action, argument in (
                ("global_planning", "compute_path_to_pose", "compute_path_server"),
                ("local_planning", "follow_path", "follow_path_server"),
                ("control", "follow_path", "follow_path_server")):
            entry = (dispatch.get(category) or {}).get(algorithm_selection.get(category) or "") or {}
            server = (entry.get("serves") or {}).get(action)
            if server:
                nav_args[argument] = server
                if entry.get('car_search_model'):
                    nav_args['car_search_model'] = entry['car_search_model']
                print("[robot_lab] navigator %s -> %s (%s)"
                      % (action, server, algorithm_selection[category]))
        gated_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(navigation_share, "navigation.launch.py")),
                launch_arguments=nav_args.items(),
            )
        )

    # Selections that run as their own process (planners, estimators,
    # perception pipelines and controllers that are not stack plugins).
    gated_actions.extend(_algorithm_nodes(algorithm_nodes, use_sim_time, robot_model, robot_config))

    if gated_actions and _launch_value(context, "simulator") != "gazebo":
        # Gate: the sections above start once the simulator has published its
        # first /joint_states (see the note where gated_actions is declared).
        # The timeout keeps a broken backend from hiding the whole stack
        # forever; a late start still runs, just without the race.
        ready_gate = ExecuteProcess(
            cmd=["bash", "-c",
                 "timeout %d ros2 topic echo --once /joint_states "
                 ">/dev/null 2>&1 || true" % SIMULATOR_READY_TIMEOUT],
            name="simulator_ready_gate",
            output="log",
        )
        actions.append(ready_gate)
        actions.append(RegisterEventHandler(
            OnProcessExit(target_action=ready_gate,
                          on_exit=list(gated_actions))))
    else:
        actions.extend(gated_actions)

    rviz_enabled = _auto_bool(
        context,
        "start_rviz",
        _section_enabled(mode_config.get("rviz"), True),
    )
    rviz_config = _resolve_rviz_config(mode_config, _launch_value(context, "rviz_config"))
    if rviz_enabled and rviz_config:
        # Navigation goals are authored in the map frame.  Overriding this
        # RViz config with the robot's base frame makes the occupancy grid
        # move under the cursor and goal poses relative to a moving robot.
        # Other modes keep their root-link fallback for models without a
        # base_footprint frame.
        nav_rviz_arguments = ["-d", rviz_config]
        nav_rviz_frame = ("map" if mode_name == "nav" else
                          "" if robot_free else _rviz_fixed_frame(model_path))
        if nav_rviz_frame:
            nav_rviz_arguments += ["-f", nav_rviz_frame]
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=nav_rviz_arguments,
                output="screen",
                parameters=[{"use_sim_time": _as_bool(use_sim_time, True)}],
            )
        )

    return actions


def generate_launch_description():
    bringup_share = get_package_share_directory("robot_lab_bringup")

    return LaunchDescription([
        DeclareLaunchArgument('marine_slam', default_value='false', description='Experimental real RGB-D RTAB-Map with sensor-only marine odometry'),
        DeclareLaunchArgument('gait_task', default_value='gait', description='Experimental source gait workflow: gait/loc/slam/3d_slam/nav; physical qualification separate'),
        DeclareLaunchArgument('gait_map_yaml', default_value='', description='Saved gait occupancy grid for localization/navigation'),
        DeclareLaunchArgument('gait_database', default_value='', description='Saved gait RTAB-Map database; copied into the new session'),
        DeclareLaunchArgument('gait_localization', default_value='false', description='Localize in the selected gait 3D database'),
        DeclareLaunchArgument('marine_database', default_value='', description='SSD RTAB-Map database to copy into this marine session'),
        DeclareLaunchArgument('marine_localization', default_value='false', description='Localize in the selected saved marine database'),
        DeclareLaunchArgument('enable_joystick', default_value='true',
            description='Start the mode joystick nodes (velocity mux and relay always run). Disable for isolated automated experiments.'),
        DeclareLaunchArgument('enable_native_locomotion', default_value='false',
            description='Explicitly enable an installed exact-model experimental native policy in MuJoCo Display; default passive display remains.'),
        DeclareLaunchArgument('enable_native_articulation', default_value='false',
            description='Explicitly enable bounded authored native position actuators in MuJoCo Display.'),
        DeclareLaunchArgument('implicit_wheels', default_value='false', choices=['true', 'false'],
                              description='Use implicitfast wheel velocity integration on MuJoCo Labbot or Bumperbot'),
        DeclareLaunchArgument('flex_headroom', default_value='false', choices=['true', 'false'],
                              description='Allow 1.05x wall-clock pacing on the private static flex engine'),
        DeclareLaunchArgument('static_flex_engine', default_value='false', choices=['true', 'false'],
                              description='Opt in to the local MuJoCo static mesh experiment'),
        DeclareLaunchArgument('allow_experimental_assets', default_value='false',
                              description='Opt into implemented imported-asset workflows awaiting source requalification'),
        DeclareLaunchArgument('enable_native_mobile', default_value='false',
            description='Explicitly enable native Stretch base and articulation controls in MuJoCo Display.'),
        DeclareLaunchArgument('object_markers',default_value='auto',
            description='Camera object marker binding YAML, auto from selected map, or none. Native mobile controls only.'),
        DeclareLaunchArgument('object_rgbd',default_value='auto',
            description='Aligned RGB-D upright color-box binding YAML, auto from selected map, or none. Native mobile controls only.'),
        DeclareLaunchArgument('native_task', default_value='display',
            description='Explicit experimental native mobile workflow: display/loc/slam/3d_slam/nav; mode stays display to distinguish unqualified candidates.'),
        DeclareLaunchArgument(
            "bhl_enable_policy", default_value="true",
            description="Start the BHL ONNX walking-policy controller in "
                        "MuJoCo localization mode (default true: the "
                        "integrated GUI-drive path). 'false' keeps the "
                        "passive spawn-stance hold with no policy node."),
        DeclareLaunchArgument(
            "bhl_enable_yaw_servo", default_value="auto",
            description="Boost-only closed-loop yaw servo for the BHL "
                        "policy controller: raises the commanded yaw rate "
                        "toward the training limit while the measured body "
                        "yaw rate falls short. auto follows the policy's own "
                        "lab_adapter.yaml, true/false overrides it."),
        DeclareLaunchArgument(
            "bhl_enable_torque_filter", default_value="false",
            description="Opt-in BHL Recoil torque EMA. Uses the pinned motor "
                        "configuration alpha and preserves its 2 kHz time "
                        "constant at the 250 Hz effort-command rate. "
                        "Experimental; matched live A/B did not revive the "
                        "sustained turn."),
        DeclareLaunchArgument(
            "bhl_policy_dir", default_value="auto",
            description="BHL policy directory with configs/policy_humanoid.yaml and its "
                        "checkpoint, e.g. a legged-train export's bhl/ folder; auto uses the "
                        "packaged bhl_firefighter_f3, vendor the vendored upstream checkpoint."),
        DeclareLaunchArgument(
            "bhl_physics_timestep", default_value="0.0",
            description="Optional BHL MuJoCo physics timestep in seconds; "
                        "0.0 preserves the current merged-model default. "
                        "Use 0.0005 for the upstream 2 kHz qualification rate "
                        "as an opt-in experiment."),
        DeclareLaunchArgument(
            "go2_enable_experimental_gait", default_value="false",
            description="Allow unqualified Go2 stepping experiments; the "
                        "measured gait does not yet track forward/reverse commands."),
        DeclareLaunchArgument(
            "go2_policy_path", default_value="",
            description="Optional ONNX Go2 velocity policy ('auto' uses the "
                        "bundled flat-ground model); experimental until "
                        "the model and stop/turn/terrain behavior are qualified."),
        DeclareLaunchArgument(
            "go2_recovery_policy_path", default_value="",
            description="Optional NJU-RLC Go2 get-up ONNX actor ('auto' uses the "
                        "bundled model); requires enable_fall_recovery:=true and "
                        "remains experimental until a live get-up trial passes."),
        DeclareLaunchArgument(
            "go2_reverse_command_map", default_value="feedforward",
            description="Opt-in Go2 reverse observation map: 'feedforward' preserves "
                        "the measured dead-zone compensation; 'inverse' uses the "
                        "R5.2 sweep-fitted candidate and remains experimental."),
        DeclareLaunchArgument(
            "go2_perturbation_force_n", default_value="0.0",
            description="Force pulse on the base of the Go2 or of a robot on a legged policy, in newtons "
                        "(MuJoCo, Isaac, Gazebo); 0.0 disables it."),
        DeclareLaunchArgument(
            "go2_perturbation_start_s", default_value="0.0",
            description="Simulation-time start of the Go2 force pulse in seconds."),
        DeclareLaunchArgument(
            "go2_perturbation_duration_s", default_value="0.0",
            description="Duration of the Go2 force pulse in seconds; 0.0 disables it."),
        DeclareLaunchArgument(
            "go2_perturbation_axis", default_value="1",
            description="World axis of the force pulse: 0=x, 1=y, 2=z."),
        DeclareLaunchArgument(
            "enable_fall_recovery", default_value="false",
            description="Opt-in experimental Go2 re-stand attempt after a "
                        "detected fall; off by default because it is not "
                        "qualified on this plant."),
        DeclareLaunchArgument(
            "fall_recovery_timeout_s", default_value="4.0",
            description="Bounded window for the Go2 re-stand attempt."),
        DeclareLaunchArgument(
            "fall_recovery_start_delay_s", default_value="0.0",
            description="Opt-in zero-effort settling delay before Go2 recovery "
                        "starts; timeout begins after this delay."),
        DeclareLaunchArgument(
            "fall_recovery_gain_scale", default_value="0.5",
            description="Stance gain scale used during the Go2 re-stand attempt."),
        DeclareLaunchArgument(
            "fall_recovery_damping_scale", default_value="0.5",
            description="Stance damping scale used during the Go2 re-stand attempt."),
        DeclareLaunchArgument(
            "fall_recovery_roll_brace_hip_rad", default_value="0.0",
            description="Opt-in lateral hip target [rad] for the roll phase's "
                        "braced pair, mirrored per side and clamped to the hip "
                        "limits. 0.0 is the qualified sagittal-only brace; any "
                        "other value is an unqualified experiment."),
        DeclareLaunchArgument(
            "fall_recovery_roll_free_hip_rad", default_value="0.0",
            description="Opt-in lateral hip target [rad] for the roll phase's "
                        "*other* pair, to separate the support from the moment. "
                        "0.0 (the default) means no splay on that pair."),
        DeclareLaunchArgument(
            "odometry_source", default_value="truth",
            description="EKF odometry input in MuJoCo, PyBullet and Isaac: "
                        "'truth' (the simulator's body twist, the historical "
                        "default) or 'wheels' (wheel odometry from the measured "
                        "joint states, robot_lab_algorithms.wheel_odometry). "
                        "Gazebo always uses its controllers' wheel odometry; "
                        "walking robots use leg odometry."),
        DeclareLaunchArgument(
            "legged_policy", default_value="",
            description="Model-matched rl_sar legged policy (loc mode, "
                        "MuJoCo or Isaac): a provisioned policy name under "
                        "robot_lab_adapter/policies/rl_sar (a1_legged_gym, "
                        "b2_robot_lab, go2_moe_cts (the Go2's default), go2_himloco, "
                        "go2w_robot_lab, g1_robomimic_locomotion) or an "
                        "absolute policy directory. Empty keeps the robot's "
                        "default controller in MuJoCo and selects the "
                        "robot's provisioned policy in Isaac; 'none' turns "
                        "it off. The policy must match robot_model; it "
                        "replaces the passive hold and any effort controller "
                        "on the same joints."),
        DeclareLaunchArgument(
            "spin_in_place", default_value="auto",
            description="Navigation: 'auto' follows robots.yaml no_spin_in_place "
                        "(backends where the default controller cannot turn on "
                        "the spot); 'true' plans in-place rotations and Spin "
                        "recovery anyway, for a controller measured to turn there "
                        "(a trained legged policy); 'false' forces forward arcs."),
        DeclareLaunchArgument(
            "legged_recovery_policy", default_value="",
            description="Get-up policy (name or directory) that takes over from "
                        "legged_policy after a fall and hands back once upright "
                        "(R5.2); without legged_policy it selects the robot's "
                        "provisioned walk. Empty: a fall latches SAFE_STOP."),
        DeclareLaunchArgument(
            "legged_policy_fall_tilt_rad", default_value="1.0",
            description="Trunk tilt [rad] beyond which the legged policy "
                        "controller latches safe-stop and stands."),
        DeclareLaunchArgument(
            "legged_policy_pd_armature", default_value="0.01",
            description="Joint armature added for the legged policy's PD "
                        "joints that have none in the model."),
        DeclareLaunchArgument(
            "mujoco_sticking_contacts", default_value="",
            description="MuJoCo: true or false, contacts that hold a legged policy's feet on a "
                        "slope; empty uses robots.yaml mujoco_sticking_contacts (default false)."),
        DeclareLaunchArgument(
            "isaac_legged_pd_armature", default_value="",
            description="Isaac: armature for the legged policy's PD joints; "
                        "empty uses robots.yaml isaac_pd_joint_armature (default 0)."),
        DeclareLaunchArgument(
            "isaac_legged_pd_actuator", default_value="",
            description="Isaac: legged policy actuator (implicit or dc_motor); empty uses "
                        "robots.yaml isaac_pd_actuator (default implicit)."),
        DeclareLaunchArgument(
            "isaac_render_subframes", default_value="1",
            description="Isaac: renders per camera frame (RTX accumulation)."),
        DeclareLaunchArgument(
            "isaac_app_settings", default_value="",
            description="Isaac: SimulationApp start-up settings as JSON (renderer, anti_aliasing, denoiser)."),
        DeclareLaunchArgument(
            "isaac_rtx_settings", default_value="",
            description="Isaac: RTX renderer settings as JSON."),
        DeclareLaunchArgument(
            "isaac_ground_material", default_value="",
            description="Isaac: floor material JSON for a legged policy robot; "
                        "empty uses robots.yaml isaac_ground_material (default: PhysX's)."),
        DeclareLaunchArgument('arm_control', default_value='auto',
                              description='Native arm controller: auto, none or panda'),
        DeclareLaunchArgument('px4_vehicle', default_value='x500',
                              description="PX4 airframe: x500 or x500_depth (upstream OakD-Lite RGB-D variant)"),
        DeclareLaunchArgument('aerial_mapping', default_value='none',
                              description="Drone 3D mapping in mode:=flight: none or rtabmap (needs x500_depth)"),
        DeclareLaunchArgument('aerial_obstacles', default_value='none',
                              description='Experimental route occupancy: none or mapped_depth (needs RGB-D RTAB-Map Flight)'),
        DeclareLaunchArgument('aerial_map_database', default_value='',
                              description="Saved aerial RTAB-Map database to localize in; empty starts a new map"),
        DeclareLaunchArgument('arm_planning', default_value='auto',
                              description='Arm collision planning: auto, none, moveit (Panda), native_moveit (experimental fixed native arms)'),
        DeclareLaunchArgument('grasp_fixture', default_value='false',
                             description='Add a physical Panda object/pedestal for grasp trials'),
        DeclareLaunchArgument("sim_seed", default_value="",
                              description="R7: seed the simulator's own random generator (Gazebo sensor noise)"),
        DeclareLaunchArgument("actor_collisions", default_value="false",
                              description="R6.2: scripted actors push robots (Gazebo collision bodies; MuJoCo/PyBullet/Isaac actor bodies, which sensors always see)"),
        DeclareLaunchArgument("localization_relocalize", default_value="false",
                              description="V9: the localization health monitor relocalizes AMCL when its score stays degraded"),
        DeclareLaunchArgument("amcl_recovery", default_value="false",
                              description="AMCL random-particle recovery when the scan likelihood drops"),
        DeclareLaunchArgument("localization_health", default_value="false",
                              description="Scan-to-map agreement monitor on /localization/health"),
        DeclareLaunchArgument("sensor_faults", default_value="",
                              description="R6.2 scenario YAML: seeded faults relayed onto live sensor topics"),
        DeclareLaunchArgument("display_hold", default_value="auto",
                              description="Hold the joints of robots without drive wheels or "
                                          "their own controllers at their spawn pose (PyBullet, "
                                          "MuJoCo, Isaac; Gazebo in display); false enables free physics."),
        DeclareLaunchArgument(
            "steering_mode",
            default_value="",
            description="Four-wheel-steer pattern override (R5.6): ackermann, "
                        "in_phase, crab, pivot or swerve.  Empty keeps robots.yaml."),
        DeclareLaunchArgument(
            "mode",
            default_value="nav",
            description="Bringup mode from sim_modes.yaml. 'nave' is accepted as an alias for nav.",
        ),
        DeclareLaunchArgument(
            "global_planner_plugin",
            default_value="auto",
            description="Global planner plugin forwarded to the navigation "
                        "stack. 'auto' uses the global_planning selection.",
        ),
        DeclareLaunchArgument(
            "local_planner_plugin",
            default_value="auto",
            description="Local planner plugin forwarded to the navigation "
                        "stack. 'auto' uses the local_planning selection.",
        ),
        DeclareLaunchArgument(
            "map_name",
            default_value="celisca_floor_1",
            description="Map profile name from sim_maps.yaml, or 'none' to "
                        "display a robot without a world (display mode only).",
        ),
        DeclareLaunchArgument(
            "sim_modes_config",
            default_value=os.path.join(bringup_share, "config", "sim_modes.yaml"),
            description="YAML file defining mode-specific simulator, stack, and RViz behavior.",
        ),
        DeclareLaunchArgument(
            "sim_maps_config",
            default_value=os.path.join(bringup_share, "config", "sim_maps.yaml"),
            description="YAML file defining map-specific Gazebo, spawn, and localization defaults.",
        ),
        DeclareLaunchArgument(
            "sim_robots_config",
            default_value=os.path.join(get_package_share_directory("robot_lab_robots"), "config", "robots.yaml"),
            description="YAML file defining robot model profiles.",
        ),
        DeclareLaunchArgument(
            "robot_model",
            default_value="bumperbot",
            description="Robot profile name from robots/config/robots.yaml, "
                        "or 'none' to display a world without a robot "
                        "(display mode only).",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Use simulation clock.",
        ),
        DeclareLaunchArgument(
            "simulator",
            default_value="gazebo",
            choices=["gazebo", "isaac", "pybullet", "mujoco"],
            description="Which physics simulator backend to use.",
        ),
        DeclareLaunchArgument(
            "gui",
            default_value="auto",
            choices=["auto", "true", "false"],
            description="Simulator GUI mode. 'auto' enables GUI if DISPLAY is set, 'true' forces GUI, 'false' forces headless.",
        ),
        DeclareLaunchArgument(
            "algorithm",
            default_value="auto",
            description="Deprecated single-algorithm selector. Prefer the "
                        "per-category arguments below; when set it fills the "
                        "first selectable category of the mode.",
        ),
    ] + [
        DeclareLaunchArgument(
            category,
            default_value="auto",
            description="Algorithm for the '%s' category. 'auto' uses the "
                        "mode's default_algorithm from sim_modes.yaml, "
                        "'none' switches the stage off." % category,
        )
        for category in ALGORITHM_CATEGORIES
    ] + [
        DeclareLaunchArgument(
            "start_gazebo",
            default_value="auto",
            choices=["auto", "true", "false"],
            description="Override whether the physics simulator starts. 'auto' uses sim_modes.yaml.",
        ),
        DeclareLaunchArgument(
            "start_rviz",
            default_value="auto",
            choices=["auto", "true", "false"],
            description="Override whether RViz starts. 'auto' uses sim_modes.yaml.",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value="auto",
            description="Full RViz config path override. 'auto' uses sim_modes.yaml.",
        ),
        DeclareLaunchArgument(
            "world_package",
            default_value="auto",
            description="Gazebo world package override. 'auto' uses sim_maps.yaml.",
        ),
        DeclareLaunchArgument(
            "world_name",
            default_value="auto",
            description="Gazebo world name override. 'auto' uses sim_maps.yaml.",
        ),
        DeclareLaunchArgument(
            "world_path",
            default_value="auto",
            description="Full Gazebo world path override. 'auto' uses sim_maps.yaml.",
        ),
        DeclareLaunchArgument(
            "map_yaml",
            default_value="auto",
            description="Full Nav2 map YAML path override. 'auto' uses sim_maps.yaml.",
        ),
        DeclareLaunchArgument(
            "robot_package",
            default_value="auto",
            description="Package containing the robot URDF/xacro file. 'auto' uses robot_model.",
        ),
        DeclareLaunchArgument(
            "robot_xacro",
            default_value="auto",
            description="Robot URDF/xacro path relative to robot_package. 'auto' uses robot_model.",
        ),
        DeclareLaunchArgument(
            "robot_name",
            default_value="auto",
            description="Name for the spawned robot in Gazebo. 'auto' uses robot_model.",
        ),
        DeclareLaunchArgument(
            "spawn_x",
            default_value="auto",
            description="Initial robot spawn x coordinate. 'auto' uses sim_maps.yaml.",
        ),
        DeclareLaunchArgument(
            "spawn_y",
            default_value="auto",
            description="Initial robot spawn y coordinate. 'auto' uses sim_maps.yaml.",
        ),
        DeclareLaunchArgument(
            "spawn_z",
            default_value="auto",
            description="Initial robot spawn z coordinate. 'auto' uses sim_maps.yaml.",
        ),
        DeclareLaunchArgument(
            "spawn_ground_z",
            default_value="auto",
            description="Ground height under the spawn (m); the robot's collision geometry is "
                        "cleared above it. 'auto' uses sim_maps.yaml (spawn.ground_z, else 0).",
        ),
        DeclareLaunchArgument(
            "terrain_footprint_clearing", default_value="true",
            choices=["true", "false"],
            description="Navigation on generated terrain: true frees the costmap cells under "
                        "the robot, so that it can leave a blocked slope it drifted onto"),
        DeclareLaunchArgument(
            "terrain_localization",
            default_value="auto",
            description="On generated terrain in loc/nav modes: auto localizes on the known surface (map -> odom; "
                        "AMCL reports only) and drops planar-scan ground returns before the costmaps; filter only "
                        "drops them (AMCL localizes); false leaves the scan and AMCL as on any map.",
        ),
        DeclareLaunchArgument(
            "spawn_yaw",
            default_value="auto",
            description="Initial robot spawn yaw. 'auto' uses sim_maps.yaml.",
        ),
        DeclareLaunchArgument(
            "spawn_pitch",
            default_value="0.0",
            description="Initial spawn pitch (rad) about body y. Nonzero places "
                        "a settled fallen pose for get-up tests (not PyBullet).",
        ),
        DeclareLaunchArgument(
            "spawn_roll",
            default_value="0.0",
            description="Initial spawn roll (rad) about body x. Nonzero places "
                        "a settled fallen pose for get-up tests (not PyBullet).",
        ),
        DeclareLaunchArgument(
            "initial_pose_x",
            default_value="auto",
            description="AMCL initial pose x. 'auto' uses sim_maps.yaml.",
        ),
        DeclareLaunchArgument(
            "initial_pose_y",
            default_value="auto",
            description="AMCL initial pose y. 'auto' uses sim_maps.yaml.",
        ),
        DeclareLaunchArgument(
            "initial_pose_yaw",
            default_value="auto",
            description="AMCL initial pose yaw. 'auto' uses sim_maps.yaml.",
        ),
        DeclareLaunchArgument(
            "rgb_topic",
            default_value="auto",
            description="RTAB-Map RGB image topic override for mode:=3d_slam.",
        ),
        DeclareLaunchArgument(
            "depth_topic",
            default_value="auto",
            description="RTAB-Map depth image topic override for mode:=3d_slam.",
        ),
        DeclareLaunchArgument(
            "camera_info_topic",
            default_value="auto",
            description="RTAB-Map camera info topic override for mode:=3d_slam.",
        ),
        DeclareLaunchArgument(
            "odom_topic",
            default_value="auto",
            description="RTAB-Map odometry topic override for mode:=3d_slam.",
        ),
        DeclareLaunchArgument(
            "rtabmap_frame_id",
            default_value="auto",
            description="RTAB-Map robot base frame override for mode:=3d_slam.",
        ),
        DeclareLaunchArgument(
            "rtabmap_map_frame_id",
            default_value="auto",
            description="RTAB-Map map frame override for mode:=3d_slam.",
        ),
        DeclareLaunchArgument(
            "rtabmap_config",
            default_value="auto",
            description="RTAB-Map config YAML override for mode:=3d_slam.",
        ),
        DeclareLaunchArgument(
            "rtabmap_database_path",
            default_value="auto",
            description="RTAB-Map database path override for mode:=3d_slam.",
        ),
        DeclareLaunchArgument(
            "delete_db_on_start",
            default_value="true",
            choices=["true", "false"],
            description="Clear the RTAB-Map database when starting mode:=3d_slam.",
        ),
        DeclareLaunchArgument(
            "start_visual_odometry",
            default_value="auto",
            choices=["auto", "true", "false"],
            description="Use RTAB-Map RGB-D odometry in mode:=3d_slam.",
        ),
        DeclareLaunchArgument(
            "start_rtabmap_viz",
            default_value="auto",
            choices=["auto", "true", "false"],
            description="Start RTAB-Map's native GUI in mode:=3d_slam.",
        ),
        OpaqueFunction(function=_build_simulation_actions),
    ])
