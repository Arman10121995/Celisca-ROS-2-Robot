"""Apply the terrain scan filter wiring to simulated_robot.launch.py atomically (compile-checked first)."""
import os
import py_compile
import sys
import tempfile

path = sys.argv[1]
text = open(path, encoding='utf-8').read()
edits = [
    ("""from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)""",
     """from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)"""),
    ("from launch_ros.actions import Node\n", "from launch_ros.actions import Node, SetRemap\n"),
    ("""def _section_enabled(section, default=False):""",
     '''def _terrain_scan_manifest(context, map_config, mode_config):
    """The generated terrain's manifest when its ground-return scan filter runs, else ''.

    On a generated terrain a planar scan hits the hills, and AMCL and the
    costmaps read those returns as walls (V4, 2026-12-18).  'auto' filters on
    generated terrain in the modes that localize on its map.
    """
    choice = _launch_value(context, "terrain_scan_filter").strip().lower()
    if choice not in ("auto", "true", "false"):
        raise ValueError("terrain_scan_filter must be auto, true or false")
    manifest = str((map_config.get("terrain") or {}).get("manifest") or "")
    if choice == "false" or not _section_enabled(mode_config.get("global_localization")):
        return ""
    if choice == "true" and not manifest:
        raise ValueError("terrain_scan_filter:=true needs a generated terrain map (terrain.manifest)")
    return manifest


def _section_enabled(section, default=False):'''),
    ("""    spawn_ground_z = float(_config_value(context, "spawn_ground_z", spawn_config.get("ground_z", "0.0")))
""",
     """    spawn_ground_z = float(_config_value(context, "spawn_ground_z", spawn_config.get("ground_z", "0.0")))
    terrain_scan_manifest = "" if map_free else _terrain_scan_manifest(context, map_config, mode_config)
"""),
    ("""                    **drive_args,
                }.items(),
            )
        )
        # Mobile manipulators with a pick_place description fetch with Nav2
""",
     """                    **drive_args,
                }.items(),
            )
        )
        if terrain_scan_manifest:
            # The simulator's scan is renamed; terrain_scan_filter republishes /scan without ground returns.
            actions[-1] = GroupAction([SetRemap(src="/scan", dst="/scan_raw"), actions[-1]], scoped=True)
        # Mobile manipulators with a pick_place description fetch with Nav2
"""),
    ("""    if _section_enabled(mode_config.get("global_localization")):
        gated_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(localization_share, "global_localization.launch.py")),""",
     """    if terrain_scan_manifest:
        gated_actions.append(Node(
            package="robot_lab_algorithms",
            executable="terrain_scan_filter",
            output="screen",
            parameters=[{
                "use_sim_time": _as_bool(use_sim_time, True),
                "terrain_manifest": terrain_scan_manifest,
                "base_frame": base_frame,
                # Walking robots rest on their feet; others on their base frame.
                "robot_description": _xacro_urdf(model_path) if legged_active else "",
                "initial_pose": [float(initial_pose_x), float(initial_pose_y), float(initial_pose_yaw)],
            }],
        ))

    if _section_enabled(mode_config.get("global_localization")):
        gated_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(_launch_file(localization_share, "global_localization.launch.py")),"""),
    ("""        DeclareLaunchArgument(
            "spawn_yaw",
            default_value="auto",""",
     """        DeclareLaunchArgument(
            "terrain_scan_filter",
            default_value="auto",
            description="Drop planar-scan returns that hit a generated terrain's known surface before "
                        "localization and costmaps (auto: on generated terrain in loc/nav modes; true; false).",
        ),
        DeclareLaunchArgument(
            "spawn_yaw",
            default_value="auto","""),
]
for old, new in edits:
    if text.count(old) != 1:
        sys.exit('anchor not unique (%d): %r' % (text.count(old), old[:80]))
    text = text.replace(old, new)
handle, temp = tempfile.mkstemp(dir=os.path.dirname(path), suffix='.py')
with os.fdopen(handle, 'w', encoding='utf-8') as stream:
    stream.write(text)
py_compile.compile(temp, doraise=True)
os.chmod(temp, os.stat(path).st_mode)
os.replace(temp, path)
print('patched', path)
