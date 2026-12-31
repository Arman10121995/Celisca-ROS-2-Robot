"""Isaac Sim robot spawner node (ROS 2 side).

The node does not run Isaac Sim in-process: ``rclpy`` on ROS 2 Humble is
Python-3.10-only while ``isaacsim`` >= 5.0 requires Python 3.12.  Instead
it spawns :mod:`robot_lab_isaac.isaac_runtime` under the dedicated Isaac
Sim virtual environment (parameter ``isaac_python``) and exchanges
clock/state/commands over a JSON event FIFO plus stdin commands.  The
node publishes the ROS 2 topic contract (joint_states, odom, imu, scan,
RGB-D, clock) and forwards /cmd_vel to the runtime child.

If the Isaac Sim python environment is missing or the child fails, the
node logs a clear message and the rest of the launch graph continues in
offline mode.

.. note::
    Isaac Sim aarch64 builds are officially supported by NVIDIA only on
    DGX Spark systems.  On Jetson (AGX Orin) the wheel installs but Kit
    may abort during startup ("Cannot calculate frequency: TSC ran
    backwards").  In that case the node falls back to offline mode.
"""
import base64
import hashlib
import json
import math
import os
import queue
import re
import signal
import struct
import subprocess
import tempfile
import threading
import time
import xml.etree.ElementTree as ET

import rclpy

from robot_lab_utils.drive_kinematics import drive_from_config, parse_drive_config
from robot_lab_utils.skid_steer import steer_force_limit
from robot_lab_utils.process_lifetime import exit_with_parent
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, Quaternion, TransformStamped, Twist, Vector3
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock as RosClock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

import numpy as np

# Rate at which a car's wheel and steering targets are sent to the runtime.
_DRIVE_RATE = 50.0

from robot_lab_utils import camera_model
from robot_lab_utils.camera_msgs import camera_info_msg, image_msg
from robot_lab_utils.ros_frames import publish_fallback_scan_frame
from robot_lab_utils.sim_frames import (
    PoseTwist, body_odometry, mounted_sensor_offsets, relative_frame, urdf_link_frames)

# TF is published by the EKF (odom→base_footprint), not by the simulator spawner.

# Portable default: the Isaac python path may be supplied per host via the
# ISAAC_PYTHON environment variable (or the ``isaac_python`` parameter by
# launch files)). Empty default => offline mode (R1.1/R1.2: no
# host-specific absolute paths in source.).
def _default_isaac_python():
    """Interpreter to run the Isaac runtime child with.

    ISAAC_PYTHON still wins; when it is unset a local Isaac Sim installation
    is detected, so a host that has Isaac installed can select it in the GUI
    without exporting anything first.
    """
    try:
        from robot_lab_utils.isaac_env import find_isaac_python
    except ImportError:  # pragma: no cover - robot_lab_utils always present
        return os.environ.get("ISAAC_PYTHON", "")
    return find_isaac_python()


_DEFAULT_ISAAC_PY = _default_isaac_python()


def _scale_position_drives(config):
    """Scale selected Isaac position servos without changing source effort limits."""
    for name, scale in config.get('isaac_position_gain_scale', {}).items():
        spec = config['joints'].get(name)
        if (not spec or spec['mode'] != 'position' or type(scale) not in (int, float)
                or not .1 <= scale <= 10.):
            raise ValueError(f'Invalid Isaac position drive scale for {name}')
        spec['kp'] *= scale
        spec['kd'] *= math.sqrt(scale)


def _scale_rate_drives(config):
    """Stiffen selected Isaac speed servos; PhysX drives stay stable where MuJoCo needs the softer gain."""
    for name, scale in config.get('isaac_rate_damping_scale', {}).items():
        spec = config['joints'].get(name)
        if (not spec or spec['mode'] != 'velocity' or type(scale) not in (int, float)
                or not .1 <= scale <= 20.):
            raise ValueError(f'Invalid Isaac rate drive scale for {name}')
        spec['kd'] *= scale


class _RateBrake:
    """Brake zero-speed creep and overshoot of a commanded roll trajectory.

    Only explicitly selected velocity channels on a fixed mount participate.
    A command revocation or stale feedback discards every previous anchor.
    """
    def __init__(self, config):
        self.anchors = {}
        self.limits = {}
        for name in config.get('isaac_zero_rate_brake', ()):
            joint = config['joints'].get(name, {})
            if config.get('fixed_base') is not True or joint.get('mode') != 'velocity':
                raise ValueError(f'Invalid Isaac fixed-base rate brake for {name}')
            self.limits[name] = min(.10, float(joint['max_velocity']))

    def apply(self, rates, positions, enabled, dt=0.):
        for name, limit in self.limits.items():
            value, request = positions.get(name), rates.get(name)
            if (not enabled or request is None or value is None or not math.isfinite(value)
                    or not math.isfinite(request) or not 0. <= dt <= .25):
                self.anchors.pop(name, None)
                continue
            anchor, previous = self.anchors.get(name, (value, None))
            if request != previous:
                anchor = value
            else:
                anchor += dt * request
            error = math.remainder(anchor - value, math.tau)
            gain = 12. if request else 6.
            if request:
                # The unloaded forearm can outrun its speed drive under
                # gravity. Brake only the excess travel, never accelerate
                # a lagging axis or store a trajectory to catch up later.
                cap = min(limit, .25 * abs(request))
                excess = max(0., min(cap / gain, -math.copysign(1., request) * error))
                error = -math.copysign(excess, request)
            self.anchors[name] = (value + error, request)
            rates[name] = request + max(-limit, min(limit, gain * error))


def _isaac_joint_armature(config, urdf):
    """Declared PhysX joint armature for configured articulation joints and their coupled followers, as
    mujoco_joint_armature: at most 0.01 kg m^2 on a rotary joint, and 1 kg on a slide (the UMI fingers' source
    0.1 kg, 2026-12-23)."""
    armature = config.get('isaac_joint_armature', {})
    if not isinstance(armature, dict):
        raise ValueError('isaac_joint_armature must map configured joints to values')
    names = {*config['joints'], *config.get('couplings', {})}
    slides = {joint.get('name') for joint in ET.fromstring(urdf).findall('joint') if joint.get('type') == 'prismatic'}
    for name, value in armature.items():
        if (name not in names or type(value) not in (int, float) or not math.isfinite(value)
                or not 0. <= value <= (1. if name in slides else .01)):
            raise ValueError(f'Invalid Isaac joint armature for {name}')
    return {name: float(value) for name, value in armature.items()}


class PolicyTargets:
    """Latest learned-policy joint targets, falling back to the default pose.

    ``config`` is the PD bridge config (robot_lab_adapter.legged_policy
    .mujoco_pd_config): joint names, per-joint position/velocity mode, gains,
    torque limits, the default targets and a command timeout in simulated
    seconds.  The Isaac runtime applies the targets through PhysX drives that
    carry the policy's own gains.
    """

    def __init__(self, config):
        if isinstance(config, str):
            config = json.loads(config)
        self.config = config
        self.names = list(config['joints'])
        self.mode = list(config.get('mode', ['position'] * len(self.names)))
        self.default = [float(v) for v in config['default']]
        self.timeout = float(config.get('timeout_s', 0.5))
        count = len(self.names)
        for key in ('kp', 'kd', 'torque_limit', 'default'):
            values = config.get(key)
            if values is None or len(values) != count or not all(math.isfinite(float(v)) for v in values):
                raise ValueError('joint_pd_config %s must have %d finite values' % (key, count))
        if not count or len(set(self.names)) != count or len(self.mode) != count \
                or any(m not in ('position', 'velocity') for m in self.mode):
            raise ValueError('joint_pd_config needs unique joints with a position/velocity mode each')
        if not (self.timeout > 0 and math.isfinite(self.timeout)):
            raise ValueError('joint_pd_config timeout_s must be positive')
        self.values, self.stamp = None, None

    def receive(self, values, sim_time):
        values = [float(v) for v in values]
        if len(values) != len(self.names) or not all(math.isfinite(v) for v in values):
            return False
        self.values, self.stamp = values, sim_time
        return True

    def targets(self, sim_time):
        """Runtime joint_targets: the latest command, else the default pose."""
        fresh = (self.values is not None and self.stamp is not None and sim_time is not None
                 and sim_time - self.stamp <= self.timeout)
        values = self.values if fresh else self.default
        targets = {'position': {}, 'velocity': {}}
        for name, mode, value in zip(self.names, self.mode, values):
            targets[mode][name] = value
        return targets


def _xacro_to_urdf(xacro_path):
    result = subprocess.run(
        ["xacro", xacro_path], capture_output=True, text=True, timeout=30,
    )
    if result.returncode != 0:
        raise RuntimeError("xacro failed: %s" % result.stderr[:500])
    return result.stdout


def _rewrite_package_uris(text, pkg_map):
    def _repl(m):
        pkg, rest = m.group(1), m.group(2)
        base = pkg_map.get(pkg, "")
        return ("file://" + os.path.join(base, rest)) if base else m.group(0)
    return re.sub(r"package://([^/]+)/(.+?)(?=[\"'\s<]|$)", _repl, text)


def _strip_gazebo_tags(urdf_text):
    for tag in ("ros2_control", "transmission", "gazebo"):
        urdf_text = re.sub(
            r"<%s[^>]*>.*?</%s>" % (tag, tag), "", urdf_text, flags=re.DOTALL
        )
    return urdf_text


def _absolutize_mesh_paths(urdf_text, base_dir):
    """Anchor relative mesh names (Unitree's ``meshes/pelvis.STL``) to the model's directory.

    The import copy is written to a temporary directory, where they name nothing
    and the link is left without its shape.
    """
    def _repl(m):
        path = m.group(2)
        if not path or os.path.isabs(path) or re.match(r"[a-z]+://", path):
            return m.group(0)
        return m.group(1) + os.path.normpath(os.path.join(base_dir, path)) + m.group(3)
    return re.sub(r'(<mesh\b[^>]*?\bfilename=")([^"]*)(")', _repl, urdf_text)


def _portable_description(urdf_text, packages, base_dir=""):
    # Passive physics lives in Gazebo extensions too. Extract it before the
    # SDK import derivative removes ROS/Gazebo plugins and sensor declarations.
    from robot_lab_utils.urdf_inertia import isaac_source_mass
    from robot_lab_utils.urdf_springs import joint_springs
    springs = joint_springs(urdf_text)
    if base_dir:
        urdf_text = _absolutize_mesh_paths(urdf_text, base_dir)
    # PhysX invents a mass for a link with shapes but no <inertial>.
    return isaac_source_mass(_strip_gazebo_tags(_rewrite_package_uris(urdf_text, packages))), springs


def _usd_names(urdf_text, joints):
    """The description with names USD accepts, and {source name: that name}.

    A prim name has only letters, digits and underscores and does not start
    with a digit. The importer renames other links and joints by itself, and
    the runtime then misses the joints it has to drive (R2: r2/neck/joint1).
    A description whose controlled joints have accepted names is not changed.
    """
    if all(re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name) for name in joints):
        return urdf_text, {}
    root = ET.fromstring(urdf_text)
    names = {}
    for tag in ("link", "joint"):
        sources = [element.get("name", "") for element in root.findall(tag)]
        safe = {name: re.sub(r"^(?=[0-9])", "_", re.sub(r"[^A-Za-z0-9_]", "_", name)) for name in sources}
        if len(set(safe.values())) != len(set(sources)):
            raise ValueError("Two %ss of the description get the same USD name" % tag)
        names.update((name, new) for name, new in safe.items() if new != name)
    for element in root.findall("link") + root.findall("joint"):
        element.set("name", names.get(element.get("name", ""), element.get("name", "")))
        for tag, key in (("parent", "link"), ("child", "link"), ("mimic", "joint")):
            reference = element.find(tag)
            if reference is not None and element.tag == "joint":
                reference.set(key, names.get(reference.get(key), reference.get(key)))
    return ET.tostring(root, encoding="unicode"), names


def _box_collisions(config, urdf, names):
    """The import copy with the links of ``isaac_box_collisions`` colliding as their bounding boxes.

    PhysX cooks a mesh to a convex hull of at most 64 vertices. A rounded finger
    has far more (the YuMi 588), so its flat pad loses its corners and the part
    slides and turns in the hand (2026-12-31).
    """
    links = config.get('isaac_box_collisions', [])
    if not isinstance(links, list) or not all(isinstance(name, str) for name in links):
        raise ValueError('isaac_box_collisions must list link names')
    from robot_lab_utils.gazebo_display import box_collisions
    return box_collisions(urdf, [names.get(name, name) for name in links],
                          lambda uri: uri[7:] if uri.startswith('file://') else uri)


def _renamed(value, names):
    """A JSON value with every key and string that is in ``names`` replaced."""
    if not names:
        return value
    if isinstance(value, dict):
        return {names.get(key, key): _renamed(item, names) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_renamed(item, names) for item in value]
    return names.get(value, value) if isinstance(value, str) else value


def _world_camera_pose(node, workcell):
    """Use one calibrated transform for both the USD mount and ROS TF."""
    from tf2_ros import StaticTransformBroadcaster

    pose = np.asarray(json.loads(workcell), dtype=float)
    if pose.shape != (7,) or not np.isfinite(pose).all() or not np.isclose(np.linalg.norm(pose[3:]), 1.):
        raise ValueError('Workcell camera needs an XYZ position and a unit WXYZ optical quaternion')
    px, py, pz, w, x, y, z = pose.tolist()
    optical = TransformStamped()
    optical.header.frame_id = 'world'
    optical.child_frame_id = camera_model.WORKCELL_RGBD_FRAME
    optical.transform.translation = Vector3(x=px, y=py, z=pz)
    optical.transform.rotation = Quaternion(w=w, x=x, y=y, z=z)
    node._workcell_camera_tf = StaticTransformBroadcaster(node)
    node._workcell_camera_tf.sendTransform(optical)
    return pose.tolist()


def decode_rgbd_event(event):
    """``(t, rgb, depth)`` arrays from a runtime ``rgbd`` event.

    The runtime sends RGB uint8 and float32 depth as base64 of raw bytes.
    """
    width, height = int(event["width"]), int(event["height"])
    rgb = np.frombuffer(base64.b64decode(event["rgb"]), dtype=np.uint8)
    depth = np.frombuffer(base64.b64decode(event["depth"]), dtype="<f4")
    return (float(event.get("t", 0.0)), rgb.reshape(height, width, 3),
            depth.reshape(height, width).astype(np.float32))


def _write_binary_stl(vertices, faces, path):
    """Write a triangle soup as binary STL, the format the Isaac runtime reads."""
    vertices = np.asarray(vertices, dtype=float)
    triangles = vertices[np.asarray(faces, dtype=int)]
    normals = np.cross(triangles[:, 1] - triangles[:, 0],
                       triangles[:, 2] - triangles[:, 0])
    lengths = np.linalg.norm(normals, axis=1)
    lengths[lengths == 0.0] = 1.0
    normals = normals / lengths[:, None]
    with open(path, "wb") as handle:
        handle.write(b"\0" * 80)
        handle.write(struct.pack("<I", len(triangles)))
        for index in range(len(triangles)):
            handle.write(struct.pack("<3f", *normals[index]))
            for corner in triangles[index]:
                handle.write(struct.pack("<3f", *corner))
            handle.write(struct.pack("<H", 0))
    return path


# A ready runtime sends a state event every physics step, even far below
# real time (the octopod ran at 0.05x).  Twice in 387 recorded launches
# (2026-10-19, 2026-12-06) it reported ready and never stepped, and the stack
# waited 600 s for odometry with no error.
RUNTIME_STALL_S = 30.0


def runtime_stall_seconds(ready_wall, feedback_wall, now, limit=RUNTIME_STALL_S):
    """Seconds without a physics state since readiness, once beyond *limit*; else None."""
    if ready_wall is None:
        return None
    since = now - max(ready_wall, feedback_wall)
    return since if since > limit else None


def _group_alive(pgid):
    """True while any process remains in process group *pgid*."""
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def _terminate_runtime(proc, graceful_timeout=2.0, term_timeout=2.0,
                       kill_timeout=5.0):
    """Stop the Isaac runtime and every process it started.

    The runtime is started through Isaac's ``python.sh``, which runs the real
    interpreter as a child instead of ``exec``-ing it.  Killing only
    ``proc`` therefore killed the shell wrapper and orphaned Kit (~11 GB and
    the GPU).  The runtime is started in its own session, so the whole
    process group can be signalled.

    Escalation is graceful (stdin EOF lets the runtime close Kit) ->
    SIGTERM -> SIGKILL, and the first two stages together stay below
    ros2 launch's own SIGINT->SIGTERM escalation, so the spawner finishes
    cleaning up before launch starts killing it.

    Returns how the group ended: "not-running", "graceful", "sigterm",
    "sigkill" or "unkillable".
    """
    if proc is None:
        return "not-running"
    pgid = proc.pid  # start_new_session=True makes the runtime a group leader
    if proc.poll() is not None and not _group_alive(pgid):
        return "not-running"

    def wait_for_group(timeout):
        deadline = time.monotonic() + timeout
        while True:
            proc.poll()  # reap the leader so it does not linger as a zombie
            if not _group_alive(pgid):
                return True
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.05)

    try:
        if proc.stdin is not None:
            proc.stdin.close()
    except Exception:
        pass
    if wait_for_group(graceful_timeout):
        return "graceful"
    for sig, timeout, outcome in ((signal.SIGTERM, term_timeout, "sigterm"),
                                  (signal.SIGKILL, kill_timeout, "sigkill")):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            return outcome
        except PermissionError:
            pass
        if wait_for_group(timeout):
            return outcome
    return "unkillable"


class IsaacSpawner(Node):
    """Spawn robot + map into Isaac Sim via the runtime child process."""

    def __init__(self):
        super().__init__("isaac_spawner")
        self.declare_parameter("world_stage", "")
        self.declare_parameter("world_path", "")
        # Scripted <actor>s move as kinematic bodies; they push the robot only with this.
        self.declare_parameter("actor_collisions", False)
        self.declare_parameter("robot_name", "bumperbot")
        self.declare_parameter("robot_package", "robot_lab_robots")
        self.declare_parameter("robot_xacro", "")
        self.declare_parameter("model", "")
        self.declare_parameter("spawn_x", 0.0)
        self.declare_parameter("spawn_y", 0.0)
        self.declare_parameter("spawn_z", 0.0)
        self.declare_parameter("spawn_yaw", 0.0)
        # A placed fallen pose and one force pulse on the root body along a
        # world axis (get-up tests), as on MuJoCo.
        self.declare_parameter("spawn_pitch", 0.0)
        self.declare_parameter("spawn_roll", 0.0)
        self.declare_parameter("perturbation_force_n", 0.0)
        self.declare_parameter("perturbation_start_s", 0.0)
        self.declare_parameter("perturbation_duration_s", 0.0)
        self.declare_parameter("perturbation_axis", 1)
        self.declare_parameter("gui", True)
        self.declare_parameter("hold_position", "false")
        # Learned-policy PD bridge (robot_lab_adapter.legged_policy): JSON
        # config, empty when the robot has no policy.  Legged policies need
        # their training physics rate rather than the wheeled 60 Hz.
        self.declare_parameter("joint_pd_config", "")
        self.declare_parameter('gait_probe_config','')
        self.declare_parameter('gait_floor_reference','')
        self.declare_parameter("physics_rate", 60.0)
        # Rotor inertia for the policy's PD joints that have none (the MuJoCo
        # bridge adds 0.01); 0 keeps PhysX's massless drives.
        self.declare_parameter("pd_joint_armature", 0.0)
        # Contact material for the floor (JSON: static_friction,
        # dynamic_friction, restitution); empty keeps PhysX's defaults.
        self.declare_parameter("ground_material", "")
        # Camera rendering: renders per camera frame, and RTX settings as
        # JSON ({"/rtx/post/aa/op": 2, ...}); 1 and empty keep the defaults.
        self.declare_parameter("render_subframes", 1)
        # Legged policy actuator model: "implicit" PhysX drives, or
        # "dc_motor" explicit PD through Isaac Lab's torque-speed limits.
        self.declare_parameter("pd_actuator", "implicit")
        self.declare_parameter("rtx_settings", "")
        # SimulationApp start-up settings as JSON ({"anti_aliasing": 2, ...}).
        self.declare_parameter("app_settings", "")
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("isaac_python", _DEFAULT_ISAAC_PY)
        self.declare_parameter("left_wheel_joint", "wheel_left_joint")
        self.declare_parameter("right_wheel_joint", "wheel_right_joint")
        # Same differential-drive geometry parameters as the PyBullet and
        # MuJoCo spawners, so /cmd_vel means the same thing in every backend.
        self.declare_parameter("wheel_radius", 0.033)
        self.declare_parameter("wheel_separation", 0.17)
        # The robot's whole drive block as JSON (drive_kinematics).  A car's
        # wheel and steering targets are computed here, where
        # robot_lab_utils is importable, and sent to the runtime by joint.
        self.declare_parameter("drive_config", "")
        self.declare_parameter("articulation_config", "")
        # Links whose world poses the runtime reports (diagnostic truth, e.g.
        # a gripper's tool and finger links), comma-separated.
        self.declare_parameter("trace_links", "")
        # A tracked vehicle's belt block (robot_lab_utils.track_drive JSON):
        # the runtime gives each track link a PhysX surface velocity; command
        # limits and dead-reckoned odometry are TrackDrive's, as on MuJoCo.
        self.declare_parameter("track_config", "")
        # The amphibious rover (robot_lab_utils.amphibious_drive), JSON {surface_z, density}.
        self.declare_parameter("amphibious_config", "")
        self._tracks = None
        self._link_poses_pub = None
        self._articulation = None
        self._articulation_loads = {}
        self._articulation_armature = {}
        self._usd_names, self._source_names = {}, {}
        self._base_motion = None
        self._drive_hold = None
        self._articulation_sim_time = None
        self._articulation_feedback_wall = -math.inf
        # URDF import: use the description's own <collision> geometry, as
        # Gazebo, PyBullet and MuJoCo do.  Colliders built from the visual
        # meshes gave Bumperbot faceted convex-hull wheels and casters that
        # bounced and dragged (0.10 rad/s yaw drift on a straight command);
        # with the URDF spheres it drives straight and turns at the command.
        self.declare_parameter("collision_from_visuals", False)
        # Planar scan, same parameters as the PyBullet and MuJoCo spawners.
        self.declare_parameter("laser_link_name", "laser_link")
        self.declare_parameter("imu_link_name", "imu_link")
        self.declare_parameter("scan_rate", 5.0)
        self.declare_parameter("scan_samples", 360)
        self.declare_parameter("scan_range_min", 0.12)
        self.declare_parameter("scan_range_max", 12.0)
        # RGB-D camera rendered from the description's camera link with the
        # Gazebo sensor's intrinsics, as in the PyBullet and MuJoCo bridges;
        # 0 Hz disables it.
        self.declare_parameter("camera_rate", 5.0)
        self.declare_parameter('workcell_rgbd_pose', '')
        self.declare_parameter('pickup_rgbd_pose', '')
        self.declare_parameter("camera_link_name", camera_model.OAKD["link"])
        self.declare_parameter("camera_optical_frame",
                               camera_model.OAKD["optical_frame"])
        self.declare_parameter("camera_width", camera_model.OAKD["width"])
        self.declare_parameter("camera_height", camera_model.OAKD["height"])
        self.declare_parameter("camera_horizontal_fov",
                               camera_model.OAKD["horizontal_fov"])
        self.declare_parameter("camera_near", camera_model.OAKD["near"])
        self.declare_parameter("camera_far", camera_model.OAKD["far"])
        # Optional second RGB-D camera on the wrist (sensor_config
        # wrist_camera_*), camera_model.WRIST_RGBD topics, rendered only for
        # subscribers; none by default.
        self.declare_parameter("wrist_camera_link_name", "")
        self.declare_parameter("wrist_camera_optical_frame", "")
        self.declare_parameter("wrist_camera_rate", 0.0)
        self.declare_parameter("wrist_camera_width", 0)
        self.declare_parameter("wrist_camera_height", 0)
        self.declare_parameter("wrist_camera_horizontal_fov", 0.0)
        self.declare_parameter("wrist_camera_near", 0.0)
        self.declare_parameter("wrist_camera_far", 0.0)

        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)

        self._js_pub = self.create_publisher(JointState, "/joint_states", 10)
        # Ground-truth odometry on /odom/ground_truth (perfect, from physics).
        # The fused estimate lives on /odom (published by the EKF).
        self._odom_pub = self.create_publisher(Odometry, "/odom/ground_truth", 10)
        self._imu_pub = self.create_publisher(Imu, "/imu/out", 10)
        self._scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self._clock_pub = self.create_publisher(RosClock, "/clock", 10)
        from std_msgs.msg import String
        self._gait_contact_pub=self.create_publisher(String,'/gait/contacts',10)
        self._gait_terrain_pub=self.create_publisher(String,'/gait/terrain',10)
        # TF published by the EKF, not the spawner.

        # Readiness / health / reset contracts (R2.3).
        self._ready_pub = self.create_publisher(Bool, "/robot_lab/ready", 10)
        self._health_pub = self.create_publisher(
            DiagnosticArray, "/robot_lab/health", 10)
        self._reset_srv = self.create_service(
            Trigger, "/robot_lab/reset", self._on_reset)
        self._reset_ack = threading.Event()
        self._reset_error = None
        from robot_lab_utils.reset_notifications import ResetNotifications
        self._reset_notifications = ResetNotifications(self)
        self._ready = False
        self._ready_wall = None
        self._stall_reported = False
        self._outbox_lock = threading.Lock()
        self._outbox = None
        self._writer_proc = None
        self._dropped_writes = 0
        self._health_timer = self.create_timer(
            1.0, self._publish_health,
            clock=Clock(clock_type=ClockType.SYSTEM_TIME))

        self._last_mux_cmd_time = 0.0
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
        self.create_subscription(Twist, "/robot_lab_controller/cmd_vel_unstamped",
                                 self._on_mux_cmd, 10)
        self._drive = self._make_drive()
        if str(self.get_parameter("track_config").value or "").strip():
            from robot_lab_utils.track_drive import parse_config
            self._track_config = parse_config(self.get_parameter("track_config").value)
            self._track_odom_pub = self.create_publisher(Odometry, "/robot_lab_controller/odom", 10)
            from std_msgs.msg import String
            # Belt command, measured yaw rate and turn boost, for diagnosis.
            self._belt_state_pub = self.create_publisher(String, "/tracked/belt_state", 10)
            self.create_subscription(Twist, "/tracked/cmd_vel", self._on_track_cmd, 10)
            self._last_track_sim_time = None
            from std_msgs.msg import Float64
            self._flipper_targets = {}
            for joint in self._track_config.get('flippers') or {}:
                self.create_subscription(Float64, "/tracked/flippers/%s/target" % joint,
                                         lambda msg, joint=joint: self._flipper_targets.__setitem__(joint, msg.data), 10)
        # The amphibious rover: the runtime steps the ported drive and water forces;
        # commands go to it and its odometry, IMU and plant state come back.
        self._amphibious = str(self.get_parameter("amphibious_config").value or "").strip()
        if self._amphibious:
            from std_msgs.msg import Float64
            from robot_lab_utils.amphibious_drive import PROPELLERS
            self._amphibious_pending = {}
            self.create_subscription(Twist, "/amphibious/wheels", lambda msg: self._amphibious_pending.__setitem__(
                'wheels', [msg.linear.x, msg.angular.z, msg.linear.y, msg.linear.z]), 10)
            for joint in PROPELLERS:
                self.create_subscription(Float64, "/marine/thrusters/%s/force" % joint,
                                         lambda msg, joint=joint: self._amphibious_pending.setdefault(
                                             'thrust', {}).__setitem__(joint, msg.data), 10)
            self._marine_odom_pub = self.create_publisher(Odometry, "/marine/odometry", 10)
            self._marine_imu_pub = self.create_publisher(Imu, "/marine/imu", 10)
            self._amphibious_pub = self.create_publisher(String, "/amphibious/plant", 10)
        self._policy_targets = None
        pd_config = str(self.get_parameter("joint_pd_config").value or "").strip()
        if pd_config:
            self._policy_targets = PolicyTargets(pd_config)
            from std_msgs.msg import Float64MultiArray
            self.create_subscription(
                Float64MultiArray, self._policy_targets.config.get(
                    'topic', '/legged_policy/joint_targets'),
                self._on_policy_targets, 5)
            self.get_logger().info(
                "Policy PD bridge: %d joints at %.0f Hz physics"
                % (len(self._policy_targets.names),
                   float(self.get_parameter("physics_rate").value)))
        self._last_cmd_time = 0.0
        self._last_drive_time = None
        self._last_diff_sim_time = None

        wall = Clock(clock_type=ClockType.SYSTEM_TIME)
        self._drive_timer = self.create_timer(
            1.0 / _DRIVE_RATE, self._send_drive_targets, clock=wall)
        self._timer = self.create_timer(0.5, self._try_spawn, clock=wall)
        rate = 1.0 / max(self.get_parameter("publish_rate").value, 1.0)
        self._pub_timer = self.create_timer(rate, self._publish, clock=wall)

        self._proc = None
        self._fifo_path = None
        self._stopping = False
        self._lock = threading.RLock()
        self._dofs = []
        self._state = None
        self._free_bodies_pub = None   # /simulation/free_bodies, created on first poses
        self._pose_twist = PoseTwist()
        self._spawned = False
        self._twist = Twist()
        self._urdf_text = ""
        self._base_frame = "base_footprint"
        self._camera = None  # camera settings once the runtime is launched
        self._wrist_camera = None
        self._camera_error_reported = False
        self._root_offset = None  # Isaac's root body in the URDF root frame
        self._latest_gait = None  # latest gait contacts/terrain, set from event FIFO
        self._gait_plant_pub = self.create_publisher(String, '/gait/plant_state', 10)

    # ------------------------------------------------------------------
    def _make_drive(self):
        """Wheel/steering model for /cmd_vel (differential unless configured)."""
        args = (self.get_parameter("left_wheel_joint").value,
                self.get_parameter("right_wheel_joint").value,
                self.get_parameter("wheel_radius").value,
                self.get_parameter("wheel_separation").value)
        try:
            drive = drive_from_config(
                parse_drive_config(self.get_parameter("drive_config").value), *args)
        except ValueError as exc:
            self.get_logger().error("drive_config rejected (%s); using a "
                                    "differential drive" % exc)
            drive = drive_from_config({}, *args)
        if drive.kind != "diff":
            self.get_logger().info(
                "Drive: %s, wheels %s, steering %s"
                % (drive.kind, drive.wheel_joints, list(drive.steer_joints)))
        if drive.kind == "skid_steer":
            self._skid_pose_twist = PoseTwist()
        return drive

    def _send_drive_targets(self):
        """Stream every wheel model's joint targets at _DRIVE_RATE.

        Limits need a steady step. A stale command stops the wheels even
        when the mux receives no new message to trigger a callback.
        """
        proc = self._proc
        if proc is None or proc.stdin is None:
            return
        camera_request = {}
        if self._camera and self._camera.get('on_demand'):
            camera_request['camera_demand'] = any(
                publisher.get_subscription_count() for publisher in
                (self._rgb_pub, self._depth_pub, self._camera_info_pub))
        if self._wrist_camera:
            camera_request['wrist_camera_demand'] = any(
                publisher.get_subscription_count() for publisher in self._wrist_pubs)
        if self._tracks is not None:
            # Belts, not wheels: /tracked/cmd_vel reaches them through TrackDrive.
            self._send_track_twist(proc, camera_request)
            return
        if self._amphibious:
            # Commands that arrived since the last tick; the runtime leases them on simulated time.
            pending, self._amphibious_pending = self._amphibious_pending, {}
            self._send(proc, json.dumps({"amphibious_cmd": pending, **camera_request}) + "\n")
            return
        if self._policy_targets is not None:
            # A legged policy owns every joint it was trained on; /cmd_vel
            # reaches it through the policy controller, not a wheel model.
            with self._lock:
                sim_time = (self._state or {}).get('t')
            try:
                self._send(proc, json.dumps({"joint_targets": self._policy_targets.targets(
                    None if sim_time is None else float(sim_time)), **camera_request}) + "\n")
            except Exception:
                pass
            return
        now = time.monotonic()
        dt = 1.0 / _DRIVE_RATE if self._last_drive_time is None \
            else min(now - self._last_drive_time, 0.2)
        self._last_drive_time = now
        twist = self._twist
        stale = now - self._last_cmd_time > 0.5
        articulation_targets = {'position': {}, 'velocity': {}}
        if self._articulation is not None:
            with self._lock:
                measured = dict(self._state or {})
                names = list(self._dofs)
                feedback_wall = self._articulation_feedback_wall
            if measured and now-feedback_wall <= .5:
                stamp = float(measured['t'])
                art_dt = 0. if self._articulation_sim_time is None else max(0., stamp-self._articulation_sim_time)
                self._articulation_sim_time = stamp
                if art_dt > 0 or not self._articulation.contract.initialized:
                    self._articulation_grip_contacts = measured.get('grip_contacts')
                    positions = dict(zip(names, measured['jpos']))
                    moving = self._base_moving(measured)
                    requested = not stale and any(
                        abs(value) > 1e-6 for value in (twist.linear.x, twist.linear.y, twist.angular.z))
                    hold = self._drive_hold.update(self._articulation.contract, positions, requested, moving)
                    articulation_targets = self._articulation.step(
                        positions, dict(zip(names, measured['jvel'])), art_dt,
                        base_moving=moving or hold is not None, base_hold=hold)
                else:
                    articulation_targets = {kind: {name: value for name, value in self._articulation.contract.references.items()
                        if self._articulation.contract.joints[name]['mode'] == kind} for kind in ('position','velocity')}
            else:
                if not self._articulation.contract.holding:
                    self._articulation.contract.stop('waiting for fresh simulator feedback')
                articulation_targets = {kind: {name: value for name, value in self._articulation.contract.references.items()
                    if self._articulation.contract.joints[name]['mode'] == kind} for kind in ('position','velocity')}
            if self._rate_brake.limits:
                fresh = measured and now-feedback_wall <= .5 and not self._articulation.contract.holding
                self._rate_brake.apply(articulation_targets['velocity'],
                                       dict(zip(names, measured['jpos'])) if fresh else {}, fresh,
                                       art_dt if fresh else 0.)
            if self._articulation.base_inhibited or not measured or now-feedback_wall > .5:
                self._twist = Twist()
                self._last_cmd_time = -math.inf
                twist = Twist()
                self._drive.reset()
        if self._drive.kind in ("diff", "skid_steer"):
            # SDK physics can be much slower than wall time. Advancing a
            # 0.5 m/s^2 limiter on every wall tick accelerated the tall T4
            # in a few physics frames and tipped it. Use measured SDK time;
            # a frozen/not-ready clock must not accumulate fresh targets.
            with self._lock:
                feedback_state = dict(self._state or {})
                sim_time = feedback_state.get('t')
            if sim_time is None:
                dt = 0.0
            else:
                sim_time = float(sim_time)
                dt = (0.0 if self._last_diff_sim_time is None else
                      max(0.0, min(sim_time - self._last_diff_sim_time, 0.2)))
                self._last_diff_sim_time = sim_time
            if dt <= 0.0 and not stale:
                return
        if stale:
            twist = Twist()
            if self._drive.kind in ("diff", "skid_steer"):
                self._drive.reset()
        skid_feedback = {}
        if self._drive.kind == "skid_steer" and feedback_state:
            # Fresh SDK body angular rate, transformed to the URDF root frame.
            # A skid base must not mistake wheel encoder yaw for physical yaw.
            body_pos, body_orn, _, _ = body_odometry(
                feedback_state['pos'],feedback_state['orn'],
                feedback_state['lin'],feedback_state['ang'],self._root_offset)
            # Contact-solver rates have bias; use the same native pose samples
            # as ideal odometry, with a separate derivative state for control.
            body_linear,body_angular=self._skid_pose_twist.update(float(sim_time),body_pos,body_orn)
            skid_feedback = {"measured_wz":body_angular[2],"measured_vx":body_linear[0]}
        steer_feedback = {}
        if any(getattr(self._drive, 'twins', ())):
            # dt is wall time and Isaac runs slower, so the casters lag the
            # commanded angle by seconds (PR2, 2026-12-27).
            with self._lock:
                steer_state = dict(self._state or {})
                names = list(self._dofs)
            if steer_state.get('jpos'):
                steer_feedback['measured_steer'] = dict(zip(names, steer_state['jpos']))
        targets = self._drive.targets(
            twist.linear.x, twist.angular.z, dt=dt,
            **({"vy": twist.linear.y, **steer_feedback}
               if self._drive.kind in ("mecanum", "four_wheel_steer") else skid_feedback))
        efforts = {}
        if self._articulation_loads and measured.get('orn'):
            # Gravity feedforward on the lift/slide drives, as a geared motor
            # carries its load: the drive alone (stiffness 20000 N/m) would
            # hold the 14 kg MOLAR carriage 7 mm low, and every Stop would
            # hold that lower position (MuJoCo, 2026-10-16).
            from robot_lab_utils.urdf_articulation import gravity_feedforward
            efforts = gravity_feedforward(self._articulation_loads, measured['orn'], {
                name: spec['effort'] for name, spec in self._articulation.contract.joints.items()})
        try:
            for name, value in articulation_targets['velocity'].items():
                targets.velocity[name] = value
            for name, value in articulation_targets['position'].items():
                targets.position[name] = value
            joint_targets = {"velocity": targets.velocity, "position": targets.position}
            if efforts:
                joint_targets['effort'] = efforts
            self._send(proc, json.dumps({
                "joint_targets": _renamed(joint_targets, self._usd_names), **camera_request}) + "\n")
        except Exception:
            pass

    def _send(self, proc, line, droppable=True):
        """Queue one line for the runtime's stdin; the executor never blocks on it.

        A runtime that stops reading (SIGSTOP in the 2026-12-06 check; a hang
        after readiness in two recorded launches) filled the pipe, blocked the
        drive write and with it every timer, so the stall was never reported.
        Drive targets are resent every cycle: a full outbox drops them.
        """
        with self._outbox_lock:
            if self._writer_proc is not proc:
                self._outbox = queue.Queue(maxsize=64)
                self._writer_proc = proc
                threading.Thread(target=self._write_loop, args=(proc, self._outbox),
                                 daemon=True).start()
            outbox = self._outbox
        try:
            outbox.put_nowait(line)
        except queue.Full:
            if droppable:
                self._dropped_writes += 1
                return False
            outbox.put(line, timeout=5.0)
        return True

    @staticmethod
    def _write_loop(proc, outbox):
        while True:
            line = outbox.get()
            try:
                proc.stdin.write(line)
                proc.stdin.flush()
            except (OSError, ValueError):
                return

    def _base_moving(self, measured):
        """Base motion from the pose change over the last 0.25 s of sim time.

        Isaac's reported body velocities jitter at rest: the standing MOLAR
        base read over 0.025 m/s often enough that every articulation command
        was held as if the base were driving (2026-10-16).
        """
        from robot_lab_utils.urdf_articulation import DEFAULT_BASE_MOTION_LIMITS
        limits = getattr(getattr(self, '_articulation', None), 'base_limits',
                         DEFAULT_BASE_MOTION_LIMITS)
        return self._base_motion.moving(float(measured['t']), measured['pos'], measured['orn'], limits,
                                        (*measured['lin'][:2], measured['ang'][2]))

    def _on_policy_targets(self, msg):
        with self._lock:
            sim_time = (self._state or {}).get('t')
        if sim_time is not None:
            self._policy_targets.receive(msg.data, float(sim_time))

    def _on_track_cmd(self, msg):
        if self._tracks is None:
            return
        with self._lock:
            sim_time = (self._state or {}).get('t')
        if sim_time is not None:
            self._tracks.command(msg.linear.x, msg.angular.z, float(sim_time))

    def _publish_amphibious(self, msg):
        """Gazebo's /marine/odometry (map -> base_link, body-frame twist), /marine/imu and /amphibious/plant."""
        t = float(msg['t'])
        stamp = Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))
        x, y, z, w = (float(v) for v in msg['quaternion_xyzw'])
        q = Quaternion(x=x, y=y, z=z, w=w)
        linear, angular = msg['body_linear'], msg['body_angular']
        m = Odometry()
        m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, "map", "base_link"
        m.pose.pose.position = Point(**dict(zip('xyz', (float(v) for v in msg['origin']))))
        m.pose.pose.orientation = q
        m.twist.twist.linear = Vector3(**dict(zip('xyz', (float(v) for v in linear))))
        m.twist.twist.angular = Vector3(**dict(zip('xyz', (float(v) for v in angular))))
        self._marine_odom_pub.publish(m)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, "base_link"
        imu.orientation = q
        imu.orientation_covariance = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001]
        imu.angular_velocity = Vector3(**dict(zip('xyz', (float(v) for v in angular))))
        self._marine_imu_pub.publish(imu)
        if msg.get('plant'):
            self._amphibious_pub.publish(String(data=msg['plant']))

    def _send_track_twist(self, proc, camera_request):
        """Advance the track command on simulated time and send the belt twist.

        The runtime applies the track law at the contacts; odometry stays the
        commanded dead reckoning, as Gazebo's TrackedVehicle.
        """
        with self._lock:
            state = dict(self._state or {})
        sim_time = state.get('t')
        if sim_time is None:
            return
        sim_time = float(sim_time)
        dt = 0.0 if self._last_track_sim_time is None else max(0.0, min(sim_time - self._last_track_sim_time, 0.2))
        self._last_track_sim_time = sim_time
        if dt > 0.0:
            self._tracks.advance(sim_time, dt)
        linear, angular = self._tracks.velocity
        measured = self._body_yaw_rate(state)
        self._send(proc, json.dumps({"track_twist": [linear, angular], "flipper_targets": dict(self._flipper_targets),
                                     **camera_request}) + "\n")
        from std_msgs.msg import String
        self._belt_state_pub.publish(String(data=json.dumps(dict(
            t=round(sim_time, 3), linear=round(linear, 4), angular=round(angular, 4), belt_angular=round(angular, 4),
            measured_yaw_rate=None if measured is None else round(measured, 4)))))
        x, y, yaw = self._tracks.pose
        m = Odometry()
        m.header.stamp = Time(sec=int(sim_time), nanosec=int((sim_time - int(sim_time)) * 1e9))
        m.header.frame_id = "odom"
        m.child_frame_id = self._base_frame
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.twist.twist.linear.x, m.twist.twist.angular.z = linear, angular
        self._track_odom_pub.publish(m)

    @staticmethod
    def _body_yaw_rate(state):
        """Yaw rate about the hull's own z axis from the simulator body state, or None."""
        ang, orn = state.get('ang'), state.get('orn')
        if not ang or not orn:
            return None
        x, y, z, w = (float(v) for v in orn)
        # Body z axis in the world (third column of the rotation).
        axis = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
        return sum(float(a) * b for a, b in zip(ang, axis))

    def _on_cmd(self, msg):
        if time.monotonic() - getattr(self, "_last_mux_cmd_time", 0.0) < 1.0:
            return
        self._accept_cmd(msg)

    def _on_mux_cmd(self, msg):
        self._last_mux_cmd_time = time.monotonic()
        self._accept_cmd(msg)

    def _accept_cmd(self, msg):
        if self._articulation is not None and self._articulation.base_inhibited:
            self._twist = Twist()
            self._last_cmd_time = -math.inf
            return
        self._twist = msg
        self._last_cmd_time = time.monotonic()

    def _try_spawn(self):
        if self._spawned:
            return
        self._timer.cancel()
        # The parameter default already carries the detected interpreter;
        # an explicitly empty value means "do not start Isaac", so it is
        # honoured rather than being re-detected behind the caller's back.
        isaac_py = self.get_parameter("isaac_python").value
        if not isaac_py or not os.path.isfile(str(isaac_py)):
            self.get_logger().warn(
                "Isaac Sim python (%r) not found - running in offline "
                "mode.  Install isaacsim (see README) or set ISAAC_PYTHON / "
                "the isaac_python parameter." % isaac_py
            )
            self._spawned = True
            return
        try:
            self._launch_runtime(str(isaac_py))
            self._spawned = True
        except Exception as e:
            self.get_logger().error("Spawn failed: %s" % e)
            self._timer = self.create_timer(
                2.0, self._try_spawn,
                clock=Clock(clock_type=ClockType.SYSTEM_TIME),
            )

    def _launch_runtime(self, isaac_py):
        from ament_index_python.packages import get_package_share_directory

        model = self.get_parameter("model").value
        if not model:
            pkg = self.get_parameter("robot_package").value
            xacro = self.get_parameter("robot_xacro").value
            if pkg and xacro:
                model = os.path.join(get_package_share_directory(pkg), xacro)
        robot_free = (not model) or str(model).strip().lower() == "none"
        self._robot_free = robot_free
        urdf_file = ""
        urdf = ""
        springs = {}
        link_friction = {}
        wheel_losses = {}
        park_wheels = False
        if not robot_free:
            if not os.path.isfile(str(model)):
                raise RuntimeError("robot model not found: %r" % model)
            urdf_text = _xacro_to_urdf(model)
            source_friction = parse_drive_config(self.get_parameter('drive_config').value).get('isaac_source_friction', False)
            if not isinstance(source_friction, bool):
                raise ValueError('isaac_source_friction must be boolean')
            if source_friction:
                from robot_lab_utils.urdf_contact import gazebo_link_friction
                link_friction = gazebo_link_friction(urdf_text)
                # Named links whose source friction Isaac replaces with a declared value (an
                # Isaac-only lab change in the robot's drive contract, 2026-12-09).
                override = parse_drive_config(self.get_parameter('drive_config').value).get('isaac_source_friction_override', {})
                if not isinstance(override, dict) or not all(
                        isinstance(n, str) and isinstance(v, (int, float)) and 0 <= v <= 2 for n, v in override.items()):
                    raise ValueError('isaac_source_friction_override must map link names to friction in [0, 2]')
                missing = [n for n in override if n not in link_friction]
                if missing:
                    raise ValueError('isaac_source_friction_override names links without source friction: %s' % missing)
                link_friction.update({n: float(v) for n, v in override.items()})
            source_losses = parse_drive_config(self.get_parameter('drive_config').value).get('isaac_source_joint_losses', False)
            if not isinstance(source_losses, bool):
                raise ValueError('isaac_source_joint_losses must be boolean')
            if source_losses:
                source_tree = ET.fromstring(urdf_text)
                for name in self._drive.wheel_joints:
                    joint = source_tree.find(f"joint[@name='{name}']")
                    if joint is None:
                        raise ValueError('Missing source wheel dynamics: '+name)
                    dynamics, limit = joint.find('dynamics'), joint.find('limit')
                    wheel_losses[name] = dict(
                        friction=float(dynamics.get('friction', 0.)) if dynamics is not None else 0.,
                        damping=float(dynamics.get('damping', 0.)) if dynamics is not None else 0.,
                        max_velocity=float(limit.get('velocity')))
            pkg_map = {}
            for pkg_name in re.findall(r"\$\(find\s+([^)]+)\)", urdf_text):
                try:
                    pkg_map[pkg_name] = get_package_share_directory(pkg_name)
                except Exception:
                    pass
            rp = self.get_parameter("robot_package").value
            if rp and rp not in pkg_map:
                pkg_map[rp] = get_package_share_directory(rp)
            urdf, springs = _portable_description(
                urdf_text, pkg_map, os.path.dirname(os.path.abspath(str(model))))
            self._urdf_text = import_urdf = urdf
            articulation_config = self.get_parameter('articulation_config').value
            if articulation_config:
                if self._policy_targets is not None:
                    raise ValueError('Articulation cannot share ownership with a learned policy')
                from robot_lab_utils.urdf_articulation import (
                    ArticulationROS, BaseMotionWindow, DriveHold, URDFArticulation, gravity_loads)
                config = json.loads(articulation_config)
                _scale_position_drives(config)
                _scale_rate_drives(config)
                self._rate_brake = _RateBrake(config)
                self._articulation_armature = _isaac_joint_armature(config, urdf)
                park_wheels = config.get('isaac_park_wheels', False)
                if not isinstance(park_wheels, bool) or (park_wheels and len(self._drive.wheel_joints) != 2):
                    raise ValueError('isaac_park_wheels requires a boolean and a two-wheel drive')
                contract = URDFArticulation(config, urdf, str(model), symmetric_grip=config.get('isaac_symmetric_grip', False))
                self._articulation = ArticulationROS(self, contract, urdf, str(model))
                self._base_motion = BaseMotionWindow()
                self._drive_hold = DriveHold(
                    joint.get('name') for joint in ET.fromstring(urdf).findall('joint')
                    if joint.get('type') == 'prismatic')
                if contract.config.get('grip_contact_geoms'):
                    self._articulation_grip_contacts = None
                    self._articulation.grip_contacts = lambda: self._articulation_grip_contacts
                native_gravity = self._articulation.contract.config.get('isaac_native_gravity_compensation', False)
                if not isinstance(native_gravity, bool):
                    raise ValueError('isaac_native_gravity_compensation must be boolean')
                if set(self._articulation.contract.joints) & set(self._drive.wheel_joints):
                    raise ValueError('Articulation cannot own drive wheels')
                self._articulation_loads = gravity_loads(urdf, self._articulation.contract)
                import_urdf, self._usd_names = _usd_names(urdf, contract.joints)
                self._source_names = {new: name for name, new in self._usd_names.items()}
                import_urdf = _box_collisions(config, import_urdf, self._usd_names)
            # Odometry child frame: the description's root link (was fixed to
            # base_footprint, which most non-wheeled robots do not have).
            self._base_frame = urdf_link_frames(urdf)[1] or "base_footprint"
            fd, urdf_file = tempfile.mkstemp(suffix=".urdf", dir=tempfile.gettempdir())
            with os.fdopen(fd, "w") as fh:
                fh.write(import_urdf)
            self.get_logger().info("URDF written to %s" % urdf_file)
        else:
            # Robot-free display: no description to expand, world only.
            self._urdf_text = ""
            self.get_logger().info("Robot-free run: loading world without a robot")

        root_offsets = {}
        if not robot_free:
            frames, root = urdf_link_frames(self._urdf_text)
            root_offsets = {name: relative_frame(frames, name, root) for name in frames}

        gui = self.get_parameter("gui").value
        if isinstance(gui, str):
            gui = gui.lower() in ("true", "1", "yes")
        # Importer default position drives must not pin MOLAR's passive casters.
        # Retain only their authored dissipative bearing damping/effort limits.
        passive_casters = {}
        if self._articulation is not None:
            for joint in ET.fromstring(self._urdf_text).findall('joint'):
                name = joint.get('name', '')
                if name.startswith('caster_') and joint.get('type') in ('continuous', 'revolute'):
                    dynamics, limit = joint.find('dynamics'), joint.find('limit')
                    passive_casters[name] = dict(damping=float(dynamics.get('damping', 0.)) if dynamics is not None else 0.,
                                                effort=float(limit.get('effort')))
        cfg = {
            "world_stage": str(self.get_parameter("world_stage").value or ""),
            "world_path": str(self.get_parameter("world_path").value or ""),
            "urdf_file": urdf_file,
            "robot_name": self.get_parameter("robot_name").value,
            "robot_free": bool(robot_free),
            "root_offsets": root_offsets,
            "spawn_x": float(self.get_parameter("spawn_x").value),
            "spawn_y": float(self.get_parameter("spawn_y").value),
            "spawn_z": float(self.get_parameter("spawn_z").value),
            "spawn_yaw": float(self.get_parameter("spawn_yaw").value),
            "spawn_pitch": float(self.get_parameter("spawn_pitch").value),
            "spawn_roll": float(self.get_parameter("spawn_roll").value),
            "perturbation": {key: self.get_parameter("perturbation_" + key).value
                             for key in ("force_n", "start_s", "duration_s", "axis")},
            "gui": bool(gui and os.environ.get("DISPLAY")),
            "physics_rate": float(self.get_parameter("physics_rate").value),
            "joint_pd": self._policy_targets.config if self._policy_targets else None,
            "gait_probes": json.loads(self.get_parameter('gait_probe_config').value or '{}'),
            "gait_floor_reference":self.get_parameter('gait_floor_reference').value,
            "gait_terrain_helper":str(__import__('robot_lab_utils.gait_terrain',fromlist=['__file__']).__file__),
            "articulation_joints": self._articulation.contract.joints if self._articulation else {},
            "articulation_armature": self._articulation_armature,
            "articulation_spawn_positions": self._articulation.contract.spawn_positions if self._articulation else {},
            "grip_contact_geoms": self._articulation.contract.config.get('grip_contact_geoms') if self._articulation else None,
            "articulation_passive_couplings": {
                name: coupling for name, coupling in self._articulation.contract.couplings.items()
                if coupling.get('mechanical') and coupling.get('passive')
            } if self._articulation else {},
            "articulation_mimic_couplings": {
                name: coupling for name, coupling in self._articulation.contract.couplings.items()
                if coupling.get('mechanical') and not coupling.get('passive')
            } if self._articulation and self._articulation.contract.config.get('isaac_mechanical_mimic') else {},
            "articulation_symmetric_grip": self._articulation.contract.symmetric_grip if self._articulation else (),
            "articulation_native_gravity": (self._articulation.contract.config.get(
                'isaac_native_gravity_compensation', False) if self._articulation else False),
            "passive_casters": passive_casters,
            "source_link_friction": link_friction,
            "source_wheel_losses": wheel_losses,
            "pd_joint_armature": float(self.get_parameter("pd_joint_armature").value),
            "ground_material": (json.loads(self.get_parameter("ground_material").value)
                                if self.get_parameter("ground_material").value else None),
            "render_subframes": int(self.get_parameter("render_subframes").value),
            "pd_actuator": str(self.get_parameter("pd_actuator").value or "implicit"),
            "app_settings": (json.loads(self.get_parameter("app_settings").value)
                             if self.get_parameter("app_settings").value else None),
            "rtx_settings": (json.loads(self.get_parameter("rtx_settings").value)
                             if self.get_parameter("rtx_settings").value else None),
            # Display hold forwarded to the runtime: freeze joints at spawn.
            "hold_position": str(self.get_parameter("hold_position").value or "auto"),
            "left_wheel_joint": self.get_parameter("left_wheel_joint").value,
            "right_wheel_joint": self.get_parameter("right_wheel_joint").value,
            "wheel_radius": float(self.get_parameter("wheel_radius").value),
            "wheel_separation": float(
                self.get_parameter("wheel_separation").value),
            # Joints the drive commands: all get velocity drives (wheels) or
            # position drives (steering) in the runtime.
            "drive_wheel_joints": list(self._drive.wheel_joints),
            "park_wheels": park_wheels,
            "drive_steer_joints": list(self._drive.steer_joints),
            "drive_steer_force_limit": steer_force_limit(
                parse_drive_config(self.get_parameter("drive_config").value)),
            "collision_from_visuals": bool(
                self.get_parameter("collision_from_visuals").value),
            "scan": self._scan_config(urdf),
            "camera": self._camera_config(urdf),
            # The runtime names its second, subscriber-driven slot "wrist".
            # It supports either a link mount or a fixed world pose.
            "wrist_camera": self._secondary_camera_config(urdf),
        }
        # The world is parsed here, on the ROS side, and handed over as plain
        # records: the runtime's interpreter has no ROS package index, and its
        # own SDF reader ignored primitives, poses and model:// includes.
        cfg["world_shapes"] = self._world_shapes(cfg["world_path"])
        cfg["free_bodies"] = self._free_bodies(cfg["world_path"])
        cfg["actor_collisions"] = bool(self.get_parameter("actor_collisions").value)
        cfg['joint_springs'] = springs
        cfg['trace_links'] = [name for name in str(self.get_parameter('trace_links').value or '').split(',') if name]
        if getattr(self, '_track_config', None) and not robot_free:
            from robot_lab_utils.track_drive import TrackDrive, track_collisions
            track_collisions(urdf, self._track_config)        # every track link exists, with collisions
            tree = ET.fromstring(urdf)
            mass = sum(float(m.get('value', 0)) for m in tree.iter('mass'))
            # The belts' twist is about the link the tracks hang from (base_link).
            parents = {j.find('child').get('link'): j.find('parent').get('link') for j in tree.iter('joint')}
            base = parents[self._track_config['left'][0]]
            self._tracks = TrackDrive(self._track_config, mass)
            # The runtime runs the same law on the contacts (robot_lab_utils.track_drive).
            masses = {link.get('name'): float(link.find('inertial/mass').get('value'))
                      for link in tree.iter('link') if link.find('inertial/mass') is not None}
            from robot_lab_utils.track_drive import joint_efforts
            cfg['tracks'] = dict(config=self._track_config, mass=mass, masses=masses, base=base,
                                 efforts=joint_efforts(urdf))
        if self._amphibious and not robot_free:
            cfg['amphibious'] = dict(config=json.loads(self._amphibious), description=urdf)
        # MOLAR's deck belt (R11): the runtime gives the deck a PhysX surface
        # velocity of roller rate x roller radius, as Isaac's own conveyor
        # does (Gazebo: TrackController; MuJoCo/PyBullet: robot_lab_utils.belt).
        joints = self._articulation.contract.joints if self._articulation else {}
        if cfg['free_bodies'] and 'transfer_roller_joint' in joints and 'name="telescope_stage2"' in urdf:
            cfg['belt'] = dict(deck='telescope_stage2', roller='transfer_roller_joint', radius=0.012)

        runtime_py = os.path.join(
            os.path.dirname(os.path.abspath(__file__)), "isaac_runtime.py"
        )
        self.get_logger().info(
            "Launching Isaac runtime: %s %s (gui=%s)"
            % (isaac_py, runtime_py, cfg["gui"])
        )

        env = dict(os.environ)
        try:
            from robot_lab_utils.isaac_env import isaac_preload_libraries
            env["LD_PRELOAD"] = isaac_preload_libraries(
                isaac_py, env.get("LD_PRELOAD", ""))
        except ImportError:  # pragma: no cover - robot_lab_utils always present
            env.setdefault("LD_PRELOAD", "/lib/aarch64-linux-gnu/libgomp.so.1")
        self.get_logger().info("Isaac runtime LD_PRELOAD: %s" % env["LD_PRELOAD"])
        env.setdefault("ACCEPT_EULA", "YES")
        env.setdefault("OMNI_KIT_ACCEPT_EULA", "YES")

        # Dedicated event FIFO: Kit hijacks/closes the child's stdout, so
        # structured state flows through a named pipe instead.
        self._fifo_path = tempfile.mkstemp(
            prefix="isaac_evt_", dir=tempfile.gettempdir())[1]
        os.unlink(self._fifo_path)
        os.mkfifo(self._fifo_path)
        env["ISAAC_EVENT_FIFO"] = self._fifo_path

        self._proc = subprocess.Popen(
            [isaac_py, "-u", runtime_py],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, text=True, bufsize=1,
            cwd=os.path.dirname(runtime_py), env=env,
            # Own process group, so shutdown reaches Kit as well as the
            # python.sh wrapper that launched it (see _terminate_runtime).
            start_new_session=True,
        )
        self._proc.stdin.write(json.dumps(_renamed(cfg, self._usd_names)) + "\n")
        self._proc.stdin.flush()

        # Drain Kit's raw stdout so its pipe buffer never fills and blocks.
        threading.Thread(target=self._drain_stdout, daemon=True).start()
        # Read structured events from the FIFO.
        threading.Thread(target=self._read_runtime, daemon=True).start()

    def _camera_config(self, urdf_text):
        """Camera settings for the runtime; creates the image publishers.

        A fixed workcell camera can operate without a robot camera link.
        """
        link = self.get_parameter("camera_link_name").value
        rate = float(self.get_parameter("camera_rate").value)
        from robot_lab_utils.sim_frames import rigid_sensor_offsets
        workcell = self.get_parameter('workcell_rgbd_pose').value
        offsets = rigid_sensor_offsets(urdf_text, link) if rate > 0 and not workcell else {}
        on_demand = parse_drive_config(self.get_parameter('drive_config').value).get('isaac_rgbd_on_demand', False)
        if not isinstance(on_demand, bool):
            raise ValueError('isaac_rgbd_on_demand must be a boolean')
        config = {
            "rate": rate if offsets or workcell else 0.0,
            "on_demand": on_demand,
            "link": link,
            "width": int(self.get_parameter("camera_width").value),
            "height": int(self.get_parameter("camera_height").value),
            "horizontal_fov": float(
                self.get_parameter("camera_horizontal_fov").value),
            "near": float(self.get_parameter("camera_near").value),
            "far": float(self.get_parameter("camera_far").value),
            "offsets": {base: [list(position), list(quaternion)]
                        for base, (position, quaternion) in offsets.items()},
            "rigid_carriers": list(offsets),
        }
        if rate > 0 and workcell:
            config['workcell_pose'] = _world_camera_pose(self, workcell)
        elif rate > 0 and not offsets:
            self.get_logger().info(
                "Robot has no '%s' link; no RGB-D camera is published." % link)
        if config["rate"] > 0 and self._camera is None:
            self._rgb_pub = self.create_publisher(
                Image, camera_model.OAKD["rgb_topic"], 5)
            self._depth_pub = self.create_publisher(
                Image, camera_model.OAKD["depth_topic"], 5)
            self._camera_info_pub = self.create_publisher(
                CameraInfo, camera_model.OAKD["info_topic"], 5)
        self._camera = config if config["rate"] > 0 else None
        return config

    def _secondary_camera_config(self, urdf_text):
        """Publish the second camera on the topics belonging to its mount."""
        link = self.get_parameter("wrist_camera_link_name").value
        rate = float(self.get_parameter("wrist_camera_rate").value)
        pickup = self.get_parameter('pickup_rgbd_pose').value
        if pickup:
            if self._camera is None or 'workcell_pose' in self._camera:
                raise ValueError('The pickup camera requires an onboard RGB-D camera')
            if link and rate > 0.:
                raise ValueError('The second Isaac camera can be wrist or overhead, not both')
            config = {k: self._camera[k] for k in ('rate', 'width', 'height', 'horizontal_fov', 'near', 'far')}
            config['workcell_pose'] = _world_camera_pose(self, pickup)
            if self._wrist_camera is None:
                topics = camera_model.PICKUP_RGBD
                self._wrist_pubs = (self.create_publisher(Image, topics['rgb_topic'], 5),
                                    self.create_publisher(Image, topics['depth_topic'], 5),
                                    self.create_publisher(CameraInfo, topics['info_topic'], 5))
            self._wrist_camera = config
            return config
        if not link or rate <= 0.0:
            return None
        from robot_lab_utils.sim_frames import rigid_sensor_offsets
        offsets = rigid_sensor_offsets(urdf_text, link)
        if not offsets or self._camera is None:
            self.get_logger().warn(
                "Wrist camera on '%s' needs the main RGB-D camera and that link; none is published." % link)
            return None
        config = {
            "rate": rate,
            "link": link,
            "width": int(self.get_parameter("wrist_camera_width").value),
            "height": int(self.get_parameter("wrist_camera_height").value),
            "horizontal_fov": float(self.get_parameter("wrist_camera_horizontal_fov").value),
            "near": float(self.get_parameter("wrist_camera_near").value),
            "far": float(self.get_parameter("wrist_camera_far").value),
            "offsets": {base: [list(position), list(quaternion)]
                        for base, (position, quaternion) in offsets.items()},
            "rigid_carriers": list(offsets),
        }
        if self._wrist_camera is None:
            self._wrist_pubs = (self.create_publisher(Image, camera_model.WRIST_RGBD["rgb_topic"], 5),
                                self.create_publisher(Image, camera_model.WRIST_RGBD["depth_topic"], 5),
                                self.create_publisher(CameraInfo, camera_model.WRIST_RGBD["info_topic"], 5))
        self._wrist_camera = config
        return config

    def _scan_config(self, urdf_text):
        """Scan settings for the runtime, including the laser link offsets.

        The runtime has no URDF parser, so the laser link's pose relative to
        each link that carries it is computed here.
        """
        link = self.get_parameter("laser_link_name").value
        offsets = mounted_sensor_offsets(urdf_text, link)
        try:
            _frames, urdf_root = urdf_link_frames(urdf_text)
        except Exception:
            urdf_root = None
        if not offsets:
            self.get_logger().warn(
                "Robot has no '%s' link; /scan originates 0.12 m above the "
                "base, as in the PyBullet and MuJoCo bridges." % link)
            # Stamp those scans in a frame that exists.
            self._scan_frame_tf = publish_fallback_scan_frame(
                self, urdf_root or "base_footprint", link)
        return {
            "rate": float(self.get_parameter("scan_rate").value),
            "samples": int(self.get_parameter("scan_samples").value),
            "range_min": float(self.get_parameter("scan_range_min").value),
            "range_max": float(self.get_parameter("scan_range_max").value),
            "urdf_root": urdf_root or "",
            "offsets": {base: [list(position), list(quaternion)]
                        for base, (position, quaternion) in offsets.items()},
        }

    def _free_bodies(self, world_path):
        """Loose single-link world models, created as dynamic bodies by the runtime.

        Mesh colliders go as inline vertices and faces (the runtime reads no
        OBJ), a non-convex one as the convex parts stored beside the world
        (robot_lab_utils.convex_parts), as on MuJoCo and PyBullet.
        """
        if not world_path or not os.path.isfile(world_path):
            return []
        from ament_index_python.packages import get_package_share_directory
        from robot_lab_utils.convex_parts import convex_parts
        from robot_lab_utils.sdf_world import extract_dynamic_bodies, uri_resolver
        model_dirs = []
        try:
            model_dirs.append(os.path.join(get_package_share_directory("robot_lab_models"), "models"))
        except Exception:
            pass
        bodies = extract_dynamic_bodies(world_path, resolve_mesh=uri_resolver(model_dirs, get_package_share_directory))
        cache = os.path.join(os.environ.get("ROBOT_LAB_RUNTIME_ROOT", "/workspace/molar/robot_lab_runtime"), "convex_parts")
        for body in bodies:
            body['position'] = [float(v) for v in body['position']]
            body['orientation'] = [float(v) for v in body['orientation']]
            shapes = []
            for shape in body['shapes']:
                if shape['type'] != 'mesh':
                    shapes.append(shape)
                    continue
                import trimesh
                os.makedirs(cache, exist_ok=True)
                parts = convex_parts(shape, cache, os.path.dirname(os.path.abspath(world_path)))
                for part, scale in ([(p, [1., 1., 1.]) for p in parts] if parts else [(shape['mesh'], shape['scale'])]):
                    mesh = trimesh.load(part, force='mesh', process=False)
                    mesh.apply_scale([float(v) for v in scale])
                    shapes.append(dict(shape, mesh=part, scale=[1., 1., 1.],
                                       vertices=mesh.vertices.tolist(), faces=mesh.faces.tolist()))
            body['shapes'] = shapes
            body['shape'] = shapes[0] if len(shapes) == 1 else None
        return bodies

    def _world_shapes(self, world_path):
        """Static world shapes for the runtime, or None to use its fallback.

        Meshes are staged to binary STL, the only mesh format the runtime
        reads; the vendored Gazebo model library ships Collada.
        """
        if not world_path or not os.path.isfile(world_path):
            return []
        try:
            from ament_index_python.packages import get_package_share_directory
            from robot_lab_utils.mesh_assets import (
                stage_world_mesh)
            from robot_lab_utils.sdf_world import (
                extract_static_shapes, uri_resolver)
        except ImportError as exc:
            self.get_logger().warn(
                "World geometry helpers unavailable (%s); the runtime falls "
                "back to its mesh-only loader." % exc)
            return None
        model_dirs = []
        try:
            model_dirs.append(os.path.join(
                get_package_share_directory("robot_lab_models"), "models"))
        except Exception:
            pass
        resolve = uri_resolver(model_dirs, get_package_share_directory)
        # Loose objects are dynamic bodies (cfg["free_bodies"]), not static shapes,
        # mesh colliders included: PyBullet kept a static copy of a mesh payload
        # and the free part rested on it (2026-12-07).
        shapes, skipped = extract_static_shapes(world_path, resolve, exclude_dynamic=True,
                                                exclude_dynamic_meshes=True)
        # In a water world (a Buoyancy system) a model without collision is the
        # water surface or decoration, never a solid lid, as on MuJoCo and
        # PyBullet. The amphibious rover drove across the shore world's water
        # plane at 0.33 m until this (2026-12-08).
        import xml.etree.ElementTree as ET
        try:
            source = ET.parse(world_path).getroot().find('world')
        except ET.ParseError:
            source = None
        if source is not None and any(plugin.get('name', '').endswith('::Buoyancy')
                                      for plugin in source.findall('plugin')):
            visual_only = {model.get('name') for model in source.findall('model')
                           if model.find('.//collision') is None}
            shapes = [shape for shape in shapes if shape.get('model') not in visual_only]
        # Textured Collada visuals (R7.2, 2026-10-16): a model with them is
        # drawn from its staged OBJ parts; its collision shapes stay for
        # contacts and rays but are not drawn.
        loadable, drawn = self._textured_visual_records(world_path, resolve)
        for shape in shapes:
            if shape.get("model") in drawn:
                shape = dict(shape, hidden=True)
            if shape["type"] == "mesh":
                # Map meshes are simplified to the world facet budget: the
                # USD triangle mesh and its PhysX collision cook are what
                # make a full-facet furniture map take minutes to open.
                # Surfaces are simplified, not thinned: keeping every Nth
                # facet left the Celisca furniture walls full of holes.
                try:
                    staged = stage_world_mesh(shape["mesh"])
                except Exception:
                    staged = ""
                if not staged or not staged.lower().endswith(".stl"):
                    skipped.append("mesh not convertible to STL: %s"
                                   % os.path.basename(shape["mesh"]))
                    continue
                shape = dict(shape, mesh=staged)
            elif shape["type"] == "heightmap":
                # Isaac has no heightfield collider here either, so the
                # terrain becomes a triangle mesh with the same metre layout
                # measured against Gazebo (see robot_lab_utils.heightfield).
                staged = self._stage_heightfield(shape)
                if not staged:
                    skipped.append("heightmap not convertible: %s"
                                   % os.path.basename(shape["heightmap"]))
                    continue
                shape = dict(shape, type="mesh", mesh=staged,
                             scale=[1.0, 1.0, 1.0],source_geometry='heightmap')
            loadable.append(shape)
        self.get_logger().info(
            "World '%s': %d static shape(s) for Isaac, %d skipped%s"
            % (os.path.basename(world_path), len(loadable), len(skipped),
               (" (%s)" % "; ".join(skipped[:3])) if skipped else ""))
        return loadable

    def _textured_visual_records(self, world_path, resolve):
        """(records, models): one ``textured_mesh`` record per staged part of
        each Collada visual, and the models they draw."""
        try:
            from robot_lab_utils.sdf_world import extract_static_shapes
            from robot_lab_utils.textured_mesh import stage_textured_parts
            visuals, _ = extract_static_shapes(world_path, resolve, prefer_visual=True)
        except Exception as exc:
            self.get_logger().warn("Textured visuals unavailable: %s" % exc)
            return [], set()
        records, drawn = [], set()
        for shape in visuals:
            if shape.get("element") != "visual" or shape["type"] != "mesh" \
                    or not shape["mesh"].lower().endswith(".dae"):
                continue
            try:
                parts = stage_textured_parts(shape["mesh"], shape.get("scale") or (1.0, 1.0, 1.0))
            except Exception as exc:
                self.get_logger().warn("Textured mesh %s not staged: %s" % (shape["mesh"], exc))
                continue
            for part in parts:
                records.append({"type": "textured_mesh", "model": shape["model"],
                                "obj": part["obj"], "texture": part["texture"], "rgba": part["rgba"],
                                "position": shape["position"], "orientation": shape["orientation"]})
            if parts:
                drawn.add(shape["model"])
        return records, drawn

    def _stage_heightfield(self, shape):
        """Heightmap -> cached STL, the only mesh format the runtime reads."""
        try:
            from robot_lab_utils.heightfield import heightfield_grid
        except ImportError:
            self.get_logger().warn(
                "robot_lab_utils.heightfield unavailable; heightmap skipped")
            return ""
        try:
            vertices, faces = heightfield_grid(shape)
        except Exception as exc:
            self.get_logger().warn(
                "heightmap %s: %s"
                % (os.path.basename(shape.get("heightmap", "")), exc))
            return ""
        cache = os.path.join(
            os.environ.get("ROBOT_LAB_RUNTIME_ROOT", tempfile.gettempdir()),
            "heightfields")
        os.makedirs(cache, exist_ok=True)
        digest = hashlib.sha1(
            open(shape["heightmap"], "rb").read()
            + str(shape["size"]).encode("utf-8")).hexdigest()[:12]
        target = os.path.join(cache, "terrain-%s.stl" % digest)
        if not os.path.isfile(target):
            _write_binary_stl(vertices, faces, target)
        return target

    def _drain_stdout(self):
        try:
            for _line in self._proc.stdout:
                pass
        except Exception:
            pass

    def _read_runtime(self):
        path = self._fifo_path
        if not path:
            return
        try:
            with open(path, "r") as fh:
                for line in fh:
                    # Keep draining until Kit closes its writer. Otherwise
                    # shutdown can block behind a full pipe of camera frames.
                    if self._stopping or not self.context.ok():
                        continue
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        msg = _renamed(json.loads(line), self._source_names)
                    except ValueError:
                        continue
                    ev = msg.get("event")
                    if ev == "ready":
                        root_offset = self._root_body_offset(
                            msg.get("root_body", ""))
                        with self._lock:
                            self._dofs = msg.get("dofs", [])
                            self._root_offset = root_offset
                            self._spawned = True
                        # Signal readiness (R2.3).
                        self._ready_wall = time.monotonic()
                        self._ready = True
                        self._ready_pub.publish(Bool(data=True))
                        self.get_logger().info(
                            "Isaac runtime ready (dofs=%s)" % self._dofs)
                    elif ev == "reset_done":
                        self._reset_error = msg.get('error')
                        if self._reset_error is None:
                            with self._lock:
                                self._state = None
                                if self._articulation is not None:
                                    self._articulation.reset()
                                    self._articulation_sim_time = None
                                    self._drive_hold.reset()
                                self._pose_twist.reset()
                                if self._drive.kind == "skid_steer":
                                    self._skid_pose_twist.reset()
                        self._reset_ack.set()
                    elif ev == "state":
                        with self._lock:
                            self._state = msg
                            self._articulation_feedback_wall = time.monotonic()
                        if msg.get('free_bodies'):
                            # Simulator truth for loose objects, as on MuJoCo and PyBullet.
                            from std_msgs.msg import String
                            if self._free_bodies_pub is None:
                                self._free_bodies_pub = self.create_publisher(String, '/simulation/free_bodies', 10)
                            self._free_bodies_pub.publish(String(data=json.dumps(msg['free_bodies'])))
                    elif ev == 'links':
                        # Truth for traced links: {name: [x, y, z, qw, qx, qy, qz]}.
                        from std_msgs.msg import String
                        if self._link_poses_pub is None:
                            self._link_poses_pub = self.create_publisher(String, '/simulation/link_poses', 10)
                        self._link_poses_pub.publish(String(data=json.dumps(msg['poses'])))
                    elif ev == 'amphibious':
                        self._publish_amphibious(msg)
                    elif ev == 'gait':
                        from std_msgs.msg import String
                        self._gait_contact_pub.publish(String(data=json.dumps(msg['contacts'],allow_nan=False)))
                        self._gait_terrain_pub.publish(String(data=json.dumps(msg['terrain'],allow_nan=False)))
                        with self._lock:
                            self._latest_gait = msg
                        self._publish_gait_plant_state()
                    elif ev == "scan":
                        self._publish_scan(msg)
                    elif ev == "rgbd":
                        self._publish_rgbd(msg)
                    elif ev == "log":
                        self.get_logger().info(
                            "Isaac runtime: %s" % msg.get("msg"))
                    elif ev == "error":
                        self.get_logger().error(
                            "Isaac runtime error: %s" % msg.get("message"))
                        break
                    elif ev == "exit":
                        break
        except Exception as e:
            if self.context.ok():
                self.get_logger().error("FIFO read failed: %s" % e)
        proc = self._proc
        if proc is not None:
            try:
                proc.stdin.close()
            except Exception:
                pass
            rc = proc.wait()
            if not self._stopping and self.context.ok():
                self.get_logger().warn("Isaac runtime exited (rc=%s)" % rc)

        with self._lock:
            self._proc = None
            self._spawned = True  # do not respawn a crashed Kit
        self._unlink_fifo()

    def _unlink_fifo(self):
        with self._lock:
            path, self._fifo_path = self._fifo_path, None
        if path:
            try:
                os.unlink(path)
            except OSError:
                pass

    def _publish_gait_plant_state(self):
        """Native diagnostics only; GaitController exclusively owns /gait/state."""
        with self._lock:
            state=dict(self._state or {})
            sample=dict(self._latest_gait or {})
        if not state or not sample:return
        message=dict(schema_version=1,sim_time=state.get('t'),position=state.get('pos'),
            orientation_xyzw=state.get('orn'),actual_contacts=sample.get('contacts'),
            terrain_observation=sample.get('terrain'),
            scope='Native plant diagnostics; operator lease/Arm/Stop belong to GaitController')
        self._gait_plant_pub.publish(String(data=json.dumps(message,allow_nan=False)))

    # ------------------------------------------------------------------
    def _on_reset(self, request, response):
        """Reset the simulation (R2.3)."""
        try:
            if self._proc is not None and self._proc.stdin is not None:
                # Clear stale drive commands before the worker restores state.
                self._twist = Twist()
                self._last_cmd_time = 0.0
                self._last_diff_sim_time = None
                if self._drive is not None:
                    self._drive.reset()
                self._reset_ack.clear()
                self._send(self._proc, '{"reset": true}\n', droppable=False)
                completed = self._reset_ack.wait(timeout=10)
                response.success = completed and self._reset_error is None
                response.message = ('Isaac physical reset acknowledged' if response.success else
                                    self._reset_error or 'Isaac reset acknowledgment timed out')
                if response.success:
                    self._reset_notifications.notify()
            else:
                response.success = False
                response.message = "Isaac runtime not running (offline mode)"
        except Exception as e:
            response.success = False
            response.message = f"Reset failed: {e}"
            self.get_logger().error(f"Reset failed: {e}")
        return response

    def _root_body_offset(self, root_body):
        """Pose of Isaac's articulation root body in the URDF root's frame.

        The other backends report the URDF root link; Isaac reports the root
        rigid body, which for Bumperbot is base_link, 0.033 m above
        base_footprint.  None when they are the same link or unknown.
        """
        try:
            frames, urdf_root = urdf_link_frames(self._urdf_text)
        except Exception:
            return None
        if not root_body or not urdf_root or root_body == urdf_root:
            return None
        offset = relative_frame(frames, root_body, urdf_root)
        if offset is not None:
            self.get_logger().info(
                "Isaac reports root body '%s'; odometry is re-expressed at "
                "URDF root '%s' (offset %s)"
                % (root_body, urdf_root,
                   [round(v, 4) for v in offset[0]]))
        return offset

    def _publish_rgbd(self, event):
        wrist = event.get('camera') == 'wrist'
        camera = self._wrist_camera if wrist else self._camera
        if camera is None:
            return
        try:
            frame = decode_rgbd_event(event)
        except (KeyError, TypeError, ValueError) as exc:
            if not self._camera_error_reported:
                self._camera_error_reported = True
                self.get_logger().warn("Malformed RGB-D frame from the Isaac "
                                       "runtime: %s" % exc)
            return
        t, rgb, depth = frame
        stamp = Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))
        optical = (camera_model.WORKCELL_RGBD_FRAME if 'workcell_pose' in camera
                   else self.get_parameter("wrist_camera_optical_frame").value if wrist
                   else self.get_parameter("camera_optical_frame").value)
        rgb_pub, depth_pub, info_pub = (self._wrist_pubs if wrist else
                                        (self._rgb_pub, self._depth_pub, self._camera_info_pub))
        rgb_pub.publish(image_msg(stamp, optical, rgb, "rgb8"))
        depth_pub.publish(image_msg(stamp, optical, depth, "32FC1"))
        info_pub.publish(camera_info_msg(
            stamp, optical, camera["width"], camera["height"],
            camera["horizontal_fov"]))

    def _publish_scan(self, event):
        ranges = [float(v) for v in (event.get("ranges") or [])]
        if not ranges:
            return
        t = float(event.get("t", 0.0))
        msg = LaserScan()
        msg.header.stamp = Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))
        msg.header.frame_id = self.get_parameter("laser_link_name").value
        msg.angle_increment = 2.0 * math.pi / len(ranges)
        msg.angle_min = -math.pi
        msg.angle_max = -math.pi + (len(ranges) - 1) * msg.angle_increment
        msg.scan_time = 1.0 / max(
            float(self.get_parameter("scan_rate").value), 0.1)
        msg.range_min = float(self.get_parameter("scan_range_min").value)
        msg.range_max = float(self.get_parameter("scan_range_max").value)
        msg.ranges = ranges
        self._scan_pub.publish(msg)

    def _publish_health(self):
        """Publish health status (R2.3)."""
        msg = DiagnosticArray()
        status = DiagnosticStatus()
        status.name = "isaac_spawner"
        status.hardware_id = "isaac"

        stalled = runtime_stall_seconds(
            self._ready_wall, self._articulation_feedback_wall, time.monotonic())
        if self._ready and self._proc is not None and stalled is not None:
            status.level = DiagnosticStatus.ERROR
            status.message = "runtime stalled: no physics state for %.0f s" % stalled
            if not self._stall_reported:
                self.get_logger().error(
                    "Isaac runtime stalled: ready, but no physics state for %.0f s; "
                    "odometry, scans and the clock are frozen. Restart the session." % stalled)
                self._stall_reported = True
        elif self._ready and self._proc is not None:
            if self._stall_reported:
                self.get_logger().info("Isaac runtime stepping again")
                self._stall_reported = False
            status.level = DiagnosticStatus.OK
            status.message = "running"
        elif self._proc is None:
            status.level = DiagnosticStatus.WARN
            status.message = "offline mode"
        else:
            status.level = DiagnosticStatus.ERROR
            status.message = "not ready"

        status.values.append(KeyValue(key="ready", value=str(self._ready)))
        status.values.append(KeyValue(key="dropped_writes", value=str(self._dropped_writes)))
        status.values.append(
            KeyValue(key="spawned", value=str(self._spawned)))
        status.values.append(
            KeyValue(key="offline", value=str(self._proc is None)))
        msg.status.append(status)
        self._health_pub.publish(msg)

    # ------------------------------------------------------------------
    def _publish(self):
        with self._lock:
            state = self._state
            dofs = list(self._dofs)
            root_offset = self._root_offset
            if state is not None:
                pos, orn, _, _ = body_odometry(
                    state.get('pos', [0.0, 0.0, 0.0]),
                    state.get('orn', [0.0, 0.0, 0.0, 1.0]),
                    state.get('lin', [0.0, 0.0, 0.0]),
                    state.get('ang', [0.0, 0.0, 0.0]), root_offset)
                # Contact-solver velocities on the SDK articulation can have
                # nonzero bias at a stationary pose. The ideal odometry twist
                # must integrate to the same native body poses as its pose.
                lin, ang = self._pose_twist.update(float(state.get('t', 0.0)), pos, orn)
        if state is None:
            return
        t = float(state.get("t", 0.0))
        stamp = Time(sec=int(t), nanosec=int((t - int(t)) * 1e9))
        jpos = state.get("jpos", [])
        jvel = state.get("jvel", [])

        clock_msg = RosClock()
        clock_msg.clock = stamp
        self._clock_pub.publish(clock_msg)
        if getattr(self, "_robot_free", False):
            return

        js = JointState()
        js.header.stamp = stamp
        js.name = dofs
        js.position = jpos
        js.velocity = jvel
        self._js_pub.publish(js)

        om = Odometry()
        om.header.stamp = stamp
        om.header.frame_id = "odom"
        om.child_frame_id = self._base_frame
        om.pose.pose.position = Point(x=pos[0], y=pos[1], z=pos[2])
        om.pose.pose.orientation = Quaternion(
            x=orn[0], y=orn[1], z=orn[2], w=orn[3])
        om.twist.twist.linear = Vector3(x=lin[0], y=lin[1], z=lin[2])
        om.twist.twist.angular = Vector3(x=ang[0], y=ang[1], z=ang[2])
        self._odom_pub.publish(om)

        im = Imu()
        im.header.stamp = stamp
        im.header.frame_id = self.get_parameter('imu_link_name').value
        im.orientation = Quaternion(
            x=orn[0], y=orn[1], z=orn[2], w=orn[3])
        im.orientation_covariance = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0,
                                     0.0, 0.0, 0.001]
        im.angular_velocity = Vector3(x=ang[0], y=ang[1], z=ang[2])
        im.angular_velocity_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0,
                                          0.0, 0.0, 0.01]
        im.linear_acceleration = Vector3(x=0.0, y=0.0, z=9.81)
        im.linear_acceleration_covariance = [0.1, 0.0, 0.0, 0.0, 0.1, 0.0,
                                             0.0, 0.0, 0.1]
        self._imu_pub.publish(im)

    def shutdown(self):
        self._stopping = True
        # A second signal from launch's escalation must not abort cleanup
        # half-way and leave Kit running.
        try:
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
        except ValueError:  # not the main thread (tests)
            pass
        proc = self._proc
        if proc is not None:
            outcome = _terminate_runtime(proc)
            try:
                self.get_logger().info("Isaac runtime stopped (%s)" % outcome)
            except Exception:
                pass
        self._unlink_fifo()


def main(args=None):
    # Keep ROS alive through the final FIFO publish and child cleanup.
    # The default SIGINT handler invalidates publishers from another thread.
    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rclpy.init(args=args, signal_handler_options=rclpy.SignalHandlerOptions.NO)
    # Stop (and take the runtime down) if the launch dies without stopping us.
    exit_with_parent()
    node = IsaacSpawner()
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.1)
    except (KeyboardInterrupt, SystemExit):
        pass
    except Exception as exc:  # ExternalShutdownException on launch SIGINT
        if exc.__class__.__name__ != "ExternalShutdownException":
            raise
    finally:
        node.shutdown()
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
