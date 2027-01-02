"""MuJoCo robot spawner node.

Loads a world + robot model, opens the MuJoCo passive viewer, runs the
physics step loop, and publishes the ROS 2 topics required by the
stack (joint_states, TF, odom, scan, imu, clock).
"""
import copy
import hashlib
import math
import contextlib
import json
import os
import re
import signal
import shutil
import struct
import subprocess
import tempfile
import sys
import threading
import time
import xml.etree.ElementTree as ET

import numpy as np

try:
    import mujoco
    import mujoco.viewer
except ImportError:
    # Graceful degradation: keep a module-like shim so that
    # ``mujoco.viewer is not None`` checks below remain valid without
    # crashing at import time (AttributeError: 'NoneType' has no 'viewer').
    import types
    mujoco = types.SimpleNamespace(viewer=None)

import rclpy

from robot_lab_utils.drive_kinematics import drive_from_config, parse_drive_config
from robot_lab_utils.process_lifetime import exit_with_parent
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Point, Quaternion, TransformStamped, Twist, Vector3
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock as RosClock
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, LaserScan
from std_msgs.msg import Bool, Float32MultiArray, Float64MultiArray, String
from std_srvs.srv import Trigger

from robot_lab_utils import camera_model
from robot_lab_mujoco.joint_effort import JointEffortCommand, mjcf_joint_dynamics
from robot_lab_utils.camera_msgs import camera_info_msg, image_msg
from robot_lab_utils.ros_frames import publish_fallback_scan_frame, sim_stamp
from robot_lab_utils.urdf_joints import driven_assembly_joints
from robot_lab_utils.urdf_articulation import effort_budget
from robot_lab_utils.urdf_base import fixed_to_world as _urdf_fixed_to_world
from robot_lab_utils.sim_frames import (
    urdf_link_frames,
    compose, invert, mounted_pose, offset_from_root, wxyz_from_xyzw, xyzw_from_wxyz,
    yaw_of)
from robot_lab_utils.go2_support import GO2_SUPPORT_GEOM_NAMES

_CAMERA_NAME = "robot_lab_rgbd"
_PICKUP_CAMERA_NAME = "robot_lab_pickup_rgbd"

# TF is published by the EKF (odom→base_footprint), not by the simulator spawner.
GRASP_IMPRATIO = 10.0   # friction-to-normal impedance ratio of _sticking_contacts
PAD_TIME_CONSTANT = 0.004  # s, contact time constant of the links in mujoco_firm_pads


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _xacro_to_urdf(xacro_path):
    result = subprocess.run(
        ["xacro", xacro_path],
        capture_output=True, text=True, timeout=30,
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


def _quat_from_yaw(yaw):
    return Quaternion(x=0.0, y=0.0,
                      z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def _rpy_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return Quaternion(
        x=sr * cp * cy - cr * sp * sy,
        y=cr * sp * cy + sr * cp * sy,
        z=cr * cp * sy - sr * sp * cy,
        w=cr * cp * cy + sr * sp * sy,
    )


# Fallback MJCF for differential-drive robots (box base + 2 wheel joints).
_FALLBACK_MJCF = """<mujoco model="fallback_robot">
  <option gravity="0 0 -9.81"/>
  <worldbody>
    <geom type="plane" size="10 10 0.1"/>
    <light diffuse="0.8 0.8 0.8" pos="0 0 3" dir="0 0 -1"/>
    <body name="base" pos="0 0 0.08">
      <joint name="free" type="free"/>
      <inertial pos="0 0 0" mass="0.8" diaginertia="0.01 0.01 0.01"/>
      <geom type="box" size="0.1 0.08 0.03" rgba="0.2 0.2 0.8 1"/>
      <body name="wheel_left" pos="0 0.07 -0.03">
        <inertial pos="0 0 0" mass="0.05" diaginertia="1e-5 2e-5 1e-5"/>
        <geom type="cylinder" size="0.033 0.02" rgba="0 0 1 1"/>
        <joint name="wheel_left_joint" type="hinge" axis="0 1 0"/>
      </body>
      <body name="wheel_right" pos="0 -0.07 -0.03">
        <inertial pos="0 0 0" mass="0.05" diaginertia="1e-5 2e-5 1e-5"/>
        <geom type="cylinder" size="0.033 0.02" rgba="0 0 1 1"/>
        <joint name="wheel_right_joint" type="hinge" axis="0 1 0"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <velocity joint="wheel_left_joint" ctrllimited="true" ctrlrange="-50 50"/>
    <velocity joint="wheel_right_joint" ctrllimited="true" ctrlrange="-50 50"/>
  </actuator>
</mujoco>
"""


# Mesh staging/conversion lives in robot_lab_utils so the PyBullet backend
# uses the identical pipeline (see robot_lab_utils/mesh_assets.py).  The
# historical private names are kept as aliases: they are what this module and
# its tests already reference.
from robot_lab_utils.mesh_assets import (  # noqa: E402
    _MUJOCO_MAX_STL_FACES,
    _WORLD_MAX_STL_FACES,
    _binary_stl_face_count,
    _cap_faces,
    _is_ascii_stl,
    _mesh_staging_dir,
    _parse_ascii_stl,
    _parse_collada_mesh,
    _read_binary_stl,
    _resolve_mesh_source,
    _stage_stl,
    _write_binary_stl,
    _write_placeholder_stl,
)


def _stage_meshes(urdf_text, pkg_map, cache_dir, base_dir=""):
    """Stage every URDF mesh into *cache_dir* and rewrite the URDF.

    - package:// URIs are resolved to real files (MuJoCo cannot read them);
    - Collada (.dae) meshes are converted to binary STL (MuJoCo only reads
      STL/OBJ/MSH) using the built-in minimal Collada parser;
    - meshes that are missing or unconvertible get a small placeholder box
      so the robot still loads and stays visible;
    - different source files with one name (visual/x.obj and collision/x.obj)
      get distinct staged names, or the first would stand in for the others.

    Returns (staged_urdf_text, notes, placeholder_count).
    """
    notes = []
    placeholders = 0
    try:
        root = ET.fromstring(urdf_text)
    except ET.ParseError as exc:
        return urdf_text, ["URDF XML parse error: %s" % exc], 0

    # MuJoCo names a mesh by its file name without the extension, so the stem
    # must be unique.  The first source keeps the plain name.
    owners = {}
    for mesh_elem in root.iter("mesh"):
        uri = mesh_elem.get("filename") or ""
        source = _resolve_mesh_source(uri, pkg_map, base_dir=base_dir)
        stem = re.sub(r"[^A-Za-z0-9_.-]+", "_",
                      os.path.splitext(os.path.basename(uri))[0] or "mesh")
        ext = os.path.splitext(uri)[1].lower()
        staged = ""
        if source and os.path.isfile(source):
            real = os.path.realpath(source)
            if owners.setdefault(stem, real) != real:
                stem += "_" + hashlib.sha256(real.encode()).hexdigest()[:8]
            if ext == ".stl":
                staged = os.path.join(cache_dir, stem + ".stl")
                if not os.path.exists(staged):
                    staged = _stage_stl(source, staged, notes, uri)
            elif ext in (".obj", ".msh"):
                staged = os.path.join(cache_dir, stem + ext)
                if not os.path.exists(staged):
                    try:
                        shutil.copyfile(source, staged)
                    except OSError:
                        staged = ""
            elif ext == ".dae":
                staged = os.path.join(cache_dir, stem + ".stl")
                if not os.path.exists(staged):
                    try:
                        verts, tris = _parse_collada_mesh(source)
                        verts, tris = _cap_faces(verts, tris)
                        _write_binary_stl(staged, verts, tris)
                    except Exception as exc:
                        notes.append(
                            "mesh '%s' not convertible (%s); placeholder used"
                            % (os.path.basename(uri), exc))
                        staged = ""
            else:
                notes.append("unsupported mesh format '%s' in '%s'"
                             % (ext, os.path.basename(uri)))
        if staged and os.path.isfile(staged):
            mesh_elem.set("filename", os.path.basename(staged))
        else:
            placeholder = os.path.join(cache_dir, "placeholder_box.stl")
            if not os.path.exists(placeholder):
                try:
                    _write_placeholder_stl(placeholder)
                except OSError:
                    pass
            if os.path.exists(placeholder):
                mesh_elem.set("filename", "placeholder_box.stl")
                placeholders += 1
                notes.append("mesh '%s' unavailable -> placeholder box"
                             % os.path.basename(uri))

    return ET.tostring(root, encoding="unicode"), notes, placeholders


def _repair_urdf_inertias(urdf_text):
    """Clamp non-physical masses/inertias so MuJoCo can import the model.

    Unitree's B-series URDFs ship <inertia ixx=... izz="..."/> full-matrix
    blocks with tiny/zero/negative eigenvalues (sensor links) that MuJoCo
    rejects even with balanceinertia enabled, which only repairs diagonal
    inertias.  Elements whose inertia matrix is not positive-definite are
    replaced by an isotropic matrix of the same magnitude, and non-positive
    masses are raised to a small bound.
    """
    def _float(value):
        try:
            return float(value)
        except (TypeError, ValueError):
            return None

    def _inertia_ok(ixx, ixy, ixz, iyy, iyz, izz):
        matrix = np.array([
            [ixx, ixy, ixz],
            [ixy, iyy, iyz],
            [ixz, iyz, izz],
        ], dtype=np.float64)
        eigenvalues = np.linalg.eigvalsh(matrix)
        return bool(np.all(np.isfinite(eigenvalues))
                    and np.min(eigenvalues) > 1e-13)

    try:
        root = ET.fromstring(urdf_text)
    except ET.ParseError:
        return urdf_text

    repaired = 0
    for inertial in root.iter("inertial"):
        mass_elem = inertial.find("mass")
        if mass_elem is not None:
            mass_value = _float(mass_elem.get("value"))
            if mass_value is None or mass_value <= 0.0:
                mass_elem.set("value", "1e-4")
                repaired += 1
        inertia = inertial.find("inertia")
        if inertia is None:
            continue
        ixx = _float(inertia.get("ixx"))
        ixy = _float(inertia.get("ixy"))
        ixz = _float(inertia.get("ixz"))
        iyy = _float(inertia.get("iyy"))
        iyz = _float(inertia.get("iyz"))
        izz = _float(inertia.get("izz"))
        if None in (ixx, ixy, ixz, iyy, iyz, izz):
            continue
        if _inertia_ok(ixx, ixy, ixz, iyy, iyz, izz):
            continue
        scale = max((ixx + iyy + izz) / 3.0, 1e-4)
        inertia.set("ixx", "%.6g" % scale)
        inertia.set("ixy", "0")
        inertia.set("ixz", "0")
        inertia.set("iyy", "%.6g" % scale)
        inertia.set("iyz", "0")
        inertia.set("izz", "%.6g" % scale)
        repaired += 1

    if not repaired:
        return urdf_text
    return ET.tostring(root, encoding="unicode")


def _inject_mujoco_compiler(urdf_text, mesh_dir):
    """Add or patch the MuJoCo URDF-compiler block (meshdir + inertia repair).

    Unitree URDFs already ship a ``<mujoco><compiler .../></mujoco>``
    extension block — in that case the existing block is patched in place
    (adding meshdir/strippath and inertia bounds) instead of duplicated.
    """
    try:
        root = ET.fromstring(urdf_text)
    except ET.ParseError:
        return urdf_text

    compiler_attrs = {
        "meshdir": mesh_dir.replace("\\", "/"),
        "strippath": "false",
        "discardvisual": "false",
        "balanceinertia": "true",
        "boundmass": "1e-4",
        "boundinertia": "1e-8",
    }

    existing = root.find("mujoco")
    if existing is not None:
        compiler = existing.find("compiler")
        if compiler is None:
            compiler = ET.SubElement(existing, "compiler")
        # meshdir/strippath/discardvisual must match the staged cache;
        # everything else (angle, balanceinertia...) is only filled in when
        # the URDF does not already carry a value.
        forced = ("meshdir", "strippath", "discardvisual")
        for key, value in compiler_attrs.items():
            if key in forced or not compiler.get(key):
                compiler.set(key, value)
        return ET.tostring(root, encoding="unicode")

    block = ET.Element("mujoco")
    compiler = ET.SubElement(block, "compiler")
    for key, value in compiler_attrs.items():
        compiler.set(key, value)
    # <mujoco> must follow <robot>'s opening tag as its first child.
    root.insert(0, block)
    return ET.tostring(root, encoding="unicode")


def _urdf_root_inertial(urdf_text):
    """Return the URDF root link's ``<inertial>`` as MJCF attributes (or None).

    The MuJoCo URDF importer welds the root link to the world and DROPS its
    ``<inertial>``, so the floating-base wrapper built on top of the export
    would otherwise infer mass/inertia from its collision geoms. For the
    Berkeley Humanoid Lite that produced a 4.830 kg uniform-box base at the
    box centre instead of the URDF's 4.444 kg with its tensor and CoM 35 mm
    lower - a plant the walking policy was not trained on.
    """
    try:
        root = ET.fromstring(urdf_text)
    except ET.ParseError:
        return None
    links = {link.get("name"): link for link in root.findall("link")}
    children = {joint.find("child").get("link")
                for joint in root.findall("joint")
                if joint.find("child") is not None}
    roots = [name for name in links if name not in children]
    if len(roots) != 1:
        return None
    inertial = links[roots[0]].find("inertial")
    if inertial is None:
        return None
    mass_elem = inertial.find("mass")
    inertia = inertial.find("inertia")
    if mass_elem is None or inertia is None:
        return None
    mass = float(mass_elem.get("value"))
    if not math.isfinite(mass) or mass <= 0:
        return None
    values = []
    for element in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"):
        value = float(inertia.get(element, 0.0))
        if not math.isfinite(value):
            return None
        values.append(value)
    origin = inertial.find("origin")
    xyz = origin.get("xyz", "0 0 0") if origin is not None else "0 0 0"
    rpy = origin.get("rpy", "0 0 0") if origin is not None else "0 0 0"
    pos = [float(v) for v in xyz.split()]
    angles = [float(v) for v in rpy.split()]
    if len(pos) != 3 or len(angles) != 3:
        return None
    attrs = {
        "pos": " ".join("%.10g" % v for v in pos),
        "mass": "%.10g" % mass,
    }
    roll, pitch, yaw = angles
    if any(abs(v) > 1e-12 for v in angles):
        # MJCF <inertial quat> orients the fullinertia frame (ZYX rpy here,
        # the URDF fixed-frame convention), (w, x, y, z) order.
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        attrs["quat"] = "%.10g %.10g %.10g %.10g" % (
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        )
    # MJCF fullinertia order is (ixx, iyy, izz, ixy, ixz, iyz).
    attrs["fullinertia"] = " ".join("%.10g" % v for v in values)
    return attrs


def _add_mechanical_couplings(mjcf_text, contract):
    """Joint equalities for mechanically linked articulation joints (one motor
    driving two fingers): follower = offset + multiplier * master."""
    couplings = {name: c for name, c in contract.couplings.items() if c.get('mechanical')}
    if not couplings:
        return mjcf_text
    root = ET.fromstring(mjcf_text)
    equality = root.find("equality")
    if equality is None:
        equality = ET.SubElement(root, "equality")
    for follower, coupling in couplings.items():
        attrs = {"joint1": follower, "joint2": coupling["joint"],
                 "polycoef": "%.10g %.10g 0 0 0" % (coupling["offset"], coupling["multiplier"])}
        if coupling.get('passive') or contract.config.get('mujoco_stiff_couplings'):
            # The unpowered followers must transmit the driver's force. The
            # default soft equality leaves these light links far behind it.
            # It also let the Robotiq 2F-85's pads lean 1.6 degrees under
            # their own squeeze, so they held a cube by one edge (2026-12-24).
            attrs.update(solref='0.004 1', solimp='0.9999 0.9999 0.001')
        ET.SubElement(equality, "joint", attrs)
    return ET.tostring(root, encoding="unicode")


# What a welded robot leaves under <worldbody>. A URDF whose root joint has an
# offset (the YuMi, 0.1 m up) arrives inside one <frame>.
_FIXED_BASE_TAGS = ("body", "geom", "site", "frame")


def _place_fixed_base(mjcf_text, x, y, z, yaw):
    """Move a welded robot's top-level bodies to the spawn pose (no joint)."""
    if not any(abs(v) > 1e-12 for v in (x, y, z, yaw)):
        return mjcf_text
    root = ET.fromstring(mjcf_text)
    worldbody = root.find("worldbody")
    if worldbody is None:
        return mjcf_text
    # quat, not euler: euler's unit depends on the compiler's angle setting.
    base = ET.Element("body", {"name": "fixed_base_spawn", "pos": "%.10g %.10g %.10g" % (x, y, z),
                               "quat": "%.10g 0 0 %.10g" % (math.cos(yaw / 2), math.sin(yaw / 2))})
    for child in [c for c in worldbody if c.tag in _FIXED_BASE_TAGS]:
        worldbody.remove(child)
        base.append(child)
    worldbody.append(base)
    return ET.tostring(root, encoding="unicode")


def _exclude_fixed_base_contacts(mjcf_text, links):
    """Exclude contacts between a welded robot's base and the named links.

    The importer fuses a welded base into the world, whose geoms MuJoCo tests
    against every body, even the base's own children. The convex hull of the
    YuMi's concave torso encloses both shoulders, so the first links of each
    arm start 4 cm inside it. Exclusions name bodies: the base geoms get one
    of their own, and the scenery still collides with these links.
    """
    if not links:
        return mjcf_text
    root = ET.fromstring(mjcf_text)
    worldbody = root.find("worldbody")
    if worldbody.find(".//freejoint") is not None:
        raise ValueError("mujoco_base_contact_exclusions is for a robot welded to the world")
    known = {body.get("name") for body in worldbody.iter("body")}
    if not set(links) <= known:
        raise ValueError("Base contact exclusion names unknown links: %s" % sorted(set(links) - known))
    parent = next((body for body in worldbody if body.get("name") == "fixed_base_spawn"), worldbody)
    base = ET.Element("body", {"name": "fixed_base_links"})
    for child in [c for c in parent if c.tag in _FIXED_BASE_TAGS]:
        parent.remove(child)
        base.append(child)
    parent.append(base)
    contact = root.find("contact")
    if contact is None:
        contact = ET.SubElement(root, "contact")
    for link in links:
        ET.SubElement(contact, "exclude", {"body1": "fixed_base_links", "body2": link})
    return ET.tostring(root, encoding="unicode")


def _exclude_link_contacts(mjcf_text, pairs):
    """Exclude contacts between the named pairs of a robot's own links.

    For links whose collision meshes meet inside the joint range the source
    declares: the necks of NASA's R2 upper bodies turn +-1.22 rad there, and
    their meshes touch the chest from 0.25 rad.
    """
    if not pairs:
        return mjcf_text
    root = ET.fromstring(mjcf_text)
    known = {body.get("name") for body in root.find("worldbody").iter("body")}
    for pair in pairs:
        if not isinstance(pair, (list, tuple)) or len(pair) != 2 or pair[0] == pair[1]:
            raise ValueError("A contact exclusion names two different links: %s" % (pair,))
        if not set(pair) <= known:
            raise ValueError("Contact exclusion names unknown links: %s" % sorted(set(pair) - known))
    contact = root.find("contact")
    if contact is None:
        contact = ET.SubElement(root, "contact")
    for body1, body2 in pairs:
        ET.SubElement(contact, "exclude", {"body1": body1, "body2": body2})
    return ET.tostring(root, encoding="unicode")


def _add_floating_base(mjcf_text, robot_name="robot", root_inertial=None):
    """Give an imported robot a floating base so it can move.

    MuJoCo's URDF importer welds the root link to the world (URDF has no
    notion of a floating base), which leaves every wheeled/legged robot
    pinned in place and makes /cmd_vel do nothing.  Wrapping the robot's
    worldbody content in a single body that carries a ``<freejoint/>`` gives
    the base the 6 DOF the physics loop and the odometry publisher expect.

    A model that already has a free joint is returned unchanged.
    """
    try:
        root = ET.fromstring(mjcf_text)
    except ET.ParseError:
        return mjcf_text

    worldbody = root.find("worldbody")
    if worldbody is None or not len(worldbody):
        return mjcf_text

    for element in root.iter():
        if element.tag == "freejoint":
            return mjcf_text
        if element.tag == "joint" and element.get("type") == "free":
            return mjcf_text

    # Lights and cameras stay in the world; everything else rides the base.
    movable = [child for child in list(worldbody)
               if child.tag not in ("light", "camera")]
    if not movable:
        return mjcf_text

    base = ET.Element("body", {"name": "%s_base" % robot_name})
    ET.SubElement(base, "freejoint", {"name": "%s_freejoint" % robot_name})
    # Restore the URDF root link's inertial on the wrapper (see
    # _urdf_root_inertial): the importer dropped it, and a wrapper without an
    # explicit inertial gets its mass/inertia INFERRED from its collision
    # geoms - for the BHL a 4.830 kg uniform box at the box centre instead of
    # the URDF's 4.444 kg with its tensor and CoM 35 mm lower.
    if root_inertial:
        ET.SubElement(base, "inertial", root_inertial)
    else:
        # Fallback for importers that DO keep the root inertial on the first
        # movable child (the welded root-link body): hoist it so the wrapper
        # does not end up with two inertials or lose it entirely.
        first = movable[0]
        if first.tag == "body":
            root_inertial_elem = first.find("inertial")
            if root_inertial_elem is not None:
                base.append(copy.deepcopy(root_inertial_elem))
    for child in movable:
        worldbody.remove(child)
        base.append(child)
    worldbody.append(base)
    return ET.tostring(root, encoding="unicode")


def _emit_log(logger, level, message):
    """Log *message* at *level* through an rclpy (or stdlib-style) logger.

    rclpy caches the severity used at each logging call site and raises
    "Logger severity cannot be changed between calls" when the same site logs
    at a different level.  Routing every level through one
    ``getattr(logger, level)(message)`` line therefore made any warning
    followed by an info message abort the spawn: the Berkeley Humanoid Lite
    logs an inertia-repair warning and then "import OK", and failed on every
    attempt.  Each severity has its own call site here.
    """
    if logger is None:
        return
    if level == "error":
        logger.error(message)
    elif level in ("warning", "warn"):
        logger.warning(message)
    elif level == "debug":
        logger.debug(message)
    else:
        logger.info(message)


def _exclude_wheel_housing_contacts(mjcf_text, wheel_joints):
    """Explicit base/wheel-assembly exclusion for convex CAD wheel housings.

    Rest-pose overlap discovery misses rollers that enter the chassis convex
    hull only after the hub turns. Preserve all environment and unrelated
    self contacts; exclude just the chassis against each driven subtree.
    Activated only by a declared per-model physical adapter.
    """
    root=ET.fromstring(mjcf_text)
    base=root.find('worldbody/body')
    if base is None or not base.get('name'):
        raise ValueError('Wheel-housing exclusion requires a named robot root')
    bodies={joint.get('name'):body for body in base.iter('body') for joint in body.findall('joint')}
    contact=root.find('contact')
    if contact is None:contact=ET.SubElement(root,'contact')
    existing={tuple(sorted([e.get('body1'),e.get('body2')])) for e in contact.findall('exclude')}
    for joint in wheel_joints:
        if joint not in bodies:raise ValueError('Missing wheel-housing joint: '+joint)
        wheel=bodies[joint]
        for body in wheel.iter('body'):
            name=body.get('name')
            if not name or body is base:raise ValueError('Invalid driven body subtree')
            pair=tuple(sorted([base.get('name'),name]))
            if pair not in existing:
                ET.SubElement(contact,'exclude',body1=pair[0],body2=pair[1]);existing.add(pair)
    return ET.tostring(root,encoding='unicode')


def _exclude_rest_pose_self_contacts(mjcf_text, logger=None):
    """Exclude robot body pairs that already interpenetrate at the rest pose.

    MuJoCo only auto-excludes parent<->child contacts. Some vendored
    descriptions ship collision meshes that overlap between bodies further
    apart in the tree: the Unitree H1-2 hand starts with its 1.9 g thumb
    links 3-5 mm inside the wrist link (a grandparent), so the very first
    contact force on a near-massless finger drives the solver to
    "Nan, Inf or huge value in QACC" on the first step.

    An overlap that exists at the model's own reference configuration is a
    description defect, not a collision the robot can resolve, so exactly
    those pairs get a <contact><exclude/>.  Legitimate self-collision (legs,
    arms meeting during motion) stays enabled, and masses, inertias and
    joint dynamics are left untouched.
    """


    if not hasattr(mujoco, "MjModel"):
        return mjcf_text
    try:
        root = ET.fromstring(mjcf_text)
        model = mujoco.MjModel.from_xml_string(mjcf_text)
    except Exception:
        return mjcf_text

    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    pairs = set()
    for index in range(data.ncon):
        contact = data.contact[index]
        if contact.dist >= -1e-4:  # touching, not interpenetrating
            continue
        body1 = model.geom_bodyid[contact.geom1]
        body2 = model.geom_bodyid[contact.geom2]
        if body1 == 0 or body2 == 0 or body1 == body2:
            continue
        name1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body1)
        name2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body2)
        if name1 and name2:
            pairs.add(tuple(sorted((name1, name2))))
    if not pairs:
        return mjcf_text

    contact_section = root.find("contact")
    if contact_section is None:  # an empty element is falsy; compare to None
        contact_section = ET.SubElement(root, "contact")
    for name1, name2 in sorted(pairs):
        ET.SubElement(contact_section, "exclude",
                      {"body1": name1, "body2": name2})
    _emit_log(logger, "warning",
         "MuJoCo: excluded %d self-contact pair(s) that interpenetrate at the "
         "rest pose: %s" % (len(pairs), ", ".join("%s/%s" % pair
                                                  for pair in sorted(pairs))))
    return ET.tostring(root, encoding="unicode")


# The two lights of a generated world shine from above, which leaves walls
# facing a robot camera almost unlit (grey standard deviation 18 against
# 52-63 in the other simulators, R7.2).  A headlight lights what the camera
# sees; it changes rendering only.
_WORLD_HEADLIGHT = {"ambient": "0.35 0.35 0.35", "diffuse": "0.45 0.45 0.45",
                    "specular": "0.05 0.05 0.05"}


def _add_headlight(root):
    visual = root.find("visual")
    if visual is None:
        visual = ET.SubElement(root, "visual")
    headlight = visual.find("headlight")
    if headlight is None:
        headlight = ET.SubElement(visual, "headlight")
    for key, value in _WORLD_HEADLIGHT.items():
        headlight.attrib.setdefault(key, value)


def _world_sdf_for(world_mjcf):
    """The SDF world a generated MJCF came from (gen_mjcf_worlds.py layout:
    <share>/mjcf/<name>.xml from <share>/maps/<name>/worlds/<name>.world)."""
    name = os.path.splitext(os.path.basename(world_mjcf))[0]
    share = os.path.dirname(os.path.dirname(os.path.abspath(world_mjcf)))
    path = os.path.join(share, "maps", name, "worlds", name + ".world")
    return path if os.path.isfile(path) else None


def _add_world_visuals(root, sdf_world, logger=None):
    """Draw world models from their Collada visual meshes (R7.2, 2026-10-16).

    A generated world carries the SDF collision geometry only, in one grey.
    For every model whose visuals are Collada meshes this adds ``visual_*``
    geoms (drawn, never collided or ranged) and moves the model's collision
    geoms out of the rendered groups: meshes to group 4 (their ray proxies
    hold the triangles), primitives to group 3 (range sensors see it).  The
    generated geoms follow the SDF shape order (gen_mjcf_worlds.py), after
    an optional fallback plane; a world that does not match is left as is.
    Returns the number of visual geoms added.
    """
    from robot_lab_utils.sdf_world import extract_static_shapes, uri_resolver
    from robot_lab_mujoco.world_collision import VISUAL_PREFIX, WORLD_HIDDEN_GROUP, WORLD_RAY_GROUP
    from ament_index_python.packages import get_package_share_directory
    model_dirs = []
    try:
        model_dirs.append(os.path.join(get_package_share_directory("robot_lab_models"), "models"))
    except Exception:
        pass
    resolve = uri_resolver(model_dirs, get_package_share_directory)
    collision, _ = extract_static_shapes(sdf_world, resolve)
    visuals, _ = extract_static_shapes(sdf_world, resolve, prefer_visual=True)
    visuals = [shape for shape in visuals if shape.get("element") == "visual"
               and shape["type"] == "mesh" and shape["mesh"].lower().endswith(".dae")]
    worldbody = root.find("worldbody")
    if not visuals or worldbody is None:
        return 0
    geoms = worldbody.findall("geom")
    offset = len(geoms) - len(collision)
    if offset not in (0, 1):
        _emit_log(logger, "warn", "World MJCF has %d geoms for %d SDF shapes; textured "
                  "visuals not added." % (len(geoms), len(collision)))
        return 0
    if offset == 1 and geoms[0].get("type") == "plane" and geoms[0].get("contype") == "0":
        # The generator's visual-only fallback plane lies at z = 0, coplanar
        # with a floor model's visual (small_house's wood floor drew grey).
        x, y, z = (float(v) for v in (geoms[0].get("pos") or "0 0 0").split())
        geoms[0].set("pos", "%g %g %g" % (x, y, z - 0.005))
    textured_models = {shape["model"] for shape in visuals}
    for index, (shape, geom) in enumerate(zip(collision, geoms[offset:])):
        if shape.get("model") in textured_models and geom.get("contype") != "0":
            geom.set("name", "hide_%d" % index)
            geom.set("group", str(WORLD_HIDDEN_GROUP if geom.get("type") == "mesh" else WORLD_RAY_GROUP))
    asset = root.find("asset")
    if asset is None:
        asset = ET.Element("asset")
        root.insert(list(root).index(worldbody), asset)
    names = {}
    for index, shape in enumerate(visuals):
        scale = " ".join("%.6g" % value for value in shape["scale"])
        key = (shape["mesh"], scale)
        if key not in names:
            names[key] = "%smesh_%d" % (VISUAL_PREFIX, len(names))
            ET.SubElement(asset, "mesh", name=names[key], file=shape["mesh"], scale=scale)
        ET.SubElement(worldbody, "geom", {
            "name": "%s%d" % (VISUAL_PREFIX, index), "type": "mesh", "mesh": names[key],
            "pos": "%.6g %.6g %.6g" % tuple(shape["position"]),
            "quat": "%.6g %.6g %.6g %.6g" % tuple(shape["orientation"]),
            "contype": "0", "conaffinity": "0", "group": "2"})
    return len(visuals)


def _stage_textured_visuals(root, logger=None):
    """Replace each ``visual_*`` world mesh with its textured parts.

    Each becomes one geom per material, with an OBJ part, a texture and a
    material (robot_lab_utils.textured_mesh).  Returns the names of the
    mesh assets replaced; any other visual mesh is staged untextured by the
    caller.
    """
    from robot_lab_mujoco.world_collision import VISUAL_PREFIX
    from robot_lab_utils.textured_mesh import content_key, stage_textured_parts
    asset_root, worldbody = root.find("asset"), root.find("worldbody")
    if asset_root is None or worldbody is None:
        return set()
    parts_of, textures = {}, set()
    for mesh in list(asset_root.findall("mesh")):
        name = mesh.get("name") or ""
        if not name.startswith(VISUAL_PREFIX) or not mesh.get("file"):
            continue
        try:
            scale = [float(v) for v in (mesh.get("scale") or "1 1 1").split()]
            parts = stage_textured_parts(mesh.get("file"), scale)
        except Exception as exc:
            _emit_log(logger, "warn", "Textured mesh %s not staged (%s); drawn untextured."
                      % (mesh.get("file"), exc))
            parts = []
        if not parts:
            continue
        parts_of[name] = parts
        asset_root.remove(mesh)
        for number, part in enumerate(parts):
            part_name = "%s_p%d" % (name, number)
            ET.SubElement(asset_root, "mesh", name=part_name, file=part["obj"],
                          inertia="shell", maxhullvert="4")
            material = {"name": part_name + "_mat",
                        "rgba": " ".join("%.4g" % v for v in part["rgba"])}
            if part["texture"]:
                texture = "vtex_" + content_key(part["texture"])
                if texture not in textures:
                    textures.add(texture)
                    ET.SubElement(asset_root, "texture", name=texture, type="2d",
                                  file=part["texture"])
                material["texture"] = texture
            ET.SubElement(asset_root, "material", **material)
    for geom in list(worldbody.findall("geom")):
        parts = parts_of.get(geom.get("mesh"))
        if not parts:
            continue
        position = list(worldbody).index(geom)
        worldbody.remove(geom)
        for number in range(len(parts)):
            attributes = {key: value for key, value in geom.attrib.items() if key != "rgba"}
            attributes.update(name="%s_p%d" % (geom.get("name"), number),
                              mesh="%s_p%d" % (geom.get("mesh"), number),
                              material="%s_p%d_mat" % (geom.get("mesh"), number))
            worldbody.insert(position + number, ET.Element("geom", attributes))
    if parts_of:
        _emit_log(logger, "info", "MuJoCo textured visuals: %d mesh(es), %d part(s), %d texture(s)."
                  % (len(parts_of), sum(len(p) for p in parts_of.values()), len(textures)))
    return set(parts_of)


def _stage_world_meshes(mjcf_text, logger=None, sdf_world=None):
    """Convert a world MJCF's mesh assets into formats MuJoCo can load.

    Generated world MJCF (robot_lab_maps/mjcf/*.xml) points straight at the
    files the Gazebo world uses, which for the vendored Gazebo model library
    are Collada (.DAE).  MuJoCo reads only STL/OBJ/MSH, so each mesh is
    converted once into the same content-addressed cache the robot meshes
    use, and the MJCF is rewritten to reference the staged file.

    Meshes that cannot be converted become a small placeholder box, so one
    bad asset never costs the whole world.
    """


    try:
        root = ET.fromstring(mjcf_text)
    except ET.ParseError:
        return mjcf_text

    _add_headlight(root)
    if sdf_world:
        try:
            added = _add_world_visuals(root, sdf_world, logger)
        except Exception as exc:
            added = 0
            _emit_log(logger, "warn", "World visuals not added (%s)." % exc)
        if added:
            _emit_log(logger, "info", "MuJoCo world visuals: %d Collada visual geom(s)." % added)
    assets = [mesh for mesh in root.iter("mesh") if mesh.get("file")]
    if not assets:
        return ET.tostring(root, encoding="unicode")

    from robot_lab_utils.mesh_assets import stage_world_mesh
    textured = _stage_textured_visuals(root, logger)
    # Meshes of loose (free-jointed) bodies collide as their convex hulls;
    # gen_mjcf_worlds already split concave ones into convex parts.
    loose = {geom.get("mesh") for body in root.iter("body")
             if body.find("freejoint") is not None for geom in body.iter("geom") if geom.get("mesh")}
    for mesh in assets:
        if mesh.get("name") in textured:
            continue
        source = mesh.get("file") or ""
        mesh.set("file", stage_world_mesh(source, mujoco_format=True))
        if mesh.get("name") in loose:
            continue
        # Static scenery: these are visual/raycast triangles; rigid flex below
        # owns contact. A detailed convex hull adds cost but cannot represent
        # an open room. On a loose body this cap made a payload's collision a
        # tetrahedron (2026-12-07: an arch part tilted 11 degrees at rest).
        mesh.set("maxhullvert", "4")

    from robot_lab_mujoco.world_collision import add_ray_proxies, add_static_mesh_collisions
    collision_meshes = add_static_mesh_collisions(root)
    if collision_meshes:
        _emit_log(logger, "info", "MuJoCo static triangle collision: %d mesh(es)." % collision_meshes)
    proxies = add_ray_proxies(root)
    if proxies:
        _emit_log(logger, "info", "MuJoCo range-sensor proxies: %d world mesh piece(s)." % proxies)

    return ET.tostring(root, encoding="unicode")


def _native_joint_dynamics(model_path, names):
    """Read joint losses from the robot's own MJCF next to its description.

    The URDF's ``<dynamics damping="5.0">`` is a Gazebo stabiliser, not a
    property of the robot: its own MJCF - the model its balance law and
    walking policy were validated on - declares ``frictionloss="0.1"``,
    ``armature="0.005"`` and no damping at all.  A plant imported from the
    URDF therefore ran different joint dynamics than the controllers expect
    (the R5.3 walking-policy plant divergence), so the effort path mirrors
    the MJCF values instead.

    Looks for ``mjcf/*.xml`` beside the description directory (a scene file
    only ``<include>``s the robot file, so parsing it yields no joint element
    and it is skipped naturally) and returns ``(path, {joint: {loss: value}})``
    for the first file that names every configured effort joint, or
    ``(None, None)`` when no file does.
    """
    directory = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(str(model_path)))),
        "mjcf")
    if not os.path.isdir(directory):
        return None, None
    wanted = set(names)
    for entry in sorted(os.listdir(directory)):
        if not entry.endswith(".xml"):
            continue
        path = os.path.join(directory, entry)
        try:
            with open(path, "r") as handle:
                losses = mjcf_joint_dynamics(handle.read())
        except (ET.ParseError, OSError, ValueError):
            continue
        if wanted <= set(losses):
            return path, {name: losses[name] for name in names}
    return None, None


def _hide_collision_proxies(mjcf_text, logger=None):
    """Move collision geoms into MuJoCo's hidden collision group (3).

    MuJoCo's URDF import keeps the physics geometry (URDF ``<collision>``) in
    geom group 0 — a group the viewer draws — next to the visual meshes it
    puts in group 1.  A viewer therefore draws every link twice: the mesh and
    its collision proxy, which for these descriptions is an axis-rotated
    box/cylinder (reported as "the robot is copied twice and pasted
    orthogonally").  Group 3 is the conventional collision group: hidden by
    default, one checkbox away in the viewer's Rendering tab, and irrelevant
    to physics.  Bodies with no visual geometry keep their geoms visible, so
    a primitive-only description does not turn invisible.
    """
    try:
        root = ET.fromstring(mjcf_text)
    except ET.ParseError:
        return mjcf_text
    hidden = 0
    for body in root.iter("body"):
        geoms = body.findall("geom")
        visual = [geom for geom in geoms
                  if geom.get("contype") == "0"
                  and geom.get("conaffinity") == "0"]
        if not visual:
            continue
        for geom in geoms:
            if geom in visual:
                continue
            if geom.get("group") in (None, "", "0"):
                geom.set("group", "3")
                hidden += 1
    if not hidden:
        return mjcf_text
    _emit_log(logger, "info",
              "MuJoCo: %d collision proxy geom(s) moved to group 3 "
              "(viewer Rendering tab to show them)." % hidden)
    return ET.tostring(root, encoding="unicode")


def _contact_geoms(urdf_text):
    """Keep explicitly authored link friction through fixed-link fusion."""
    from robot_lab_utils.urdf_contact import gazebo_link_friction
    friction = gazebo_link_friction(urdf_text)
    root = ET.fromstring(urdf_text)
    geoms = {}
    for link in root.findall('link'):
        if link.get('name') not in friction:
            continue
        for index, collision in enumerate(link.findall('collision')):
            name = collision.get('name') or link.get('name') + '_contact_' + str(index)
            collision.set('name', name)
            geoms[name] = min(1.0, max(0.0, friction[link.get('name')]))
    return ET.tostring(root, encoding='unicode'), geoms


def _apply_contact_geoms(mjcf_text, friction):
    root = ET.fromstring(mjcf_text)
    for geom in root.iter('geom'):
        if geom.get('name') in friction:
            geom.set('friction', '%g 0.005 0.0001' % friction[geom.get('name')])
            # Otherwise MuJoCo combines the caster's low friction with the
            # floor using max(), turning a rolling support into a sticky skid.
            geom.set('priority', '1')
    return ET.tostring(root, encoding='unicode')


def _build_mjcf_from_urdf(urdf_text, pkg_map, logger=None, robot_name="",
                          base_dir="", preserve_fixed_root=None):
    """Convert a prepared URDF into MJCF via MuJoCo's URDF importer.

    Mesh staging (package:// resolution, DAE->STL conversion) happens first
    so the importer sees a self-contained model.  Failures are reported
    with the real MuJoCo error; the generic diff-drive template is a loud
    last resort, never a silent substitution (which previously made most
    robots appear as a box in the viewer).

    The importer drops the inertia of the root link and of everything fixed
    to it. ``preserve_fixed_root`` None restores what the URDF authors there;
    True also refuses a description that authors none; False restores the root
    link alone, as before December 23, 2026 (an empty base_footprint root then
    weighs what its collision shapes would at 1000 kg/m3), for comparisons.
    Unless False, a fixed link without <inertial> on a moving link is massless
    as well instead of getting such an inferred mass (mujoco_source_mass).
    """


    if mujoco is None or not hasattr(mujoco, "MjSpec"):
        _emit_log(logger, "error", "mujoco (>=3.2 with MjSpec) not importable; "
                      "using fallback MJCF template.")
        return _FALLBACK_MJCF

    tmp = None
    try:
        cache_dir = _mesh_staging_dir(robot_name, urdf_text)
        urdf_text, notes, placeholders = _stage_meshes(
            urdf_text, pkg_map, cache_dir, base_dir=base_dir)
        for note in notes:
            _emit_log(logger, "warning", "MuJoCo mesh staging: " + note)
        if preserve_fixed_root is not False:
            from robot_lab_utils.urdf_inertia import mujoco_source_mass
            urdf_text = mujoco_source_mass(urdf_text)
        repaired = urdf_text
        urdf_text = _repair_urdf_inertias(urdf_text)
        if urdf_text != repaired:
            _emit_log(logger, "warning", "MuJoCo inertia repair: clamped non-physical "
                            "mass/inertia entries.")
        urdf_text = _inject_mujoco_compiler(urdf_text, cache_dir)
        urdf_text, contact_friction = _contact_geoms(urdf_text)
        urdf_text = _strip_gazebo_tags(urdf_text)

        tmp = tempfile.NamedTemporaryFile(
            suffix=".urdf", delete=False, mode="w"
        )
        tmp.write(urdf_text)
        tmp.close()
        spec = mujoco.MjSpec.from_file(tmp.name)
        if preserve_fixed_root:
            from robot_lab_utils.urdf_inertia import fixed_root_inertial
            root_inertia=fixed_root_inertial(urdf_text)
        elif preserve_fixed_root is None and not _urdf_fixed_to_world(urdf_text):
            from robot_lab_utils.urdf_inertia import fixed_root_inertial
            try:
                root_inertia=fixed_root_inertial(urdf_text)
            except (ValueError, AttributeError, KeyError) as exc:
                _emit_log(logger, "warning", "Base inertia not restored from the source: %s" % exc)
                root_inertia=_urdf_root_inertial(urdf_text)
        else:
            root_inertia=_urdf_root_inertial(urdf_text)
        if _urdf_fixed_to_world(urdf_text):
            # A fixed-base arm: no free joint (it would stand loose on the floor).
            mjcf = spec.to_xml()
        else:
            mjcf = _add_floating_base(
                spec.to_xml(), robot_name or "robot",
                root_inertial=root_inertia)
        mjcf = _apply_contact_geoms(mjcf, contact_friction)
        mjcf = _hide_collision_proxies(mjcf, logger=logger)
        mjcf = _exclude_rest_pose_self_contacts(mjcf, logger=logger)
        if placeholders:
            _emit_log(logger, "warning",
                 "MuJoCo URDF import OK with %d placeholder geom(s); "
                 "some meshes could not be converted." % placeholders)
        else:
            _emit_log(logger, "info", "MuJoCo URDF import OK (all meshes staged).")
        return mjcf
    except Exception as exc:
        _emit_log(logger, "error",
             "MuJoCo URDF import failed (%s); using fallback diff-drive "
             "template.%s" % (
                 exc,
                 " Staged URDF kept at %s." % tmp.name if tmp else ""))
        return _FALLBACK_MJCF
    finally:
        if tmp is not None:
            try:
                os.unlink(tmp.name)
            except Exception:
                pass


# ---------------------------------------------------------------------------
# ROS 2 Node
# ---------------------------------------------------------------------------

def _add_wheel_velocity_actuators(mjcf_text, joint_names, force_limit=5.0,
                                  armature=0.005, velocity_gain=1.0):
    """Give the named wheel joints velocity actuators when they have none.

    MuJoCo's URDF importer creates no actuators, so every imported wheeled
    robot ignored /cmd_vel: the control loop drives a velocity actuator per
    wheel joint and found none.  The force limit mirrors the PyBullet
    bridge's 5 N*m velocity control.

    The driven joints also get rotor inertia (``armature``) when they have
    none.  A bare 53 g wheel has ~3e-5 kg*m^2 about its axle, and a velocity
    servo with gain kv is only stable while kv * timestep / inertia stays
    well below 2; at MuJoCo's 2 ms step it was ~130, the wheels spun up to
    300 rad/s from a zero command and the robot tumbled.  0.005 kg*m^2 is a
    small geared motor's reflected rotor inertia.  Joints that are absent or
    already actuated are left alone. Small imported bases can explicitly
    choose a lower, stable gain/inertia pair through their drive profile;
    the existing defaults stay unchanged for other robots.
    """
    for name, value, positive in [('armature', armature, False),
                                  ('velocity gain', velocity_gain, True)]:
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(value) or value < 0 or positive and value == 0:
            raise ValueError('Wheel '+name+' must be finite and '+('positive' if positive else 'nonnegative'))
    try:
        root = ET.fromstring(mjcf_text)
    except ET.ParseError:
        return mjcf_text
    hinges = {joint.get("name") for joint in root.iter("joint")
              if joint.get("name") and joint.get("type", "hinge") == "hinge"}
    for joint in root.iter("joint"):
        if joint.get("name") in joint_names and joint.get("name") in hinges \
                and not joint.get("armature"):
            joint.set("armature", "%g" % armature)
    actuator = root.find("actuator")
    actuated = set()
    if actuator is not None:
        actuated = {child.get("joint") for child in actuator
                    if child.get("joint")}
    missing = [name for name in joint_names
               if name in hinges and name not in actuated]
    if not missing:
        return mjcf_text
    if actuator is None:
        actuator = ET.SubElement(root, "actuator")
    for name in missing:
        ET.SubElement(actuator, "velocity", {
            "name": name + "_velocity", "joint": name, "kv": "%g" % velocity_gain,
            "ctrllimited": "true", "ctrlrange": "-50 50",
            "forcelimited": "true",
            "forcerange": "%g %g" % (-force_limit, force_limit),
        })
    return ET.tostring(root, encoding="unicode")


def _add_steer_position_actuators(mjcf_text, joint_names, kp=50.0,
                                  force_limit=10.0, armature=0.01):
    """Position servos for a car's steering joints (none are imported).

    Critically damped (dampratio 1), with rotor inertia on the joint so the
    servo stays stable at the physics step (see the wheel actuators).
    """
    try:
        root = ET.fromstring(mjcf_text)
    except ET.ParseError:
        return mjcf_text
    hinges = {joint.get("name"): joint for joint in root.iter("joint")
              if joint.get("name") and joint.get("type", "hinge") == "hinge"}
    missing = [name for name in joint_names if name in hinges]
    if not missing:
        return mjcf_text
    actuator = root.find("actuator")
    if actuator is None:
        actuator = ET.SubElement(root, "actuator")
    for name in missing:
        if not hinges[name].get("armature"):
            hinges[name].set("armature", "%g" % armature)
        ET.SubElement(actuator, "position", {
            "name": name + "_position", "joint": name, "kp": "%g" % kp,
            "dampratio": "1", "forcelimited": "true",
            "forcerange": "%g %g" % (-force_limit, force_limit),
        })
    return ET.tostring(root, encoding="unicode")


def _add_camera_to_base(mjcf_text, name, offset, fovy_degrees, urdf=None, link=None):
    """Attach a camera to its nearest retained URDF ancestor, or legacy base.

    *offset* is the camera link (x forward, z up) in the base frame, from
    ``sim_frames.offset_from_root``; MJCF cameras look along -z with +y up.
    With a URDF/link, fixed ancestors may be fused but movable ones must be
    retained: a head camera must follow actual head/torso physics. A missing
    movable carrier is an error, never a zero-pose base-camera substitute.
    Legacy callers without these arguments retain the base mount.
    """
    try:
        root = ET.fromstring(mjcf_text)
    except ET.ParseError:
        return mjcf_text
    if any(camera.get("name") == name for camera in root.iter("camera")):
        return mjcf_text
    base = None
    for body in root.iter("body"):
        if body.find("freejoint") is not None or any(
                joint.get("type") == "free" for joint in body.findall("joint")):
            base = body
            break
    if base is None:
        return mjcf_text
    if urdf is not None and link is not None:
        source = ET.fromstring(urdf)
        frames, source_root = urdf_link_frames(urdf)
        parents = {joint.find('child').get('link'): joint
                   for joint in source.findall('joint')}
        bodies = {body.get('name'): body for body in root.iter('body')}
        carrier, visited = link, set()
        while carrier not in bodies and carrier != source_root:
            if carrier in visited or carrier not in parents:
                raise ValueError('Camera carrier is absent from source tree: '+str(link))
            visited.add(carrier)
            joint = parents[carrier]
            if joint.get('type') != 'fixed':
                raise ValueError('Camera movable carrier was lost by importer: '+carrier)
            carrier = joint.find('parent').get('link')
        if carrier in bodies:
            base = bodies[carrier]
        offset = compose(invert(frames[carrier]), frames[link])
    position, quaternion = compose(
        offset, ((0.0, 0.0, 0.0), camera_model.LINK_TO_OPENGL_CAMERA))
    ET.SubElement(base, "camera", {
        "name": name, "mode": "fixed",
        "pos": "%.6g %.6g %.6g" % tuple(position),
        "quat": "%.6g %.6g %.6g %.6g" % tuple(quaternion),
        "fovy": "%.6g" % fovy_degrees,
    })
    return ET.tostring(root, encoding="unicode")


def _add_workcell_camera(mjcf_text, optical_pose, fovy_degrees, name=_CAMERA_NAME):
    """Place a static world camera from the fixture's calibrated optical pose."""
    root = ET.fromstring(mjcf_text)
    position, orientation = compose((optical_pose[:3], optical_pose[3:]),
                                    ((0., 0., 0.), (0., 1., 0., 0.)))
    ET.SubElement(root.find('worldbody'), 'camera', name=name, mode='fixed',
                  pos=' '.join(map(str, position)), quat=' '.join(map(str, orientation)),
                  fovy=str(fovy_degrees))
    return ET.tostring(root, encoding='unicode')


def _add_actor_bodies(mjcf_text, tracks, collide):
    """A mocap stand-in per scripted world actor (robot_lab_utils.actor_motion).

    Range sensors and cameras see them. They push the robot only with
    ``collide`` (launch ``actor_collisions:=true``), as Gazebo's colliders do.
    """
    root = ET.fromstring(mjcf_text)
    worldbody = root.find('worldbody')
    for track in tracks:
        actor = track.actor
        pose = track.pose(0.) or (0., 0., actor['half_height'], 0.)
        body = ET.SubElement(worldbody, 'body', name='actor__' + actor['name'], mocap='true',
                             pos='%g %g %g' % pose[:3], euler='0 0 %g' % pose[3])
        size = (' '.join('%g' % (v / 2.) for v in actor['size']) if actor['shape'] == 'box'
                else '%g %g' % (actor['size'][0], actor['size'][1] / 2.))
        bits = '1' if collide else '0'
        ET.SubElement(body, 'geom', name='actor__%s__geom' % actor['name'], type=actor['shape'], size=size,
                      contype=bits, conaffinity=bits, rgba='0.85 0.55 0.3 1')
    return ET.tostring(root, encoding='unicode')


def _body_frame_velocity(model, data, body_id):
    """(angular, linear) velocity of a body's frame origin, in that frame.

    This is what the odometry twist and the IMU rates mean.  ``cvel`` is
    world-aligned and taken about the subtree centre of mass, and
    ``mjOBJ_BODY`` reports in the body's inertial frame, which is rotated
    whenever the description's <inertial> is (Bumperbot's is, by
    rpy="0 0.25 0.3"); ``mjOBJ_XBODY`` is the body frame itself.
    """
    velocity = np.zeros(6)
    mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, body_id,
                             velocity, 1)
    return ([float(v) for v in velocity[:3]],
            [float(v) for v in velocity[3:6]])


# Display hold stiffness (N*m/rad) and the stability bound on it.  An
# explicit spring on a light link is stable only while kp * dt^2 / I stays
# well below 1.  Held joints get rotor inertia (armature, as a geared motor
# has) so an ankle carrying a whole humanoid can be stiff enough without
# its light foot link limiting the spring; the damping is critical for each
# spring and integrated implicitly.
_HOLD_STIFFNESS = 3000.0
_HOLD_STABILITY = 0.3
_HOLD_ARMATURE = 0.05


def _add_joint_hold_springs(model, data, joint_names):
    """Spring-damp each named hinge/slide joint to its current position.

    Uses MuJoCo's passive joint springs (``jnt_stiffness``/``qpos_spring``)
    and dof damping, so the hold runs inside every physics step.  Returns
    the number of joints held.
    """
    timestep = float(model.opt.timestep)
    held = 0
    for name in joint_names:
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        # jnt_type is a NumPy int, which never equals the mjtJoint enum.
        if joint < 0 or int(model.jnt_type[joint]) not in (
                int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)):
            continue
        dof = model.jnt_dofadr[joint]
        qpos = model.jnt_qposadr[joint]
        added = max(0.0, _HOLD_ARMATURE - float(model.dof_armature[dof]))
        model.dof_armature[dof] += added
        inertia = max(float(model.dof_M0[dof]) + added, 1e-9)
        stiffness = min(_HOLD_STIFFNESS, _HOLD_STABILITY * inertia / timestep ** 2)
        model.jnt_stiffness[joint] = stiffness
        model.qpos_spring[qpos] = float(data.qpos[qpos])
        model.dof_damping[dof] = max(float(model.dof_damping[dof]),
                                     2.0 * math.sqrt(stiffness * inertia))
        held += 1
    return held


def _physics_substeps(period, timestep):
    """Model timesteps per physics tick, so physics time keeps pace."""
    return max(1, int(round(float(period) / max(float(timestep), 1e-9))))


def _pacing_sleep(period, work, debt, max_debt):
    """(sleep seconds, debt) after a tick that took *work* of its *period*.

    Wall time already owed (*debt*: oversleep or a catch-up remainder) comes
    out of this tick's sleep, so the late wake-ups of ``time.sleep`` do not
    add up into running slower than real time (P4: a light world slept half
    of every tick yet ran at RTF 0.91). The debt is bounded like catch-up.
    """
    spare = period - work - min(debt, max_debt)
    return (spare, 0.0) if spare > 0 else (0.0, -spare)


def _tick_pacing(period, timestep):
    """(substeps, tick seconds): the tick lasts exactly the physics it advances."""
    substeps = _physics_substeps(period, timestep)
    return substeps, substeps * float(timestep)


def _firm_pads(model, links):
    """Firm contacts with torsional friction on a gripper's pad links.

    MuJoCo scales contact stiffness by the bodies' inertia: at the default time
    constant the Panda's 0.1 kg fingers sank 2-3 mm into a held part, which
    then lagged the hand by 3 mm. Three-dimensional contacts let a part held
    beside its centre of mass tip 14 degrees about the pad axis (2026-12-24).
    The geoms' friction coefficients are unchanged; the solver mix weights
    the pad's time constant over the object's."""
    for link in links:
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, link)
        geoms = [g for g in range(model.ngeom) if model.geom_bodyid[g] == body and model.geom_contype[g]]
        if body < 0 or not geoms:
            raise ValueError('mujoco_firm_pads needs links with collision geometry: %s' % link)
        for geom in geoms:
            model.geom_condim[geom] = max(4, model.geom_condim[geom])
            model.geom_solref[geom] = (PAD_TIME_CONSTANT, 1.)
            model.geom_solmix[geom] = 1000.


def _sticking_contacts(model):
    """Contacts that hold a tangential load without creeping: elliptic friction cone, impratio 10.

    With MuJoCo's default pyramidal cone and impratio 1 a 100 g block crept
    1.7 mm/s down TIAGo's fingers (2026-11-17), and the standing feet of the
    Go2, A1 and B2 crept 30-80 mm/s down a 20 degree slope (2026-12-31).
    """
    model.opt.cone = int(mujoco.mjtCone.mjCONE_ELLIPTIC)
    model.opt.impratio = GRASP_IMPRATIO


def _feet_on_heightfields(model):
    """Let feet stand on a heightfield as they do on a plane; return whether the scene has one.

    MuJoCo builds a heightfield from prisms. Once a foot is pressed in deeper than
    it is from a prism's side, the native collision routine pushes it out sideways
    instead of up: the foot sinks in and sticks. MuJoCo's older routine does not
    (2027-01-01, docs/status/evidence/r12-heightfield-feet-2027-01-01).
    """
    if model.nhfield:
        model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_NATIVECCD)
    return bool(model.nhfield)


def _soft_grip(model, contract, links):
    """Keep a linkage gripper's servos below their force limit while they hold.

    The task closes 45 mrad past contact. At the contract's stiffness the
    Robotiq servos then sat at their limit, where the velocity term damps
    nothing: the 2F-85's grip opened and closed by 1 mrad and walked a light
    part up the pads (2026-12-31). The lower stiffness holds with a smaller
    force; the damping stays as it is."""
    settings = contract.config.get('mujoco_soft_grip')
    if settings is None:
        return
    if (not isinstance(settings, dict) or set(settings) != {'stiffness', 'pad_time_constant'}
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v <= 0.
                   for v in settings.values()) or not links):
        raise ValueError('mujoco_soft_grip needs a positive stiffness and pad_time_constant, and mujoco_firm_pads')
    drivers = set(contract.config.get('grip_aperture', {}))
    fingers = drivers | {name for name, c in contract.couplings.items() if c['joint'] in drivers}
    if not fingers:
        raise ValueError('mujoco_soft_grip needs a grip_aperture joint')
    for name in fingers:
        actuator = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name + '_articulation')
        if actuator < 0:
            continue   # an unpowered follower
        model.actuator_gainprm[actuator, 0] = settings['stiffness']
        model.actuator_biasprm[actuator, 1] = -settings['stiffness']
    pads = {mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, link) for link in links}
    for geom in range(model.ngeom):
        if model.geom_bodyid[geom] in pads and model.geom_contype[geom]:
            model.geom_solref[geom, 0] = settings['pad_time_constant']


def _world_normal_contact_force(model, data, geom_ids):
    """Total normal contact force [N] for named geoms against the world.

    The same measurement as :func:`_foot_world_contact_forces`, generalised to
    any set of geoms, so the trunk's own ground contact is measurable by the
    same rule as the feet's. Only contacts against a static world geom
    (``geom_bodyid == 0``) count: robot self-contacts are not support.
    """
    return sum(_world_contact_forces(model, data, geom_ids))


def _grip_contact_forces(model, data, pads, object_roots):
    """Normal loads for each jaw against identified free objects."""
    from robot_lab_utils.urdf_contact import pad_centers

    samples = []
    objects = {}
    force = np.zeros(6)
    for index, contact in enumerate(data.contact[:data.ncon]):
        if contact.efc_address < 0:
            continue
        for pad, other in ((int(contact.geom1), int(contact.geom2)),
                           (int(contact.geom2), int(contact.geom1))):
            if pad not in pads or other < 0:
                continue
            name = object_roots.get(int(model.body_rootid[model.geom_bodyid[other]]))
            if name is None:
                continue
            mujoco.mj_contactForce(model, data, index, force)
            if math.isfinite(force[0]) and force[0] > 0.:
                reading = objects.setdefault(name, dict.fromkeys(pads.values(), 0.))
                reading[pads[pad]] += float(force[0])
                local = data.geom_xmat[pad].reshape(3, 3).T @ (contact.pos - data.geom_xpos[pad])
                samples.append((name, pads[pad], float(force[0]), local))
    return dict(sim_time_s=float(data.time), normal_force_n=objects, pad_center_m=pad_centers(samples))


def _world_contact_forces(model, data, geom_ids):
    """Normal contact force [N] per named geom against static world geoms."""
    index_of = {geom_id for geom_id in geom_ids if geom_id >= 0}
    geom_index = {geom_id: index for index, geom_id in enumerate(geom_ids)}
    forces = [0.0] * len(geom_ids)
    contact_force = np.zeros(6)
    for contact_index in range(data.ncon):
        contact = data.contact[contact_index]
        for own_id, other_id in ((int(contact.geom1), int(contact.geom2)),
                                 (int(contact.geom2), int(contact.geom1))):
            if own_id in index_of and model.geom_bodyid[other_id] == 0:
                mujoco.mj_contactForce(model, data, contact_index, contact_force)
                forces[geom_index[own_id]] += max(0.0, float(contact_force[0]))
                break
    return forces


def _foot_world_contact_forces(model, data, foot_geom_ids):
    """Normal contact force [N] for named feet against static world geoms."""
    return _world_contact_forces(model, data, foot_geom_ids)


# Range sensors see everything but the world's visual meshes, whose exact
# triangles are cast through the split ray proxies (world_collision).
from robot_lab_mujoco.world_collision import RANGE_SENSOR_GEOMGROUP as _RANGE_GROUPS  # noqa: E402
_RANGE_GEOMGROUP = np.array(_RANGE_GROUPS, dtype=np.uint8)


HEIGHT_SCAN_RECAST_STEP = 1e-6  # m below a robot hit, with that body excluded from the next ray
HEIGHT_SCAN_RECASTS = 40        # robot bodies one ray may pass


def height_scan(model, data, points_xy, top_z, robot_root):
    """Terrain height (m) under each world xy point, by vertical rays from top_z.

    A ray that meets the robot itself (its body or a foot under a scan
    point) is cast again from just below the hit with that body excluded.
    Restarting 0.1 mm below inside the robot's geometry met the robot again
    until the tries ran out (2026-11-19); restarting 2 cm below a foot that
    stood within 2 cm of the floor started under the floor and missed it
    (2026-12-07). Points over nothing read -1e3 m.
    """
    geom = np.zeros(1, dtype=np.int32)
    heights = np.empty(len(points_xy))
    down = np.array([0.0, 0.0, -1.0])
    for index, (x, y) in enumerate(points_xy):
        start = np.array([x, y, top_z])
        height, exclude = -1e3, -1
        for _ in range(HEIGHT_SCAN_RECASTS):
            distance = mujoco.mj_ray(model, data, start, down, _RANGE_GEOMGROUP, 1, exclude, geom)
            if distance < 0:
                break
            hit = start[2] - distance
            if model.body_rootid[model.geom_bodyid[geom[0]]] != robot_root:
                height = hit
                break
            start, exclude = np.array([x, y, hit - HEIGHT_SCAN_RECAST_STEP]), int(model.geom_bodyid[geom[0]])
        heights[index] = height
    return heights


def _ray_skipping_robot(model, data, origin, direction, robot_root, max_range,
                        geomid):
    """Distance along a ray to the first geom not belonging to the robot.

    The scan starts inside the sensor link's own geometry, and a fixed link
    may survive as a separate body rather than being fused into the base, so
    ``mj_ray``'s single ``bodyexclude`` is not enough: hits on any body under
    *robot_root* are stepped past.  Returns -1 when nothing is hit.
    """
    start = np.array(origin, dtype=np.float64)
    travelled = 0.0
    for _ in range(16):
        dist = mujoco.mj_ray(model, data, start, direction, _RANGE_GEOMGROUP, 1, -1, geomid)
        if dist < 0.0 or geomid[0] < 0:
            return -1.0
        if model.body_rootid[model.geom_bodyid[geomid[0]]] != robot_root:
            return travelled + dist
        step = dist + 1e-4
        travelled += step
        if travelled >= max_range:
            return -1.0
        start = start + direction * step
    return -1.0


def _model_without_robot(model, robot_root):
    """A copy of *model* whose robot geoms no range sensor ray can meet."""
    blind = copy.deepcopy(model)
    blind.geom_group[blind.body_rootid[blind.geom_bodyid] == robot_root] = _RANGE_GEOMGROUP.tolist().index(0)
    return blind


def _scan_ranges(model, data, origin, angles, robot_root, range_min, range_max, blind_model=None):
    """Planar range readings (inf for no return) for rays at *angles*.

    All rays go through one native mj_multiRay call that skips the robot's
    root body; those that still hit another robot body (a wheel, a mast) are
    cast again in one call on ``blind_model()``, the model without the robot
    (_model_without_robot). Without it they are stepped past one by one with
    _ray_skipping_robot, with the same result. On TIAGo, whose lidar looks
    at its own wheels, 120 of 640 rays needed that: several hundred calls
    that each waited for the physics thread to give up the interpreter, and
    scans reached AMCL 0.6 s late (2026-12-26).
    """
    count = len(angles)
    directions = np.zeros((count, 3))
    directions[:, 0], directions[:, 1] = np.cos(angles), np.sin(angles)
    hit_geoms = np.empty(count, dtype=np.int32)
    distances = np.empty(count)
    mujoco.mj_multiRay(model, data, np.asarray(origin, dtype=np.float64),
                       directions.ravel(), _RANGE_GEOMGROUP, 1, int(robot_root),
                       hit_geoms, distances, None, count, float(range_max))
    hit_bodies = model.geom_bodyid[np.maximum(hit_geoms, 0)]
    own = (hit_geoms >= 0) & (model.body_rootid[hit_bodies] == robot_root)
    if blind_model is not None and own.any():
        beyond = np.empty(int(own.sum()))
        mujoco.mj_multiRay(blind_model(), data, np.asarray(origin, dtype=np.float64),
                           directions[own].ravel(), _RANGE_GEOMGROUP, 1, -1,
                           np.empty(len(beyond), dtype=np.int32), beyond, None,
                           len(beyond), float(range_max))
        distances[own] = beyond
    else:
        geomid = np.zeros(1, dtype=np.int32)
        for i in np.flatnonzero(own):
            distances[i] = _ray_skipping_robot(
                model, data, origin, directions[i], robot_root, range_max, geomid)
    valid = (distances > 0.0) & (distances < range_max)
    return np.where(valid, np.maximum(range_min, distances), np.inf)


class _LoopProfile:
    """Wall time per phase of the physics thread, logged every period (P4)."""

    def __init__(self, period, logger):
        self.period, self.logger = period, logger
        self.flex_step = None
        self.totals, self.calls, self.ticks = {}, {}, 0
        self.started = time.monotonic()

    @contextlib.contextmanager
    def phase(self, name):
        if self.period <= 0:
            yield
            return
        start = time.perf_counter()
        try:
            yield
        finally:
            self.totals[name] = self.totals.get(name, 0.) + time.perf_counter() - start
            self.calls[name] = self.calls.get(name, 0) + 1

    def tick(self):
        if self.period <= 0:
            return
        self.ticks += 1
        wall = time.monotonic() - self.started
        if wall < self.period:
            return
        report = dict(wall_s=round(wall, 2), ticks=self.ticks, **{
            name: dict(share=round(total / wall, 3), ms_per_call=round(total / self.calls[name] * 1e3, 3),
                       calls=self.calls[name]) for name, total in sorted(self.totals.items())})
        if self.flex_step is not None:
            report["static_flex_reuses_total"] = self.flex_step.reused
        self.logger.info("physics thread profile " + json.dumps(report))
        self.totals, self.calls, self.ticks, self.started = {}, {}, 0, time.monotonic()


_NO_PROFILE = _LoopProfile(0.0, None)


def _geom_bottom_z(model, data, geom_id):
    """Lowest world z of a collision geom at the current pose.

    Meshes use their vertices: MuJoCo keeps a mesh in its principal-axis
    frame, and the box around it there can reach far below the surface
    (the Bumperbot base: 6.8 cm), which spawned robots that high and
    dropped them through 1 mm world flex floors (small_house, 2026-10-19).
    Spheres and capsules are exact; other primitives use their box.
    """
    import mujoco
    position = data.geom_xpos[geom_id]
    rotation = data.geom_xmat[geom_id].reshape(3, 3)
    kind = int(model.geom_type[geom_id])
    size = model.geom_size[geom_id]
    if kind == mujoco.mjtGeom.mjGEOM_MESH and model.geom_dataid[geom_id] >= 0:
        mesh = int(model.geom_dataid[geom_id])
        start = int(model.mesh_vertadr[mesh])
        vertices = model.mesh_vert[start:start + int(model.mesh_vertnum[mesh])]
        return float(position[2] + (vertices @ rotation[2]).min())
    if kind == mujoco.mjtGeom.mjGEOM_SPHERE:
        return float(position[2] - size[0])
    if kind == mujoco.mjtGeom.mjGEOM_CAPSULE:
        return float(position[2] - abs(rotation[2, 2]) * size[1] - size[0])
    bounds = model.geom_aabb[geom_id]
    return float(position[2] + rotation[2] @ bounds[:3] - abs(rotation[2]) @ bounds[3:])


def _spawn_attitude_quaternion(yaw: float, pitch: float, roll: float) -> list:
    """Free-joint ``(w, x, y, z)`` for a ZYX spawn attitude.

    Composes ``Rz(yaw) * Ry(pitch) * Rx(roll)``, which is the convention the
    adapter extracts attitude with. With ``pitch = roll = 0`` this is the
    yaw-only quaternion the spawner has always used.

    A nonzero pitch or roll is how a *settled* fallen pose is placed for a
    get-up test: a perturbed or dropped robot on these maps either stays
    upright or rolls fully over, so a recovery ladder can never be measured
    from a fall it did not choose.
    """
    values = (float(yaw), float(pitch), float(roll))
    if not all(math.isfinite(value) for value in values):
        raise ValueError("spawn attitude angles must be finite")
    yaw, pitch, roll = values
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


# Seconds over which the articulation gravity feedforward ramps in after a
# (re)spawn; see MuJoCoSpawner._apply_articulation_gravity.
_ARTICULATION_FEEDFORWARD_RAMP_S = 1.0


class MuJoCoSpawner(Node):
    """Spawn a robot into a MuJoCo world, open the GUI viewer, and
    publish joint_states, TF, odom, scan, imu, and clock."""

    def __init__(self):
        super().__init__("mujoco_spawner")

        # --- parameters (mirror PyBullet spawner) ---
        self.declare_parameter("robot_name", "bumperbot")
        self.declare_parameter("robot_package", "robot_lab_robots")
        self.declare_parameter("robot_xacro", "")
        self.declare_parameter("model", "")
        self.declare_parameter("world_xml", "")
        # The SDF world whose scripted <actor>s move as mocap bodies, and
        # whether they push the robot (Gazebo's actor_collisions).
        self.declare_parameter("actor_world", "")
        self.declare_parameter("actor_collisions", False)
        self.declare_parameter("effort_controller_config", "")
        self.declare_parameter("spawn_x", 0.0)
        self.declare_parameter("spawn_y", 0.0)
        self.declare_parameter("spawn_z", 0.0)
        self.declare_parameter("spawn_yaw", 0.0)
        # Optional spawn attitude beyond yaw: a nonzero pitch/roll places a
        # *settled* fallen pose, which is the only way to measure a get-up.
        # Both stay 0.0 for every normal run.
        self.declare_parameter("spawn_pitch", 0.0)
        self.declare_parameter("spawn_roll", 0.0)
        self.declare_parameter("initial_joint_positions", "")
        # use_sim_time is auto-declared by rclpy when passed via launch
        # overrides — only declare it if not already present.
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self.declare_parameter("gui", True)
        self.declare_parameter("physics_rate", 240.0)
        self.declare_parameter("physics_timestep", 0.0)
        # Ticks of catch-up a single loop iteration may run when it overran
        # its budget, so simulated time tracks the wall clock instead of
        # playing back slower than real time.  0 disables it.
        self.declare_parameter("max_catch_up_ticks", 8)
        self.declare_parameter("effort_joint_armature", 0.0)
        # Optional diagnostic external-force pulse in the floating body frame.
        # The bringup path sets these only for an explicit Go2 perturbation run.
        self.declare_parameter("perturbation_force_n", 0.0)
        self.declare_parameter("perturbation_start_s", 0.0)
        self.declare_parameter("perturbation_duration_s", 0.0)
        self.declare_parameter("perturbation_axis", 1)  # 0=x, 1=y, 2=z
        self.declare_parameter("publish_rate", 50.0)
        self.declare_parameter("scan_rate", 5.0)
        self.declare_parameter("wheel_radius", 0.033)
        self.declare_parameter("wheel_separation", 0.17)
        self.declare_parameter("left_wheel_joint", "wheel_left_joint")
        self.declare_parameter("right_wheel_joint", "wheel_right_joint")
        # The robot's whole drive block as JSON (drive_kinematics); empty
        # for the differential-drive parameters above.
        self.declare_parameter("drive_config", "")
        self.declare_parameter("articulation_config", "")
        # 'auto' disables MuJoCo's collision midphase for large static
        # flex worlds (world_collision.configure_world_midphase); 'on'
        # keeps it, 'off' always disables it.
        self.declare_parameter("world_midphase", "auto")
        # Static world flexes collide only near moving geoms
        # (world_collision.StaticFlexCulling): identical contacts, about a
        # third off the celisca_floor_1 step (P4).
        self.declare_parameter("world_flex_culling", True)
        # > 0: log where the physics thread spends its time every this many
        # wall seconds (P4 profiling; off by default).
        self.declare_parameter("profile_period_s", 0.0)
        self.declare_parameter("flex_headroom", False)
        # Cast the scan and render the camera on their own thread from a
        # snapshot of the state they are due at (stamped with that time), so
        # physics keeps stepping meanwhile; false runs them on the physics
        # thread as before (P4).
        self.declare_parameter("sensor_thread", True)
        # Per-joint PD targets applied in the physics step (JSON, see
        # robot_lab_mujoco.joint_pd); used by learned legged policies.
        self.declare_parameter("joint_pd_config", "")
        # A policy observing terrain heights (legged_policy.HEIGHT_SCAN, JSON):
        # publish the base's height above the terrain at its scan points.
        self.declare_parameter("height_scan", "")
        self.declare_parameter('gait_probe_config','')
        self.declare_parameter("pd_joint_armature", 0.01)
        self.declare_parameter("gait_contact_config", "")
        # Tracks driven through their contacts (track_plant.TrackPlant, JSON
        # robot_lab_utils.track_drive block); empty for every other robot.
        self.declare_parameter("track_config", "")
        # The amphibious rover's wheels, springs, propellers and water
        # (amphibious_plant.AmphibiousPlant, JSON {surface_z, density}).
        self.declare_parameter("amphibious_config", "")
        self.declare_parameter("gait_floor_reference", "")
        # Optional coarser model timestep for robots that only drive wheels
        # (no effort stream, no explicit physics_timestep).  Off by default:
        # at 4 ms Bumperbot tracked unchanged but Labbot drifted (straight
        # yaw -0.047 rad/s, residual motion after Stop) on 2026-10-12.
        self.declare_parameter("wheel_physics_timestep", 0.0)
        self.declare_parameter("laser_link_name", "laser_link")
        self.declare_parameter("imu_link_name", "imu_link")
        self.declare_parameter("scan_samples", 360)
        self.declare_parameter("scan_range_min", 0.12)
        self.declare_parameter("scan_range_max", 12.0)
        # Display-mode hold: 'auto' holds joints only for the map-free display
        # case, 'true' always holds joints at their spawn pose (passive
        # visualization for humanoids that would otherwise fall/jump under
        # gravity), 'false' runs full physics.  Bringup forwards
        # mode:=display automatically.
        self.declare_parameter("hold_position", "false")
        # RGB-D camera, rendered from the description's camera link with the
        # Gazebo sensor's intrinsics; 0 Hz disables it.  Rendering needs an
        # OpenGL context (GLFW with a display here).
        self.declare_parameter("camera_rate", 5.0)
        self.declare_parameter('workcell_rgbd_pose', '')
        self.declare_parameter('pickup_rgbd_pose', '')
        self.declare_parameter('noslip_iterations', -1)
        self._aux_pickup = bool(self.get_parameter('pickup_rgbd_pose').value)
        fixed_pose = self.get_parameter('workcell_rgbd_pose').value
        if fixed_pose and self._aux_pickup:
            raise ValueError('Choose either a fixed workcell camera or an auxiliary pickup camera')
        self._workcell_camera = None
        if camera_pose := fixed_pose or self.get_parameter('pickup_rgbd_pose').value:
            pose = np.asarray(json.loads(camera_pose), dtype=float)
            if pose.shape != (7,) or not np.isfinite(pose).all() or not np.isclose(np.linalg.norm(pose[3:]), 1.):
                raise ValueError('Workcell camera needs an XYZ position and a unit WXYZ optical quaternion')
            self._workcell_camera = tuple(pose)
        self.declare_parameter("camera_link_name", camera_model.OAKD["link"])
        self.declare_parameter("camera_optical_frame",
                               camera_model.OAKD["optical_frame"])
        self.declare_parameter("camera_width", camera_model.OAKD["width"])
        self.declare_parameter("camera_height", camera_model.OAKD["height"])
        self.declare_parameter("camera_horizontal_fov",
                               camera_model.OAKD["horizontal_fov"])
        self.declare_parameter("camera_near", camera_model.OAKD["near"])
        self.declare_parameter("camera_far", camera_model.OAKD["far"])

        # --- state ---
        self._model = None
        self._data = None
        self._viewer = None
        self._body_id = -1
        self._model_source = "none"
        self._free_joint_qpos_adr = -1
        self._joint_name2id = {}   # mujoco joint name -> qpos index
        self._joint_name2dofadr = {}  # mujoco joint name -> dof (qvel) index
        self._driven_assembly_joints = set()  # passive parts of driven wheels
        self._joint_names = []
        self._lw_name = ""
        self._rw_name = ""
        self._lw_qpos_adr = -1
        self._rw_qpos_adr = -1
        self._twist = Twist()
        self._twist_lock = threading.Lock()
        self._drive = self._make_drive()
        self._actuator_ids = {}
        self._effort_command = None
        self._effort_actuators = []
        self._pd_command = None
        self._articulation = None
        self._articulation_spawn = {}
        self._pd_actuators = []
        self._go2_foot_ids = []
        self._go2_trunk_ids = []
        self._go2_support_ids = []
        self._go2_contact_pub = None
        self._height_scan_pub = None
        self._gait_contacts = self._gait_contact_pub = None
        self._tracks = None
        self._tires = None
        self._actor_tracks = []
        self._amphibious = None
        self._go2_trunk_pub = None
        self._go2_support_pub = None
        self._effort_subscription = None
        # A reset service and the physics/rendering thread share MjData.
        self._physics_lock = threading.RLock()
        self._last_cmd_time = time.monotonic()
        self._watchdog_timeout = 0.5  # stop if no cmd_vel for 500ms
        self._sim_t = 0.0
        self._sim_time_offset = 0.0
        self._sim_step = 0
        self._bpos = [0.0, 0.0, 0.0]
        self._born = [0.0, 0.0, 0.0, 1.0]
        self._blin = [0.0, 0.0, 0.0]
        self._bang = [0.0, 0.0, 0.0]
        self._laser_offset = None  # laser link pose in the free body's frame
        self._base_frame = "base_footprint"  # odometry child: URDF root link
        self._camera = None
        self._jpos = []
        self._jvel = []
        self._running = True
        # Requested tick period; once the model is loaded the tick is a whole
        # number of model steps and _dt is exactly the simulated time it
        # advances (P4: 240 Hz ticks of two 2 ms steps were paced at 4.17 ms
        # of wall time for 4 ms of physics, capping real time at 0.96).
        self._tick_period = 1.0 / max(self.get_parameter("physics_rate").value, 1.0)
        self._dt = self._tick_period
        self._substeps = 1  # model timesteps per physics tick
        # Upper bound on the extra ticks one loop iteration may run to catch
        # up with the wall clock.  0 disables catch-up and restores the old
        # behaviour of advancing exactly one tick per iteration.
        self._max_catch_up_ticks = max(
            0, int(self.get_parameter("max_catch_up_ticks").value))
        # Unspent wall time carried between ticks so catch-up does not leak a
        # sub-tick remainder on every overrun.  See _catch_up.
        self._time_debt = 0.0
        perturbation_axis = int(self.get_parameter("perturbation_axis").value)
        if perturbation_axis not in (0, 1, 2):
            raise ValueError("perturbation_axis must be 0, 1 or 2")
        for name in ("perturbation_force_n", "perturbation_start_s", "perturbation_duration_s"):
            value = float(self.get_parameter(name).value)
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(name + " must be finite and nonnegative")
        self._perturbation_axis = perturbation_axis

        # --- publishers ---
        self._js_pub = self.create_publisher(JointState, "/joint_states", 10)
        # Ground-truth odometry on /odom/ground_truth (perfect, from physics).
        # The fused estimate lives on /odom (published by the EKF).
        self._odom_pub = self.create_publisher(Odometry, "/odom/ground_truth", 10)
        self._scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self._imu_pub = self.create_publisher(Imu, "/imu/out", 10)
        self._clock_pub = self.create_publisher(RosClock, "/clock", 10)
        # TF published by the EKF, not the spawner.

        # Readiness / health / reset contracts (R2.3).
        self._ready_pub = self.create_publisher(Bool, "/robot_lab/ready", 10)
        self._health_pub = self.create_publisher(
            DiagnosticArray, "/robot_lab/health", 10)
        self._reset_srv = self.create_service(
            Trigger, "/robot_lab/reset", self._on_reset)
        from robot_lab_utils.reset_notifications import ResetNotifications
        self._reset_notifications = ResetNotifications(self)
        self._ready = False
        self._health_timer = self.create_timer(
            1.0, self._publish_health,
            clock=Clock(clock_type=ClockType.SYSTEM_TIME))

        # --- subscriptions ---
        self._last_mux_cmd_time = 0.0
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
        self.create_subscription(Twist, "/robot_lab_controller/cmd_vel_unstamped",
                                 self._on_mux_cmd, 10)

        # --- timer to attempt spawn ---
        # NOTE: use an explicit wall-clock timer. With use_sim_time=true the
        # node default clock is frozen until a /clock publisher exists — and
        # this node IS the /clock publisher, so a default-clock spawn timer
        # would never fire (sim-time deadlock).
        self._timer = self.create_timer(
            0.5, self._try_spawn,
            clock=Clock(clock_type=ClockType.SYSTEM_TIME),
        )
        self._thread = None

    def _apply_wheel_timestep(self, explicit_timestep):
        """Coarser model step for wheel-driven robots (see the parameter).

        Only when the robot has drive wheels in the model, no joint-effort
        input and no explicit physics_timestep.  Legged and humanoid
        controllers keep the world step they were tuned on.
        """
        wheel_step = float(self.get_parameter("wheel_physics_timestep").value)
        if (explicit_timestep or wheel_step <= 0 or not math.isfinite(wheel_step)
                or self._effort_command is not None or getattr(self, "_robot_free", False)):
            return
        wheels = [joint for joint in self._drive.wheel_joints if joint in self._joint_name2id]
        if not wheels or wheel_step <= float(self._model.opt.timestep):
            return
        self._model.opt.timestep = wheel_step
        self._substeps, self._dt = _tick_pacing(self._tick_period, wheel_step)
        self.get_logger().info(
            "MuJoCo wheel-drive timestep: %.4f s (%d substep(s) per %.4f s tick)"
            % (wheel_step, self._substeps, self._dt))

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
        return drive

    def _on_cmd(self, msg):
        if time.monotonic() - getattr(self, "_last_mux_cmd_time", 0.0) < 1.0:
            return
        with self._twist_lock:
            if self._articulation is not None and self._articulation.base_inhibited:
                self._twist = Twist()
                self._last_cmd_time = -math.inf
                return
            self._twist = msg
            self._last_cmd_time = time.monotonic()

    def _on_mux_cmd(self, msg):
        self._last_mux_cmd_time = time.monotonic()
        with self._twist_lock:
            if self._articulation is not None and self._articulation.base_inhibited:
                self._twist = Twist()
                self._last_cmd_time = -math.inf
                return
            self._twist = msg
            self._last_cmd_time = self._last_mux_cmd_time

    def _on_joint_pd(self, msg):
        with self._twist_lock:
            valid = self._pd_command.receive(msg.data, time.monotonic())
        if not valid:
            self.get_logger().warning(
                "Rejected joint PD targets: expected %d finite values, or also as many kp and kd"
                % len(self._pd_command.names), throttle_duration_sec=2.0)

    def _on_joint_effort(self, msg):
        with self._twist_lock:
            valid = self._effort_command.receive(msg.data, time.monotonic())
        if not valid:
            self.get_logger().error("Rejected invalid joint-effort command; cleared all efforts")

    def _try_spawn(self):
        if self._model is not None:
            return
        self._timer.cancel()
        if mujoco is None:
            self.get_logger().error("mujoco not importable")
            return
        try:
            self._spawn()
        except Exception as exc:
            self.get_logger().error("Spawn failed: %s" % exc)
            self._timer = self.create_timer(
                2.0, self._try_spawn,
                clock=Clock(clock_type=ClockType.SYSTEM_TIME),
            )

    def _spawn(self):
        from ament_index_python.packages import get_package_share_directory

        # --- resolve world XML (mjcf) ---
        world_xml = self.get_parameter("world_xml").value
        if not world_xml or not os.path.isfile(str(world_xml)):
            self.get_logger().warn(
                "world_xml not found (%s); building from URDF only."
                % world_xml
            )
            world_xml = None

        # --- resolve robot URDF -> MJCF ---
        model = self.get_parameter("model").value
        if not model:
            pkg = self.get_parameter("robot_package").value
            xacro = self.get_parameter("robot_xacro").value
            if pkg and xacro:
                model = os.path.join(
                    get_package_share_directory(pkg), xacro
                )

        self._robot_free = not model or str(model).strip().lower() == "none"
        urdf = ''
        articulation_contract = None
        use_fallback = False
        self._model_source = "fallback"
        if model and os.path.isfile(str(model)):
            urdf = _xacro_to_urdf(str(model))
            pkg_map = {}
            for pkg_name in re.findall(r"\\$\\(find\\s+([^)]+)\\)", urdf):
                try:
                    pkg_map[pkg_name] = get_package_share_directory(pkg_name)
                except Exception:
                    pass
            rp = self.get_parameter("robot_package").value
            # package:// mesh URIs may reference packages not named by
            # $(find ...) xacro args — resolve those shares too.
            for pkg_name in re.findall(r"package://([^/]+)/", urdf):
                if pkg_name not in pkg_map:
                    try:
                        pkg_map[pkg_name] = get_package_share_directory(pkg_name)
                    except Exception:
                        pass
            if rp and rp not in pkg_map:
                try:
                    pkg_map[rp] = get_package_share_directory(rp)
                except Exception:
                    pass
            # The free-joint body carries the URDF root link's frame, so the
            # scan origin is the laser link's pose in that frame.
            self._laser_offset = offset_from_root(
                urdf, self.get_parameter("laser_link_name").value)
            self._base_frame = urdf_link_frames(urdf)[1] or "base_footprint"
            if self._laser_offset is None:
                # The scan is cast from above the root link; give it that frame.
                self._scan_frame_tf = publish_fallback_scan_frame(
                    self, self._base_frame, self.get_parameter("laser_link_name").value)
            preserve_fixed_root=parse_drive_config(self.get_parameter('drive_config').value).get(
                'mujoco_preserve_fixed_root_inertia')
            if preserve_fixed_root is not None and not isinstance(preserve_fixed_root,bool):
                raise ValueError('mujoco_preserve_fixed_root_inertia must be a boolean')
            robot_mjcf = _build_mjcf_from_urdf(
                urdf, pkg_map, logger=self.get_logger(),
                robot_name=self.get_parameter("robot_name").value,
                base_dir=os.path.dirname(os.path.abspath(str(model))),preserve_fixed_root=preserve_fixed_root)
            if robot_mjcf != _FALLBACK_MJCF:
                self._model_source = "urdf"
                if _urdf_fixed_to_world(urdf):
                    self._fixed_base = True
                    # A welded arm has no free joint to take the spawn pose.
                    robot_mjcf = _place_fixed_base(robot_mjcf, *(
                        float(self.get_parameter('spawn_' + axis).value) for axis in ('x', 'y', 'z', 'yaw')))
                effort_config = self.get_parameter("effort_controller_config").value
                if effort_config:
                    try:
                        self._effort_command = JointEffortCommand(effort_config, urdf)
                    except ValueError as exc:
                        # The launch picks the Berkeley Humanoid Lite effort
                        # profile by model path, which also matches the
                        # legs-only biped: its missing arm joints made every
                        # spawn fail.  Run without the effort input instead.
                        _emit_log(self.get_logger(), "warning",
                                  "Effort controller profile %s does not fit "
                                  "this robot (%s); running without joint "
                                  "effort input." % (effort_config, exc))
                        self._effort_command = None
                if self._effort_command is not None:
                    # Mirror the robot's own MJCF joint losses instead of the
                    # URDF's Gazebo-substitute damping (see
                    # _native_joint_dynamics): the balance law and walking
                    # policy were validated on the MJCF plant.
                    path, native = _native_joint_dynamics(
                        str(model), self._effort_command.names)
                    if native is None:
                        _emit_log(self.get_logger(), "warning",
                                  "MuJoCo effort plant: no MJCF beside %s names "
                                  "every effort joint; keeping the URDF "
                                  "<dynamics> (damping=5.0 is a Gazebo "
                                  "stabiliser the robot does not have)." % model)
                    else:
                        _emit_log(self.get_logger(), "info",
                                  "MuJoCo effort plant: joint losses mirrored "
                                  "from the robot's own MJCF (%s)." % path)
                    robot_mjcf = self._effort_command.add_actuators(
                        robot_mjcf, native)
                pd_config = self.get_parameter("joint_pd_config").value
                if pd_config and self._effort_command is None:
                    from robot_lab_mujoco.joint_pd import JointPDCommand
                    self._pd_command = JointPDCommand(pd_config)
                    robot_mjcf = self._pd_command.add_actuators(
                        robot_mjcf, float(self.get_parameter("pd_joint_armature").value))
                wheel_config = parse_drive_config(self.get_parameter('drive_config').value)
                housing=wheel_config.get('mujoco_wheel_housing_exclusions',False)
                if not isinstance(housing,bool):
                    raise ValueError('mujoco_wheel_housing_exclusions must be a boolean')
                if housing:
                    robot_mjcf=_exclude_wheel_housing_contacts(robot_mjcf,self._drive.wheel_joints)
                self._ramp_watchdog_stop = wheel_config.get('mujoco_ramp_watchdog_stop', False)
                if not isinstance(self._ramp_watchdog_stop, bool):
                    raise ValueError('mujoco_ramp_watchdog_stop must be a boolean')
                from robot_lab_utils.skid_steer import mujoco_steer_gain, steer_force_limit, wheel_force_limit
                robot_mjcf = _add_wheel_velocity_actuators(
                    robot_mjcf, self._drive.wheel_joints,
                    force_limit=wheel_force_limit(wheel_config),
                    armature=wheel_config.get('mujoco_wheel_armature', .005),
                    velocity_gain=wheel_config.get('mujoco_wheel_velocity_gain', 1.))
                robot_mjcf = _add_steer_position_actuators(
                    robot_mjcf, self._drive.steer_joints,
                    kp=mujoco_steer_gain(wheel_config),
                    force_limit=steer_force_limit(wheel_config))
                articulation_config = self.get_parameter('articulation_config').value
                if articulation_config:
                    if self._pd_command is not None or self._effort_command is not None:
                        raise ValueError('Articulation cannot share joint ownership with policy/effort input')
                    from robot_lab_utils.urdf_articulation import URDFArticulation, add_mujoco_articulation_actuators
                    articulation_contract = URDFArticulation(articulation_config, urdf, str(model))
                    self._articulation_spawn = articulation_contract.spawn_positions
                    if set(articulation_contract.joints) & set(self._drive.wheel_joints):
                        raise ValueError('Articulation cannot own drive wheels')
                    robot_mjcf = add_mujoco_articulation_actuators(robot_mjcf, articulation_contract)
                    robot_mjcf = _add_mechanical_couplings(robot_mjcf, articulation_contract)
                    robot_mjcf = _exclude_fixed_base_contacts(
                        robot_mjcf, articulation_contract.config.get('mujoco_base_contact_exclusions', ()))
                    robot_mjcf = _exclude_link_contacts(
                        robot_mjcf, articulation_contract.config.get('mujoco_contact_exclusions', ()))
                camera_offset = offset_from_root(
                    urdf, self.get_parameter("camera_link_name").value)
                if (self._workcell_camera is None or self._aux_pickup) and camera_offset is not None \
                        and self.get_parameter("camera_rate").value > 0:
                    robot_mjcf = _add_camera_to_base(
                        robot_mjcf, _CAMERA_NAME, camera_offset,
                        math.degrees(camera_model.vertical_fov(
                            self.get_parameter("camera_horizontal_fov").value,
                            self.get_parameter("camera_width").value,
                            self.get_parameter("camera_height").value)),
                        urdf=urdf, link=self.get_parameter("camera_link_name").value)
        elif self._robot_free:
            robot_mjcf = "<mujoco><worldbody/></mujoco>"
            self._model_source = "world_only"
        else:
            self.get_logger().warn("URDF not found; using fallback MJCF.")
            robot_mjcf = _FALLBACK_MJCF
            use_fallback = True

        # --- combine world + robot into single XML ---
        if world_xml and not use_fallback:
            world_mjcf = self._merge_mjcf(
                world_xml, robot_mjcf, logger=self.get_logger())
        else:
            world_mjcf = robot_mjcf

        from robot_lab_utils.actor_motion import actor_tracks
        self._actor_tracks = actor_tracks(self.get_parameter("actor_world").value) if world_xml else []
        if self._actor_tracks:
            world_mjcf = _add_actor_bodies(world_mjcf, self._actor_tracks,
                                           bool(self.get_parameter("actor_collisions").value))

        if self._workcell_camera is not None:
            world_mjcf = _add_workcell_camera(world_mjcf, self._workcell_camera,
                math.degrees(camera_model.vertical_fov(self.get_parameter('camera_horizontal_fov').value,
                    self.get_parameter('camera_width').value, self.get_parameter('camera_height').value)),
                name=_PICKUP_CAMERA_NAME if self._aux_pickup else _CAMERA_NAME)

        # --- build model ---
        # Diagnostics: the exact scene this bridge compiles, for offline
        # experiments with plain MuJoCo.
        dump = os.environ.get("ROBOT_LAB_MUJOCO_DUMP_XML")
        if dump:
            with open(dump, "w") as handle:
                handle.write(world_mjcf)
            self.get_logger().info("MuJoCo scene written to " + dump)
        from robot_lab_mujoco.world_collision import compile_world
        self._model, twins = compile_world(world_mjcf)
        if twins:
            self.get_logger().info("MuJoCo world mesh contact: %d box(es) use a convex twin" % twins)
        noslip_iterations = self.get_parameter('noslip_iterations').value
        if not -1 <= noslip_iterations <= 100:
            raise ValueError('noslip_iterations must be -1 (scene default) or between 0 and 100')
        if noslip_iterations >= 0:
            self._model.opt.noslip_iterations = noslip_iterations
            self.get_logger().info(f'MuJoCo NoSlip iterations: {noslip_iterations}')
        if self._pd_command is not None and self._pd_command.sticking_contacts:
            # A walking policy: the feet have to stand still on a slope.
            _sticking_contacts(self._model)
            if _feet_on_heightfields(self._model):
                self.get_logger().info('MuJoCo heightfield contacts: MPR instead of the native routine')
        implicit_wheels = parse_drive_config(self.get_parameter('drive_config').value).get(
            'mujoco_implicit_wheel_control', False)
        if not isinstance(implicit_wheels, bool):
            raise ValueError('mujoco_implicit_wheel_control must be a boolean')
        if implicit_wheels:
            self._model.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
            self.get_logger().info('MuJoCo wheel control uses implicitfast integration')
        from robot_lab_utils.urdf_springs import joint_springs
        for name, spring in joint_springs(urdf).items():
            joint = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if joint < 0:
                raise ValueError('Imported passive spring joint missing: '+name)
            self._model.jnt_stiffness[joint] = spring['stiffness']
            self._model.qpos_spring[self._model.jnt_qposadr[joint]] = spring['reference']
            self._model.dof_damping[self._model.jnt_dofadr[joint]] = spring['damping']
        physics_timestep = float(self.get_parameter("physics_timestep").value)
        if physics_timestep < 0 or not math.isfinite(physics_timestep):
            raise ValueError("physics_timestep must be finite and nonnegative")
        if physics_timestep:
            self._model.opt.timestep = physics_timestep
            self.get_logger().info("MuJoCo physics timestep: %.4f s" % physics_timestep)
        from robot_lab_mujoco.world_collision import configure_world_midphase
        if configure_world_midphase(self._model, self.get_parameter("world_midphase").value):
            self.get_logger().info(
                "MuJoCo midphase disabled for %d static world flex elements "
                "(same contacts, cheaper step)" % self._model.nflexelem)
        self._data = mujoco.MjData(self._model)
        gait_contacts = self.get_parameter("gait_contact_config").value
        if gait_contacts:
            from robot_lab_mujoco.gait_contacts import GaitContacts
            self._gait_contacts = GaitContacts(self._model, gait_contacts)
            self._gait_contacts.probes=json.loads(self.get_parameter('gait_probe_config').value or '{}')
            self._gait_contact_pub = self.create_publisher(String, '/gait/contacts', 10)
            self._gait_terrain_pub = self.create_publisher(String,'/gait/terrain',10)
            self._gait_terrain_at=-1.
        self._substeps, self._dt = _tick_pacing(self._tick_period, self._model.opt.timestep)
        self._camera = self._camera_setup()

        # --- find the root body that contains the free joint ---
        self._find_body_and_joints()
        expected_mass=parse_drive_config(self.get_parameter('drive_config').value).get('mujoco_expected_mass_kg')
        if expected_mass is not None:
            expected_mass=float(expected_mass)
            if not math.isfinite(expected_mass) or expected_mass<=0 or self._body_id<=0:
                raise ValueError('Invalid expected native robot mass')
            root=int(self._model.body_rootid[self._body_id])
            actual_mass=float(np.sum(self._model.body_mass[self._model.body_rootid==root]))
            if not math.isclose(actual_mass,expected_mass,rel_tol=.001,abs_tol=.001):
                raise ValueError('Compiled robot mass %.9f kg differs from source %.9f kg' % (actual_mass,expected_mass))
            self.get_logger().info('Compiled robot mass %.9f kg matches source contract' % actual_mass)
        self._apply_wheel_timestep(physics_timestep)
        scan_spec = self.get_parameter("height_scan").value
        if scan_spec:
            from robot_lab_adapter.legged_policy import HEIGHT_SCAN_TOPIC
            self._height_scan_spec = json.loads(scan_spec)
            self._height_scan_root = int(self._model.body_rootid[self._body_id])
            self._height_scan_pub = self.create_publisher(Float32MultiArray, HEIGHT_SCAN_TOPIC, 10)
            self.get_logger().info('Height scan on %s for the policy' % HEIGHT_SCAN_TOPIC)
        if self.get_parameter("robot_name").value == "unitree_go2":
            self._go2_foot_ids = [mujoco.mj_name2id(
                self._model, mujoco.mjtObj.mjOBJ_GEOM,
                leg + "_foot_contact_0") for leg in ("FL", "FR", "RL", "RR")]
            if min(self._go2_foot_ids) < 0:
                self.get_logger().warning(
                    "Go2 direct foot-contact telemetry unavailable: a foot geom is missing")
                self._go2_foot_ids = []
            else:
                self._go2_contact_pub = self.create_publisher(
                    Float64MultiArray, "/go2/foot_contact_forces", 10)
            # The trunk's own ground contact is what says the *ground* is
            # carrying a fallen robot rather than its legs, and the get-up
            # ladder cannot be closed on foot forces alone: on a settled rest
            # the feet read 0 N while the trunk rests on the floor. Published
            # separately so a consumer never has to infer it.
            self._go2_trunk_ids = [mujoco.mj_name2id(
                self._model, mujoco.mjtObj.mjOBJ_GEOM, "trunk_contact_0")]
            if min(self._go2_trunk_ids) < 0:
                self.get_logger().warning(
                    "Go2 trunk-contact telemetry unavailable: trunk_contact_0 is missing")
                self._go2_trunk_ids = []
            else:
                self._go2_trunk_pub = self.create_publisher(
                    Float64MultiArray, "/go2/trunk_contact_forces", 10)
            self._go2_support_ids = [mujoco.mj_name2id(
                self._model, mujoco.mjtObj.mjOBJ_GEOM, name)
                for name in GO2_SUPPORT_GEOM_NAMES]
            if min(self._go2_support_ids) < 0:
                missing = [name for name, geom_id in zip(
                    GO2_SUPPORT_GEOM_NAMES, self._go2_support_ids) if geom_id < 0]
                self.get_logger().warning(
                    "Go2 support-contact telemetry unavailable; missing geoms: "
                    + ", ".join(missing))
                self._go2_support_ids = []
            else:
                self._go2_support_pub = self.create_publisher(
                    Float64MultiArray, "/go2/support_contact_forces", 10)
        if self._effort_command is not None:
            self._effort_actuators = [mujoco.mj_name2id(
                self._model, mujoco.mjtObj.mjOBJ_ACTUATOR, name + "_effort")
                for name in self._effort_command.names]
            if min(self._effort_actuators) < 0:
                raise ValueError("configured effort actuator is missing")
            armature = float(self.get_parameter("effort_joint_armature").value)
            if armature < 0 or not math.isfinite(armature):
                raise ValueError("effort_joint_armature must be finite and nonnegative")
            if armature:
                for name in self._effort_command.names:
                    self._model.dof_armature[self._joint_name2dofadr[name]] = armature
                self.get_logger().info(
                    "MuJoCo effort joint armature: %.4f kg m^2" % armature)
            if self._effort_subscription is None:
                self._effort_subscription = self.create_subscription(
                    Float64MultiArray, self._effort_command.topic, self._on_joint_effort, 1)
            self.get_logger().info("Joint effort input: %s (%d joints, URDF limits)" % (
                self._effort_command.topic, len(self._effort_actuators)))

        # Spawn and reset use the same pose and initial physics state.
        self._reset_physics()
        if articulation_contract is not None:
            # The articulation servos' velocity terms need implicit
            # integration: under explicit Euler the MOLAR transfer roller
            # (1.4e-5 kg m^2 against kd 0.2) read -82 rad/s at a fixed angle
            # and its motion kept the base inhibited (2026-10-16).  The
            # robot MJCF's <option> is not carried into a merged world.
            self._model.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
            if articulation_contract.grip or articulation_contract.config.get('mujoco_grasp_contacts'):
                # A robot that holds objects.
                _sticking_contacts(self._model)
            pads = articulation_contract.config.get('mujoco_firm_pads', ())
            _firm_pads(self._model, pads)
            _soft_grip(self._model, articulation_contract, pads)
            from robot_lab_utils.urdf_articulation import ArticulationROS, BaseMotionWindow
            self._articulation = ArticulationROS(self, articulation_contract, urdf, str(model))
            self._base_motion = BaseMotionWindow()
            self._drive_hold = None
            if articulation_contract.config.get('mujoco_drive_hold') is True:
                from robot_lab_utils.urdf_articulation import DriveHold
                self._drive_hold = DriveHold(
                    name for name in articulation_contract.joints
                    if self._model.joint(name).type[0] == mujoco.mjtJoint.mjJNT_SLIDE)
            planning = articulation_contract.config.get('planning')
            if planning:
                if (not isinstance(planning, dict) or set(planning)-{'schema', 'backend', 'joints', 'rate_scale'}
                        or planning.get('schema') != 'robot_lab.articulation_plan.v1' or planning.get('backend') != 'mujoco'):
                    raise ValueError('Unknown source articulation planning contract')
                from robot_lab_mujoco.articulation_planner import ArticulationPlanner
                self._articulation.motion_planner = ArticulationPlanner(self, articulation_contract, urdf)
            # MOLAR's deck belt: payloads on the extended deck move with the
            # measured roller (Gazebo uses TrackController; R11 payload transfer).
            if (mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_BODY, "telescope_stage2") >= 0
                    and mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_JOINT, "transfer_roller_joint") >= 0):
                from robot_lab_mujoco.conveyor_belt import ConveyorBelt
                self._belt = ConveyorBelt(self._model, self._data, "telescope_stage2",
                                          "transfer_roller_joint", roller_radius=0.012)
        track_config = self.get_parameter("track_config").value
        if track_config:
            from robot_lab_mujoco.track_plant import TrackPlant
            self._tracks = TrackPlant(self._model, self._data, urdf, track_config, self._body_id)
            self._track_odom_pub = self.create_publisher(Odometry, "/robot_lab_controller/odom", 10)
            self.create_subscription(Twist, "/tracked/cmd_vel", self._on_track_cmd, 10)
            from std_msgs.msg import Float64
            for name, (servo, _, _) in self._tracks.flippers.items():
                self.create_subscription(Float64, "/tracked/flippers/%s/target" % name,
                                         lambda msg, servo=servo: servo.command(msg.data), 10)
            self.get_logger().info("MuJoCo tracks on %d collision geoms" % len(self._tracks.geoms))
        if self._drive is not None and not self._robot_free:
            from robot_lab_utils.skid_steer import wheel_friction_axes
            friction_axes = wheel_friction_axes(parse_drive_config(self.get_parameter('drive_config').value))
            if friction_axes is not None:
                from robot_lab_mujoco.tire_friction import TireFriction
                self._tires = TireFriction(self._model, self._data, self._drive.wheel_joints, friction_axes)
                self.get_logger().info("MuJoCo tyres: %g of the rolling friction along the axle" % self._tires.ratio)
        amphibious_config = self.get_parameter("amphibious_config").value
        if amphibious_config:
            from robot_lab_mujoco.amphibious_plant import AmphibiousPlant
            from std_msgs.msg import Float64
            self._amphibious = AmphibiousPlant(self._model, self._data, urdf, amphibious_config, self._body_id)
            drive = self._amphibious.drive
            self.create_subscription(Twist, "/amphibious/wheels", lambda msg: drive.command_wheels(
                msg.linear.x, msg.angular.z, msg.linear.y, msg.linear.z, float(self._data.time)), 10)
            for joint in drive.mounts:
                self.create_subscription(Float64, "/marine/thrusters/%s/force" % joint,
                    lambda msg, joint=joint: drive.command_thrust(joint, msg.data, float(self._data.time)), 10)
            self._marine_odom_pub = self.create_publisher(Odometry, "/marine/odometry", 10)
            self._marine_imu_pub = self.create_publisher(Imu, "/marine/imu", 10)
            self._amphibious_pub = self.create_publisher(String, "/amphibious/plant", 10)
            self._amphibious_state_at = -1.0
            self.get_logger().info("MuJoCo amphibious plant: %d buoyant shapes" % len(drive.shapes))

        # Truth for loose world objects (payloads, boxes): free-jointed
        # bodies outside the robot, as JSON {name: [x, y, z, qw, qx, qy, qz]}
        # on /simulation/free_bodies at 10 Hz. Reports only; nothing reads it back.
        robot_root = int(self._model.body_rootid[self._body_id])
        self._free_bodies = {
            mujoco.mj_id2name(self._model, mujoco.mjtObj.mjOBJ_BODY, int(self._model.jnt_bodyid[j])): int(self._model.jnt_bodyid[j])
            for j in range(self._model.njnt)
            if self._model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE
            and int(self._model.body_rootid[self._model.jnt_bodyid[j]]) != robot_root
            and mujoco.mj_id2name(self._model, mujoco.mjtObj.mjOBJ_BODY, int(self._model.jnt_bodyid[j]))}
        if self._free_bodies:
            self._free_bodies_pub = self.create_publisher(String, '/simulation/free_bodies', 10)
        pad_names = articulation_contract.config.get('grip_contact_geoms') if articulation_contract else None
        if pad_names is not None:
            if (not isinstance(pad_names, dict) or set(pad_names) != {'left', 'right'}
                    or any(not isinstance(name, str) for name in pad_names.values())):
                raise ValueError('Gripper contact telemetry needs left and right source pad geometry')
            pads = {mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_GEOM, name): side
                    for side, name in pad_names.items()}
            if (len(pads) != 2 or min(pads) < 0
                    or any(self._model.body_rootid[self._model.geom_bodyid[pad]] != robot_root for pad in pads)):
                raise ValueError('Expected two distinct gripper pads on the compiled robot')
            object_roots = {body: name for name, body in self._free_bodies.items()}
            self._articulation.grip_contacts = lambda: _grip_contact_forces(
                self._model, self._data, pads, object_roots)

        # Display-mode hold: joints keep their spawn pose through physics,
        # not by freezing the state.  Each held joint gets a passive
        # spring-damper to its spawn angle, so a legged or humanoid robot
        # stands instead of collapsing, while the simulation still moves it:
        # it settles onto the floor, sags under load and responds to pushes
        # (e.g. dragging it in the viewer), and /joint_states reports that
        # motion to RViz.  The previous kinematic hold clamped qpos and
        # pinned the base every tick, so the published joints never changed.
        # 'auto' holds robots without drive wheels, 'true' holds every
        # robot, 'false' leaves all joints free.
        if self._pd_command is not None:
            self._pd_actuators = [mujoco.mj_name2id(
                self._model, mujoco.mjtObj.mjOBJ_ACTUATOR, name + "_pd")
                for name in self._pd_command.names]
            if min(self._pd_actuators) < 0:
                raise ValueError("configured PD actuator is missing")
            # Velocity-dependent actuator forces are integrated implicitly.
            self._model.opt.integrator = int(mujoco.mjtIntegrator.mjINT_IMPLICITFAST)
            self.create_subscription(Float64MultiArray, self._pd_command.topic,
                                     self._on_joint_pd, 1)
            self.get_logger().info(
                "Joint PD input: %s (%d joints, in-step PD, implicitfast)"
                % (self._pd_command.topic, len(self._pd_actuators)))
        hold_mode = str(self.get_parameter("hold_position").value or "auto").lower()
        if self._pd_command is not None or self._articulation is not None:
            hold_mode = "false"  # the PD actuators own every listed joint
        has_drive = (getattr(self, "_lw_qpos_adr", -1) >= 0
                     or getattr(self, "_rw_qpos_adr", -1) >= 0
                     or any(joint in self._joint_name2id
                            for joint in self._drive.wheel_joints))
        self._hold_joints = (hold_mode == "true") or (hold_mode == "auto" and not has_drive)
        # Passive parts of a driven assembly (a mecanum's rollers) are
        # driven hardware: the hold would pin them and turn the roller wheel
        # into a solid tire, blocking the strafe the drive model commands
        # (0.014 of 0.30 m/s measured through this bridge on 2026-10-01,
        # against 0.28 m/s offline with the rollers free).
        self._driven_assembly_joints = driven_assembly_joints(
            urdf, self._drive.wheel_joints)
        if self._hold_joints:
            held = _add_joint_hold_springs(
                self._model, self._data,
                [name for name in self._joint_names
                 if name not in (self._lw_name, self._rw_name)
                 and name not in self._drive.wheel_joints
                 and name not in self._drive.steer_joints
                 and name not in self._driven_assembly_joints])
            self.get_logger().info(
                "Display hold active (hold_position=%s): %d joint(s) held at "
                "their spawn pose by spring-dampers" % (hold_mode, held))

        self.get_logger().info(
            "MuJoCo model loaded: %d bodies, %d joints"
            % (self._model.nbody, self._model.njnt)
        )

        # --- open viewer ---
        # Determine GUI mode: handle both boolean and string values from launch
        gui_param = self.get_parameter("gui").value
        # Convert string "true"/"false" to boolean if needed
        if isinstance(gui_param, str):
            gui_param = gui_param.lower() in ("true", "1", "yes")
        display = os.environ.get("DISPLAY")
        gui = bool(gui_param and display)
        self.get_logger().info(f"MuJoCo gui param={self.get_parameter('gui').value} (resolved={gui_param}), DISPLAY={display} -> mode={'GUI' if gui else 'DIRECT'}")
        if gui and mujoco.viewer is not None:
            try:
                self._viewer = mujoco.viewer.launch_passive(
                    self._model, self._data
                )
                if self._body_id > 0:
                    # The model's global extent includes the selected world;
                    # focus the actual robot subtree instead of a map origin.
                    geometry = []
                    for geom in range(self._model.ngeom):
                        body = int(self._model.geom_bodyid[geom])
                        while body > 0 and body != self._body_id:
                            body = int(self._model.body_parentid[body])
                        if body == self._body_id:
                            geometry.append(geom)
                    if geometry:
                        centers = self._data.geom_xpos[geometry]
                        radius = self._model.geom_rbound[geometry, None]
                        lower = np.min(centers-radius, axis=0)
                        upper = np.max(centers+radius, axis=0)
                        with self._viewer.lock():
                            self._viewer.cam.lookat[:] = (lower+upper)/2
                            self._viewer.cam.distance = max(1.5, 2*float(np.max(upper-lower)))
                self.get_logger().info("MuJoCo viewer opened (GUI).")
            except Exception as exc:
                self.get_logger().warn(
                    "Viewer GUI failed (%s); running headless." % exc
                )
                self._viewer = None
        else:
            self.get_logger().info("MuJoCo running headless (gui=%s, viewer=%s)." % (gui, mujoco.viewer is not None))
            self._viewer = None

        # --- start physics thread ---
        self._sensor_pending = None
        self._sensor_cond = threading.Condition()
        self._sensor_thread = None
        if self.get_parameter("sensor_thread").value:
            self._sensor_thread = threading.Thread(
                target=self._render_worker, args=(self._sensor_loop,), daemon=True)
            self._sensor_thread.start()
        if self._sensor_thread is None:
            self._thread = threading.Thread(target=self._render_worker, args=(self._loop,), daemon=True)
        else:
            self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        self.get_logger().info("MuJoCo spawner running.")

        # Signal readiness (R2.3).
        self._ready = True
        self._ready_pub.publish(Bool(data=True))

    # MJCF top-level sections that belong to the robot and must survive the
    # merge into a world.  Dropping <asset> was why every mesh-based robot
    # failed to load with "mesh '<name>' not found in geom N": the geoms
    # referenced meshes whose definitions had been thrown away.
    _MERGED_SECTIONS = (
        "asset", "default", "contact", "equality", "tendon",
        "actuator", "sensor", "keyframe",
    )

    @staticmethod
    def _merge_mjcf(world_path, robot_mjcf, logger=None):
        """Combine a world MJCF with a robot MJCF into one loadable model.

        Both documents keep their own assets, defaults and actuators; the
        robot's worldbody content is appended to the world's worldbody.  Asset
        file paths of both sides are made absolute first, because
        ``MjModel.from_xml_string`` resolves relative paths against the
        process working directory rather than the source XML's directory.
        """
        with open(world_path, "r") as fh:
            world_text = fh.read()

        world_text = MuJoCoSpawner._absolutize_asset_paths(
            world_text, os.path.dirname(os.path.abspath(world_path))
        )
        world_text = _stage_world_meshes(world_text, logger=logger,
                                         sdf_world=_world_sdf_for(world_path))

        try:
            world_root = ET.fromstring(world_text)
            robot_root = ET.fromstring(robot_mjcf)
        except ET.ParseError:
            # Unparseable input: fall back to the robot model alone rather
            # than emitting a half-merged document.
            return robot_mjcf

        # The robot compiler's meshdir is what makes its <asset> file paths
        # resolvable; bake it into the paths, then drop it so the merged
        # document does not inherit a directory the world does not share.
        robot_compiler = robot_root.find("compiler")
        meshdir = ""
        if robot_compiler is not None:
            meshdir = (robot_compiler.get("meshdir")
                       or robot_compiler.get("assetdir") or "")
        if meshdir:
            for asset in robot_root.iter():
                if asset.tag not in ("mesh", "hfield", "skin", "texture"):
                    continue
                path = asset.get("file")
                if path and not os.path.isabs(path):
                    asset.set("file", os.path.normpath(
                        os.path.join(meshdir, path)))

        # Carry over compiler settings that change how the robot is
        # interpreted (angles, inertia bounds) without the directory hints.
        if robot_compiler is not None:
            world_compiler = world_root.find("compiler")
            if world_compiler is None:
                world_compiler = ET.SubElement(world_root, "compiler")
            for key, value in robot_compiler.attrib.items():
                if key in ("meshdir", "assetdir", "texturedir"):
                    continue
                world_compiler.set(key, value)

        def section(root, tag):
            element = root.find(tag)
            if element is None:
                element = ET.SubElement(root, tag)
            return element

        for tag in MuJoCoSpawner._MERGED_SECTIONS:
            robot_section = robot_root.find(tag)
            if robot_section is None or not len(robot_section):
                continue
            target = section(world_root, tag)
            for child in list(robot_section):
                target.append(child)

        robot_worldbody = robot_root.find("worldbody")
        if robot_worldbody is not None:
            target = section(world_root, "worldbody")
            for child in list(robot_worldbody):
                target.append(child)

        return ET.tostring(world_root, encoding="unicode")

    @staticmethod
    def _absolutize_asset_paths(xml_text, base_dir):
        """Rewrite relative asset file paths to absolute ones.

        MuJoCo resolves relative asset paths against the process working
        directory when loading from a string (``MjModel.from_xml_string``),
        not against the XML file's own directory.  World MJCFs in the maps
        package reference meshes relative to their own location, and those
        of another package as ``package://``, so they must be made absolute
        before parsing.
        """
        from ament_index_python.packages import get_package_share_directory
        try:
            root = ET.fromstring(xml_text)
        except ET.ParseError:
            return xml_text

        asset_tags = ("mesh", "hfield", "skin", "texture")
        changed = False
        for elem in root.iter():
            # Strip any namespace prefix for the tag comparison.
            tag = elem.tag.split("}")[-1]
            if tag in asset_tags:
                f = elem.get("file")
                if not f or os.path.isabs(f):
                    continue
                folder = base_dir
                if f.startswith("package://"):
                    package, _, f = f[len("package://"):].partition("/")
                    folder = get_package_share_directory(package)
                elem.set(
                    "file", os.path.normpath(os.path.join(folder, f))
                )
                changed = True
            elif tag == "include":
                f = elem.get("file")
                if f and not os.path.isabs(f):
                    elem.set(
                        "file", os.path.normpath(os.path.join(base_dir, f))
                    )
                    changed = True

        if not changed:
            return xml_text
        return ET.tostring(root, encoding="unicode")

    def _find_body_and_joints(self):
        m = self._model
        self._free_joint_qpos_adr = -1
        self._body_id = -1
        self._joint_name2id = {}
        self._joint_name2dofadr = {}
        self._joint_names = []

        # The robot is the free joint _add_floating_base named after it; world
        # MJCF bodies (loose payloads, boxes) come first in the merged model
        # and must not be mistaken for it. Otherwise the first free joint.
        free = [i for i in range(m.njnt) if m.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE]
        named = "%s_freejoint" % (self.get_parameter("robot_name").value or "robot")
        own = [i for i in free if mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i) == named]
        if getattr(self, "_fixed_base", False):
            free = own = []     # a welded arm: its base is the world, every free body is scenery
        if own or free:
            i = (own or free)[0]
            self._free_joint_qpos_adr = m.jnt_qposadr[i]
            self._body_id = m.jnt_bodyid[i]

        if self._body_id < 0:
            self._body_id = 0

        lw = self.get_parameter("left_wheel_joint").value
        rw = self.get_parameter("right_wheel_joint").value
        self._lw_qpos_adr = -1
        self._rw_qpos_adr = -1

        for i in range(m.njnt):
            jtype = m.jnt_type[i]
            if jtype == mujoco.mjtJoint.mjJNT_FREE:
                continue
            jname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i)
            if jname is None:
                jname = "joint_%d" % i
            jadr = m.jnt_qposadr[i]
            self._joint_name2id[jname] = jadr
            # qvel is indexed by DOF address, not qpos address — they differ
            # once a free joint (7 qpos / 6 dof) precedes the hinge joints.
            self._joint_name2dofadr[jname] = m.jnt_dofadr[i]
            self._joint_names.append(jname)
            if jname == lw:
                self._lw_qpos_adr = jadr
                self._lw_name = jname
            elif jname == rw:
                self._rw_qpos_adr = jadr
                self._rw_name = jname

        self.get_logger().info(
            "Joints: %s   lw=%s rw=%s"
            % (self._joint_names, self._lw_name, self._rw_name)
        )

    def _loop(self):
        self._sensor_periods = (
            1.0 / max(self.get_parameter("publish_rate").value, 1.0),
            1.0 / max(self.get_parameter("scan_rate").value, 0.1),
            1.0 / max(self._camera["rate"], 0.1) if self._camera else 0.0)
        self._last_sensor = [0.0, 0.0, 0.0]
        from robot_lab_mujoco.static_flex_step import next_deadline
        # The optional cap changes only the sleep deadline. The model
        # timestep, substep count, /clock and sensor intervals stay intact.
        flex_period = self._dt / (1.05 if self.get_parameter('flex_headroom').value else 1.)
        deadline = None
        self._profile = _LoopProfile(float(self.get_parameter("profile_period_s").value), self.get_logger())
        while self._running and rclpy.ok():
            now = time.monotonic()

            with self._physics_lock:
                with getattr(self, "_profile", _NO_PROFILE).phase("physics"):
                    self._step_physics()
                try:
                    with getattr(self, "_profile", _NO_PROFILE).phase("publish"):
                        self._publish_due()
                except Exception:
                    # Launch's SIGINT can shut ROS down before this thread.
                    if not rclpy.ok():
                        break
                    raise

                if self._viewer is not None and self._viewer.is_running():
                    self._viewer.sync()

            dt = time.monotonic() - now
            self._profile.tick()
            if getattr(self, '_world_step', None) is not None:
                # The ordinary catch-up loop discounts time spent running
                # extra steps. Carry an absolute deadline instead, including
                # publishing, profiling, sleep and all intervening work.
                # A late tick skips sleep but still executes full physics,
                # command sampling and sensors. Never advance the ROS clock
                # to make up missed time.
                if self._sim_step <= 1:
                    deadline = None
                finished = time.monotonic()
                deadline = next_deadline(deadline, now, finished, flex_period, self._max_catch_up_ticks)
                if deadline > finished:
                    with self._profile.phase("sleep"):
                        time.sleep(max(0., deadline - time.monotonic()))
                continue
            if dt < self._dt:
                pause, self._time_debt = _pacing_sleep(
                    self._dt, dt, self._time_debt, (self._max_catch_up_ticks + 1) * self._dt)
                if pause > 0:
                    with self._profile.phase("sleep"):
                        slept = time.monotonic()
                        time.sleep(pause)
                        self._time_debt += max(0.0, time.monotonic() - slept - pause)
            else:
                # A tick that overran its budget must not turn into slow
                # motion.  Everything above - physics, the sensor publishes,
                # the viewer sync - shares one fixed per-tick budget, and a
                # scan or camera render easily pushes a tick past it; the loop
                # then simply started fewer ticks per second, so simulated
                # time fell behind the wall clock and the whole run played at
                # a fraction of real speed (measured RTF 0.52 at 8 ms of work
                # per tick, which reads as "running at half speed").
                #
                # Catch up instead: run the ticks the elapsed time actually
                # paid for, so simulated time tracks real time.  The extra
                # steps run under the same physics lock and reuse the command
                # already sampled for this tick, which keeps the drive ramp
                # and the watchdog on their original cadence.
                self._catch_up(now)

    def _publish_due(self):
        """Publish every sensor whose simulated-time period has elapsed.

        Runs after each physics tick, including the catch-up ticks, so
        sensor and state rates follow simulated time exactly; checking only
        once per loop let a catch-up burst delay a camera frame by up to the
        burst length (0.216 s frame spacing for a 0.2 s camera) and skip
        joint-state/clock publications in between.
        """
        pub_dt, scan_dt, camera_dt = self._sensor_periods
        last = self._last_sensor
        # Sensor rates describe simulated time. Scheduling the camera by wall
        # time made a slow render immediately trigger another render,
        # starving physics of all but one step per frame.
        sim_time = self._sim_t
        if self._sim_step == 1:
            # Publish immediately after spawn or a clock-reset service.
            last[:] = [sim_time - pub_dt, sim_time - scan_dt, sim_time - camera_dt]
        if sim_time - last[0] + 1e-9 >= pub_dt:
            last[0] = sim_time
            if not getattr(self, "_robot_free", False):
                self._pub_joint_states()
                if self._gait_contact_pub is not None:
                    measured = self._gait_contacts.measure(self._model, self._data)
                    measured['clock_time'] = self._sim_t
                    self._gait_contact_pub.publish(String(data=json.dumps(measured, allow_nan=False)))
                    if self._gait_contacts.probes and time.monotonic()-self._gait_terrain_at>=.1:
                        self._gait_terrain_at=time.monotonic()
                        try:terrain=self._gait_contacts.terrain(self._model,self._data,self._sim_t)
                        except ValueError as exc:terrain=dict(clock_time=self._sim_t,error=str(exc),feet={})
                        self._gait_terrain_pub.publish(String(data=json.dumps(terrain,allow_nan=False)))
                if self._go2_contact_pub is not None:
                    forces = Float64MultiArray()
                    forces.data = _foot_world_contact_forces(
                        self._model, self._data, self._go2_foot_ids)
                    self._go2_contact_pub.publish(forces)
                if self._go2_trunk_pub is not None:
                    trunk = Float64MultiArray()
                    trunk.data = [_world_normal_contact_force(
                        self._model, self._data, self._go2_trunk_ids)]
                    self._go2_trunk_pub.publish(trunk)
                if self._go2_support_pub is not None:
                    support = Float64MultiArray()
                    support.data = _world_contact_forces(
                        self._model, self._data, self._go2_support_ids)
                    self._go2_support_pub.publish(support)
                self._pub_odom()
                if self._tracks is not None:
                    self._pub_track_odom()
                if self._amphibious is not None:
                    self._pub_amphibious()
                self._pub_imu()
                if self._height_scan_pub is not None:
                    self._pub_height_scan()
                if (getattr(self, '_free_bodies_pub', None) is not None
                        and sim_time - getattr(self, '_free_bodies_t', -1.0) + 1e-9 >= 0.1):
                    self._free_bodies_t = sim_time
                    self._free_bodies_pub.publish(String(data=json.dumps({
                        name: [float(v) for v in self._data.xpos[body]] + [float(v) for v in self._data.xquat[body]]
                        for name, body in self._free_bodies.items()})))
            self._pub_clock()
        if sim_time - last[1] + 1e-9 >= scan_dt:
            last[1] = sim_time
            if not getattr(self, "_robot_free", False):
                if getattr(self, "_sensor_thread", None) is not None:
                    self._sensor_submit("scan")
                else:
                    with getattr(self, "_profile", _NO_PROFILE).phase("scan"):
                        self._pub_scan()
        if self._camera is not None and sim_time - last[2] + 1e-9 >= camera_dt:
            last[2] = sim_time
            if getattr(self, "_sensor_thread", None) is not None:
                self._sensor_submit("camera")
            else:
                with getattr(self, "_profile", _NO_PROFILE).phase("camera"):
                    self._pub_camera()

    def _sensor_submit(self, kind):
        """Hand the sensor thread the state this sensor is due at (physics lock held)."""
        snapshot = dict(qpos=self._data.qpos.copy(), mocap_pos=self._data.mocap_pos.copy(),
                        mocap_quat=self._data.mocap_quat.copy(), time=float(self._data.time),
                        pose=(np.array(self._bpos, dtype=float), np.array(self._born, dtype=float)),
                        stamp=self._stamp(), kinds={kind})
        with self._sensor_cond:
            pending = self._sensor_pending
            if pending is not None:
                # Still waiting: one newer state serves both requests.
                snapshot["kinds"] |= pending["kinds"]
                self._sensor_superseded = getattr(self, "_sensor_superseded", 0) + 1
            self._sensor_pending = snapshot
            self._sensor_cond.notify()

    def _render_worker(self, loop):
        # EGL may already be terminated when Python finalizes Renderer.
        # Only the thread publishing camera images owns these contexts.
        from robot_lab_mujoco.camera_render import close_renderers
        try:
            loop()
        finally:
            close_renderers(self._camera)

    def _sensor_loop(self):
        """Scan and camera from snapshots, on their own MjData (P4)."""
        data = mujoco.MjData(self._model)
        while self._running and rclpy.ok():
            with self._sensor_cond:
                if self._sensor_pending is None:
                    self._sensor_cond.wait(timeout=0.5)
                snapshot, self._sensor_pending = self._sensor_pending, None
            if snapshot is None:
                continue
            data.qpos[:] = snapshot["qpos"]
            data.mocap_pos[:] = snapshot["mocap_pos"]
            data.mocap_quat[:] = snapshot["mocap_quat"]
            data.time = snapshot["time"]
            # Positions, frames and cameras only: rays and rendering need nothing else.
            mujoco.mj_kinematics(self._model, data)
            mujoco.mj_comPos(self._model, data)
            mujoco.mj_camlight(self._model, data)
            profile = getattr(self, "_profile", _NO_PROFILE)
            try:
                if "scan" in snapshot["kinds"]:
                    with profile.phase("scan"):
                        self._pub_scan(data, snapshot["pose"], snapshot["stamp"])
                if "camera" in snapshot["kinds"] and self._camera is not None:
                    with profile.phase("camera"):
                        self._pub_camera(data, snapshot["stamp"])
            except Exception:
                if not rclpy.ok():
                    break
                raise

    def _catch_up(self, tick_start):
        """Run the whole ticks that elapsed wall time is owed, bounded.

        Whole ticks only, and the number per pass is capped: without a cap a
        single stall (a blocking render, a debugger, a suspended process)
        would queue a burst of physics that takes longer to run than the stall
        did, and the run would fall further behind instead of recovering.
        Beyond the cap the deficit is dropped, so the simulator stays
        responsive and simply resumes at real time.

        The sub-tick remainder is carried in ``_time_debt`` rather than
        discarded.  Dropping it would leak a fraction of a tick on every
        overrun, and since the loop can only ever run *whole* ticks those
        fractions would add up into a permanent slow drift rather than
        settling - the run would creep slower than real time even with
        catch-up enabled.
        """
        elapsed = time.monotonic() - tick_start
        self._time_debt += elapsed
        owed = int(self._time_debt / self._dt) - 1   # this tick already ran
        self._time_debt -= (owed + 1) * self._dt
        owed = max(0, min(owed, self._max_catch_up_ticks))
        for _ in range(owed):
            with self._physics_lock:
                with self._profile.phase("physics"):
                    self._step_physics()
                try:
                    with self._profile.phase("publish"):
                        self._publish_due()
                except Exception:
                    if not rclpy.ok():
                        return
                    raise
                if self._viewer is not None and self._viewer.is_running():
                    self._viewer.sync()

    def _step_physics(self):
        """Apply the current command and advance one tick under the physics lock."""
        with self._twist_lock:
            command = self._twist
            stale = (time.monotonic() - self._last_cmd_time) > self._watchdog_timeout
        if stale:
            command = Twist()
            if self._drive.kind == "diff" and not getattr(self, '_ramp_watchdog_stop', False):
                self._drive.reset()
        if self._articulation is not None:
            names = self._articulation.contract.joints
            positions = {name: float(self._data.qpos[self._joint_name2id[name]]) for name in names}
            velocities = {name: float(self._data.qvel[self._joint_name2dofadr[name]]) for name in names}
            moving = self._base_motion.moving(
                float(self._data.time), self._bpos, self._born, self._articulation.base_limits,
                (*self._blin[:2], self._bang[2]))
            hold = None
            if getattr(self, '_drive_hold', None) is not None:
                requested = any((command.linear.x, command.linear.y, command.angular.z))
                hold = self._drive_hold.update(self._articulation.contract, positions, requested, moving)
            targets = self._articulation.step(positions, velocities, self._dt,
                base_moving=moving or hold is not None, base_hold=hold)
            for values in targets.values():
                for name, value in values.items():
                    self._set_actuator(name, '_articulation', value)
            # Gravity feedforward on the position servos, as a geared motor
            # carries its load: the PD alone (kp 20000 N/m) held the 14 kg
            # MOLAR carriage 7 mm low, and each Stop, which holds the
            # measured position, lowered it another 7 mm (2026-10-16).
            self._apply_articulation_gravity()
            if self._articulation.base_inhibited:
                with self._twist_lock:
                    self._twist = Twist()
                    self._last_cmd_time = -math.inf
                command = Twist()
                self._drive.reset()
        if self._model.nu > 0 and not getattr(self, "_robot_free", False):
            targets = self._drive.targets(
                command.linear.x, command.angular.z, dt=self._dt,
                **({"vy": command.linear.y}
                    if self._drive.kind in ("mecanum", "four_wheel_steer")
                    else {"measured_wz": self._bang[2],"measured_vx": self._blin[0]}
                    if self._drive.kind == "skid_steer" else {}))
            for joint, rate in targets.velocity.items():
                self._set_actuator(joint, "_velocity", max(-50.0, min(50.0, rate)))
            for joint, angle in targets.position.items():
                self._set_actuator(joint, "_position", angle)
        if self._effort_command is not None:
            with self._twist_lock:
                values = self._effort_command.command(time.monotonic(), self._watchdog_timeout)
            self._data.ctrl[self._effort_actuators] = values
        if self._pd_command is not None:
            with self._twist_lock:
                values = self._pd_command.command(time.monotonic())
                self._pd_command.set_gains(self._model, self._pd_actuators, time.monotonic())
            self._data.ctrl[self._pd_actuators] = values
        culling = getattr(self, "_flex_culling", None)
        if culling is None and self._model.nflex and self.get_parameter("world_flex_culling").value:
            from robot_lab_mujoco.world_collision import StaticFlexCulling
            culling = self._flex_culling = StaticFlexCulling(self._model, self._data)
            self.get_logger().info("MuJoCo static flex culling for %d world flexes" % len(culling.flexes))
            if os.environ.get('ROBOT_LAB_STATIC_FLEX') == '1' and self._tires is None:
                from robot_lab_mujoco.static_flex_step import StaticFlexStep
                try:
                    self._world_step = StaticFlexStep(mujoco, self._model, self._data)
                except ValueError as exc:
                    self.get_logger().warning(f'{exc}. Using standard mj_step.')
                else:
                    self._profile.flex_step = self._world_step
                    if self.get_parameter('flex_headroom').value:
                        self.get_logger().info('Static flex pacing cap 1.05x, simulation step unchanged')
                    self.get_logger().info('Enabled experimental static world flex reuse')
        profile = getattr(self, "_profile", _NO_PROFILE)
        if culling:
            with profile.phase("static_flex_culling"):
                culling.update(self._model, self._data)
        with profile.phase("mj_step"):
            for _ in range(self._substeps):
                self._apply_perturbation()
                self._move_actors()
                if getattr(self, "_belt", None) is not None:
                    self._belt.step()
                if self._tracks is not None:
                    self._tracks.step(float(self._data.time), float(self._model.opt.timestep))
                if self._amphibious is not None:
                    self._amphibious.step(float(self._data.time))
                if self._tires is not None:
                    self._tires.step()
                elif getattr(self, '_world_step', None) is not None:
                    self._world_step.step(self._model, self._data)
                else:
                    mujoco.mj_step(self._model, self._data)
        self._sim_step += 1
        self._read_physics_state()

    def _move_actors(self):
        """Put each actor's mocap body at its scripted pose for the coming step."""
        if not self._actor_tracks:
            return
        if not hasattr(self, '_actor_mocap'):
            self._actor_mocap = [int(self._model.body_mocapid[mujoco.mj_name2id(
                self._model, mujoco.mjtObj.mjOBJ_BODY, 'actor__' + track.actor['name'])])
                for track in self._actor_tracks]
            self.get_logger().info('MuJoCo actors: %s' % ', '.join(
                track.actor['name'] for track in self._actor_tracks))
        t = float(self._data.time)
        for track, mocap in zip(self._actor_tracks, self._actor_mocap):
            pose = track.pose(t)
            if pose is None:
                continue
            self._data.mocap_pos[mocap] = pose[:3]
            self._data.mocap_quat[mocap] = (math.cos(pose[3] / 2.), 0., 0., math.sin(pose[3] / 2.))

    def _apply_perturbation(self):
        """Apply the optional bounded body-frame force pulse before a step."""
        self._data.xfrc_applied[self._body_id, :] = 0.0
        force = float(self.get_parameter("perturbation_force_n").value)
        start = float(self.get_parameter("perturbation_start_s").value)
        duration = float(self.get_parameter("perturbation_duration_s").value)
        if force > 0.0 and duration > 0.0 and start <= self._data.time < start + duration:
            self._data.xfrc_applied[self._body_id, self._perturbation_axis] = force

    def _read_physics_state(self):
        """Refresh publisher state from the model after a step or reset."""
        self._sim_t = float(self._data.time) + self._sim_time_offset
        self._bpos = list(self._data.xpos[self._body_id])
        self._born = xyzw_from_wxyz(self._data.xquat[self._body_id])
        self._bang, self._blin = _body_frame_velocity(
            self._model, self._data, self._body_id)
        self._jpos = [float(self._data.qpos[self._joint_name2id[name]])
                      for name in self._joint_names]
        self._jvel = [float(self._data.qvel[self._joint_name2dofadr[name]])
                      for name in self._joint_names]

    def _reset_physics(self):
        """Restore all model state, spawn pose and a stopped command."""
        self._sim_time_offset = self._sim_t
        mujoco.mj_resetData(self._model, self._data)
        if hasattr(self._drive, "reset"):
            self._drive.reset()
        adr = self._free_joint_qpos_adr
        if adr >= 0:
            self._data.qpos[adr:adr + 3] = [
                self.get_parameter("spawn_" + axis).value for axis in ("x", "y", "z")]
            # Free-joint quaternion is (w, x, y, z). Yaw rotates about z; the
            # optional pitch/roll place a settled fallen pose for get-up tests.
            self._data.qpos[adr + 3:adr + 7] = _spawn_attitude_quaternion(
                self.get_parameter("spawn_yaw").value,
                self.get_parameter("spawn_pitch").value,
                self.get_parameter("spawn_roll").value)
        initial_joints = self.get_parameter("initial_joint_positions").value
        if initial_joints:
            positions = json.loads(initial_joints)
            if not isinstance(positions, dict):
                raise ValueError("initial_joint_positions must be a JSON object")
            for name, value in positions.items():
                if name not in self._joint_name2id or not math.isfinite(float(value)):
                    raise ValueError("invalid initial joint position for " + str(name))
                joint_id = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_JOINT, name)
                value = float(value)
                if self._model.jnt_limited[joint_id]:
                    lower, upper = self._model.jnt_range[joint_id]
                    value = max(lower, min(upper, value))
                self._data.qpos[self._joint_name2id[name]] = value
        # Articulated joints whose range excludes 0 (URDFArticulation.spawn_positions).
        for name, value in self._articulation_spawn.items():
            if name in self._joint_name2id:
                self._data.qpos[self._joint_name2id[name]] = value
        with self._twist_lock:
            self._twist = Twist()
            self._last_cmd_time = 0.0
            if self._effort_command is not None:
                self._effort_command.clear()
            if self._pd_command is not None:
                self._pd_command.clear()
            if self._articulation is not None:
                self._articulation.reset()
                if getattr(self, "_drive_hold", None) is not None:
                    self._drive_hold.reset()
        self._sim_step = 0
        # Physics episode time restarts; ROS time continues from the offset.
        # Discard accumulated wall debt from the previous physical episode.
        self._time_debt = 0.0
        if hasattr(self._data, "xfrc_applied"):
            self._data.xfrc_applied[:, :] = 0.0
        if getattr(self, "_belt", None) is not None:
            self._belt.applied = {}
        if self._tracks is not None:
            self._data.qfrc_applied[:] = 0.0
            self._tracks.reset()
        if self._amphibious is not None:
            self._data.qfrc_applied[:] = 0.0
            self._amphibious.reset()
        if getattr(self, "_flex_culling", None) is not None:
            self._flex_culling.restore(self._model)    # the robot jumped; cull again next tick
        mujoco.mj_forward(self._model, self._data)
        gait_floor = self.get_parameter('gait_floor_reference').value
        if adr >= 0 and self._gait_contacts is not None and gait_floor:
            reference = float(gait_floor)
            if not math.isfinite(reference):
                raise ValueError('Gait floor reference must be finite')
            result = self._gait_contacts.align_spawn(self._model, self._data, adr, reference)
            self.get_logger().info('Measured initial foothold placement: ' + json.dumps(result))
        # Place the lowest robot collision surface above the ground plane.
        # A trunk-rooted robot and a wheel-footprint-rooted robot cannot use
        # the same literal root z when the GUI selects a zero-height spawn.
        if adr >= 0:
            bottom = float("inf")
            for geom_id in range(self._model.ngeom):
                body_id = int(self._model.geom_bodyid[geom_id])
                while body_id > 0 and body_id != self._body_id:
                    body_id = int(self._model.body_parentid[body_id])
                if body_id != self._body_id or not (
                        self._model.geom_contype[geom_id] or self._model.geom_conaffinity[geom_id]):
                    continue
                bottom = min(bottom, _geom_bottom_z(self._model, self._data, geom_id))
            lift = max(0.0, .002 - bottom)
            self._data.qpos[adr + 2] += lift
            if lift > .001:
                self.get_logger().info("Spawn ground clearance: raised root by %.4f m" % lift)
            mujoco.mj_forward(self._model, self._data)
        self._read_physics_state()

    def _apply_articulation_gravity(self):
        """Reserve the gravity force from the same source-bounded servo budget.

        The feedforward ramps in over the first second after a (re)spawn:
        qfrc_bias holds the slides against gravity, not against the base's
        own acceleration, so during the spawn drop it raised the falling lift
        10 mm and the landing then drove it 9-11 mm below 0, past the
        contract's measurement allowance (2026-10-19).
        """
        ramp = max(0., min(1., float(self._data.time)/_ARTICULATION_FEEDFORWARD_RAMP_S))
        contract = self._articulation.contract
        passive_load = {}
        for name, coupling in contract.couplings.items():
            if coupling.get('passive'):
                leader = coupling['joint']
                load = self._data.qfrc_bias[self._joint_name2dofadr[name]] * coupling['multiplier']
                passive_load[leader] = passive_load.get(leader, 0.) + float(load)
        for name, spec in contract.joints.items():
            if spec['mode'] != 'position' or contract.couplings.get(name, {}).get('passive'):
                continue
            dof = self._joint_name2dofadr[name]
            bias = float(self._data.qfrc_bias[dof]) + passive_load.get(name, 0.)
            feedforward, reserve = effort_budget(ramp*bias, spec['effort'])
            # Looked up like _set_actuator: a joint may get its first target
            # after this runs (R2's 42-joint upper bodies, 2026-11-18).
            actuator = self._actuator_index(name + '_articulation')
            if actuator < 0:
                raise ValueError('Missing articulation actuator: '+name)
            self._model.actuator_forcerange[actuator] = (-reserve, reserve)
            self._data.qfrc_applied[dof] = feedforward

    def _actuator_index(self, key):
        """Actuator id by name (cached; -1 when the model has none)."""
        index = self._actuator_ids.get(key)
        if index is None:
            index = mujoco.mj_name2id(self._model, mujoco.mjtObj.mjOBJ_ACTUATOR, key)
            self._actuator_ids[key] = index
        return index

    def _set_actuator(self, joint_name, suffix, value):
        """Set the control of the actuator the bridge added for a drive joint."""
        index = self._actuator_index(joint_name + suffix)
        if index >= 0:
            self._data.ctrl[index] = value
        elif suffix == "_velocity":
            self._set_velocity_actuator(joint_name, value)

    def _set_velocity_actuator(self, joint_name, velocity):
        m = self._model
        for i in range(m.nu):
            aname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
            if aname and joint_name in aname:
                self._data.ctrl[i] = velocity
                return
            trnid = m.actuator_trnid[i]
            if trnid[0] >= 0:
                jname = mujoco.mj_id2name(
                    m, mujoco.mjtObj.mjOBJ_JOINT, trnid[0]
                )
                if jname == joint_name:
                    self._data.ctrl[i] = velocity
                    return

    # ------------------------------------------------------------------
    # ROS 2 publishers
    # ------------------------------------------------------------------
    def _stamp(self):
        return sim_stamp(self._sim_t)

    def _pub_joint_states(self):
        m = JointState()
        m.header.stamp = self._stamp()
        m.name = list(self._joint_names)
        m.position = list(self._jpos)
        m.velocity = list(self._jvel)
        m.effort = [float(self._data.qfrc_actuator[self._joint_name2dofadr[name]])
                    for name in self._joint_names]
        self._js_pub.publish(m)

    def _pub_odom(self):
        m = Odometry()
        m.header.stamp = self._stamp()
        m.header.frame_id = "odom"
        m.child_frame_id = self._base_frame
        m.pose.pose.position = Point(x=self._bpos[0], y=self._bpos[1], z=self._bpos[2])
        m.pose.pose.orientation = Quaternion(x=self._born[0], y=self._born[1], z=self._born[2], w=self._born[3])
        m.twist.twist.linear = Vector3(x=self._blin[0], y=self._blin[1], z=self._blin[2])
        m.twist.twist.angular = Vector3(x=self._bang[0], y=self._bang[1], z=self._bang[2])
        self._odom_pub.publish(m)

    def _pub_amphibious(self):
        """Gazebo's /marine/odometry (map -> base_link, body-frame twist), /marine/imu and /amphibious/plant."""
        stamp = self._stamp()
        quaternion = Quaternion(x=self._born[0], y=self._born[1], z=self._born[2], w=self._born[3])
        rotation = self._data.xmat[self._body_id].reshape(3, 3)
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(self._model, self._data, mujoco.mjtObj.mjOBJ_BODY, self._body_id, velocity, 0)
        linear = velocity[3:] + np.cross(velocity[:3], self._data.xpos[self._body_id] - self._data.xipos[self._body_id])
        body_linear, body_angular = rotation.T @ linear, rotation.T @ velocity[:3]
        m = Odometry()
        m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, "map", "base_link"
        position = self._data.xpos[self._body_id]
        m.pose.pose.position = Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))
        m.pose.pose.orientation = quaternion
        m.twist.twist.linear = Vector3(x=float(body_linear[0]), y=float(body_linear[1]), z=float(body_linear[2]))
        m.twist.twist.angular = Vector3(x=float(body_angular[0]), y=float(body_angular[1]), z=float(body_angular[2]))
        self._marine_odom_pub.publish(m)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, "base_link"
        imu.orientation = quaternion
        imu.orientation_covariance = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001]
        imu.angular_velocity = Vector3(x=float(body_angular[0]), y=float(body_angular[1]), z=float(body_angular[2]))
        self._marine_imu_pub.publish(imu)
        if self._sim_t - self._amphibious_state_at >= 0.1:
            self._amphibious_state_at = self._sim_t
            self._amphibious_pub.publish(String(data=self._amphibious.drive.plant_message(self._sim_t)))

    def _on_track_cmd(self, msg):
        if self._tracks is not None:
            self._tracks.drive.command(msg.linear.x, msg.angular.z, float(self._data.time))

    def _pub_track_odom(self):
        """Track dead reckoning, as Gazebo's TrackedVehicle odometry."""
        drive = self._tracks.drive
        x, y, yaw = drive.pose
        m = Odometry()
        m.header.stamp = self._stamp()
        m.header.frame_id = "odom"
        m.child_frame_id = self._base_frame
        m.pose.pose.position = Point(x=x, y=y, z=0.0)
        m.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        m.twist.twist.linear = Vector3(x=drive.velocity[0], y=0.0, z=0.0)
        m.twist.twist.angular = Vector3(x=0.0, y=0.0, z=drive.velocity[1])
        self._track_odom_pub.publish(m)

    def _pub_height_scan(self):
        """Base height above the terrain at the policy's scan points (legged_policy.HEIGHT_SCAN)."""
        from robot_lab_adapter.legged_policy import height_scan_world
        x, y, z, w = self._born
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        points = height_scan_world(self._bpos[:2], yaw, self._height_scan_spec)
        ground = height_scan(self._model, self._data, points, self._bpos[2] + 1.0, self._height_scan_root)
        self._height_scan_pub.publish(Float32MultiArray(data=[float(v) for v in self._bpos[2] - ground]))

    def _pub_imu(self):
        m = Imu()
        m.header.stamp = self._stamp()
        m.header.frame_id = self.get_parameter('imu_link_name').value
        m.orientation = Quaternion(x=self._born[0], y=self._born[1], z=self._born[2], w=self._born[3])
        m.orientation_covariance = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001]
        m.angular_velocity = Vector3(x=self._bang[0], y=self._bang[1], z=self._bang[2])
        m.angular_velocity_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01]
        m.linear_acceleration = Vector3(x=0.0, y=0.0, z=9.81)
        m.linear_acceleration_covariance = [0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1]
        self._imu_pub.publish(m)

    def _on_reset(self, request, response):
        """Reset the simulation (R2.3)."""
        try:
            with self._physics_lock:
                if self._body_id >= 0 and self._model is not None:
                    self._reset_physics()
                    self._reset_notifications.notify()
                    self.get_logger().info("Simulation reset")
                    response.success = True
                    response.message = "Simulation reset successfully"
                else:
                    response.success = False
                    response.message = "No robot loaded"
        except Exception as e:
            response.success = False
            response.message = f"Reset failed: {e}"
            self.get_logger().error(f"Reset failed: {e}")
        return response

    def _publish_health(self):
        """Publish health status (R2.3)."""
        msg = DiagnosticArray()
        status = DiagnosticStatus()
        status.name = "mujoco_spawner"
        status.hardware_id = "mujoco"

        if self._ready and self._body_id >= 0:
            status.level = DiagnosticStatus.OK
            status.message = "running"
        elif self._body_id < 0:
            status.level = DiagnosticStatus.WARN
            status.message = "no robot loaded"
        else:
            status.level = DiagnosticStatus.ERROR
            status.message = "not ready"

        status.values.append(KeyValue(key="ready", value=str(self._ready)))
        status.values.append(
            KeyValue(key="body_id", value=str(self._body_id)))
        status.values.append(
            KeyValue(key="sim_t", value=f"{self._sim_t:.3f}"))
        status.values.append(
            KeyValue(key="model_source",
                     value=str(getattr(self, "_model_source", "unknown"))))
        msg.status.append(status)
        self._health_pub.publish(msg)

    def _pub_clock(self):
        clock_msg = RosClock()
        clock_msg.clock = self._stamp()
        self._clock_pub.publish(clock_msg)

    def _blind_model(self):
        """The model without this robot, copied when a scan first needs it."""
        if getattr(self, "_scan_model", None) is None:
            self._scan_model = _model_without_robot(self._model, self._body_id)
        return self._scan_model

    def _pub_scan(self, data=None, pose=None, stamp=None):
        """Publish one scan of *data* (default: the live state) from the base *pose*."""
        data = self._data if data is None else data
        bpos, born = pose if pose is not None else (self._bpos, self._born)
        n = int(self.get_parameter("scan_samples").value)
        am = self.get_parameter("scan_range_min").value
        ax = self.get_parameter("scan_range_max").value
        ai = 2.0 * math.pi / n

        base_q = wxyz_from_xyzw(born)
        if self._laser_offset is not None:
            origin, laser_q = mounted_pose(
                bpos, base_q, self._laser_offset)
        else:
            # No laser link in the description: same fallback as PyBullet.
            origin = (bpos[0], bpos[1], bpos[2] + 0.12)
            laser_q = base_q
        lp = np.array(origin, dtype=np.float64)
        # Angles are in the laser frame; Bumperbot's laser is mounted facing
        # backwards, so the base heading is not the scan heading.
        byaw = yaw_of(laser_q)

        angles = byaw - math.pi + np.arange(n) * ai
        ranges = _scan_ranges(self._model, data, lp, angles,
                              self._body_id, am, ax, self._blind_model).tolist()

        msg = LaserScan()
        msg.header.stamp = self._stamp() if stamp is None else stamp
        msg.header.frame_id = self.get_parameter("laser_link_name").value
        msg.angle_min = -math.pi
        # n samples span n - 1 increments; angle_max = pi claimed n + 1.
        msg.angle_max = -math.pi + (n - 1) * ai
        msg.angle_increment = ai
        msg.scan_time = 1.0 / max(
            self.get_parameter("scan_rate").value, 0.1
        )
        msg.range_min = am
        msg.range_max = ax
        msg.ranges = ranges
        self._scan_pub.publish(msg)

    def _camera_setup(self):
        """Camera settings and publishers, or None when there is no camera."""
        link = self.get_parameter("camera_link_name").value
        camera_id = mujoco.mj_name2id(
            self._model, mujoco.mjtObj.mjOBJ_CAMERA, _CAMERA_NAME)
        if camera_id < 0:
            if self.get_parameter("camera_rate").value > 0:
                self.get_logger().info(
                    "Robot has no '%s' link; no RGB-D camera is published."
                    % link)
            return None
        camera = {
            "rate": float(self.get_parameter("camera_rate").value),
            "frame": self.get_parameter("camera_optical_frame").value,
            "width": int(self.get_parameter("camera_width").value),
            "height": int(self.get_parameter("camera_height").value),
            "horizontal_fov": float(
                self.get_parameter("camera_horizontal_fov").value),
            "near": float(self.get_parameter("camera_near").value),
            "far": float(self.get_parameter("camera_far").value),
            "renderer": None,
        }
        if self._workcell_camera is not None:
            from tf2_ros import StaticTransformBroadcaster

            if not self._aux_pickup:
                camera['frame'] = camera_model.WORKCELL_RGBD_FRAME
                link = camera['frame']
            position, orientation = self._workcell_camera[:3], self._workcell_camera[3:]
            optical = TransformStamped()
            optical.header.frame_id = 'world'
            optical.child_frame_id = camera_model.WORKCELL_RGBD_FRAME
            optical.transform.translation = Vector3(x=position[0], y=position[1], z=position[2])
            w, x, y, z = orientation
            optical.transform.rotation = Quaternion(w=w, x=x, y=y, z=z)
            self._workcell_camera_tf = StaticTransformBroadcaster(self)
            self._workcell_camera_tf.sendTransform(optical)
        # Clip planes are global in MuJoCo, as fractions of the model extent.
        extent = max(float(self._model.stat.extent), 1e-6)
        self._model.vis.map.znear = camera["near"] / extent
        self._model.vis.map.zfar = camera["far"] / extent
        def publishers(topics):
            return (self.create_publisher(Image, topics["rgb_topic"], 5),
                    self.create_publisher(Image, topics["depth_topic"], 5),
                    self.create_publisher(CameraInfo, topics["info_topic"], 5))

        camera["views"] = [(_CAMERA_NAME, camera["frame"], publishers(camera_model.OAKD))]
        if self._aux_pickup:
            camera["views"].append((_PICKUP_CAMERA_NAME, camera_model.WORKCELL_RGBD_FRAME,
                                    publishers(camera_model.PICKUP_RGBD)))
        self.get_logger().info(
            "RGB-D camera on '%s': %dx%d at %.1f Hz"
            % (link, camera["width"], camera["height"], camera["rate"]))
        return camera

    def _pub_camera(self, data=None, stamp=None):
        data = self._data if data is None else data
        camera = self._camera
        if camera["renderer"] is None:
            # Created on the thread that renders, which then owns the GL context.
            try:
                camera["renderer"] = mujoco.Renderer(
                    self._model, camera["height"], camera["width"])
                # Depth without multisampling: a multisampled depth image
                # is 3/8 px off the pixel centres (camera_render.py).
                from robot_lab_mujoco.camera_render import single_sample_renderer
                camera["depth_renderer"] = single_sample_renderer(
                    mujoco, self._model, camera["height"], camera["width"])
            except Exception as exc:
                self.get_logger().warn(
                    "RGB-D camera disabled: MuJoCo could not create an "
                    "OpenGL context (%s). On this host GLFW needs a display."
                    % exc)
                from robot_lab_mujoco.camera_render import close_renderers
                self._camera = None
                close_renderers(camera)
                return
        # Both views share the same immutable snapshot, stamp, optics and
        # rendering thread. The pickup view costs no render when unused.
        stamp = self._stamp() if stamp is None else stamp
        for name, frame, pubs in camera["views"]:
            if name == _PICKUP_CAMERA_NAME and not any(pub.get_subscription_count() for pub in pubs):
                continue
            rgb_pub, depth_pub, info_pub = pubs
            renderer = camera["renderer"]
            renderer.update_scene(data, camera=name)
            rgb_pub.publish(image_msg(stamp, frame, renderer.render(), "rgb8"))
            depth_renderer = camera["depth_renderer"]
            depth_renderer.enable_depth_rendering()
            depth_renderer.update_scene(data, camera=name)
            depth = depth_renderer.render().astype(np.float32)
            depth[depth >= camera["far"] * (1.0 - 1e-6)] = np.inf
            depth_pub.publish(image_msg(stamp, frame, depth, "32FC1"))
            info_pub.publish(camera_info_msg(
                stamp, frame, camera["width"], camera["height"], camera["horizontal_fov"]))

    def destroy_node(self):
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        worker = getattr(self, "_sensor_thread", None)
        if worker is not None and worker.is_alive():
            with self._sensor_cond:
                self._sensor_cond.notify()
            worker.join(timeout=2.0)
        # NOTE: We intentionally do NOT call self._viewer.close() because
        # mujoco.viewer.launch_passive() creates a viewer on a separate
        # thread with its own OpenGL context.  Calling .close() on it
        # after the ROS shutdown sequence has begun causes a segfault on
        # some platforms (notably Jetson / ARM).  Instead we let the
        # viewer be reaped when the process exits.
        self._viewer = None
        super().destroy_node()


def main(args=None):
    # Die with the launch that started this node, even if it never sends a
    # stop signal (see robot_lab_utils.process_lifetime).
    exit_with_parent()
    rclpy.init(args=args)
    node = MuJoCoSpawner()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # A stop from launch or the GUI, not a failure.  SIGINT used to be
        # reset to its default action here, which killed the process before
        # cleanup and made every stop report "process has died".
        pass
    finally:
        # A group SIGINT reaches this process directly and again when launch
        # forwards it. Do not interrupt the physics-thread join and leave native
        # MuJoCo work running while Python tears down the process.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        had_viewer = getattr(node, "_viewer", None) is not None
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
        if had_viewer:
            # The passive viewer's render thread still owns its OpenGL
            # context; Python's interpreter teardown then segfaults on the
            # Jetson (exit -11, "process has died" on every stop).  Cleanup
            # is complete here, so leave without that teardown.
            sys.stdout.flush()
            sys.stderr.flush()
            os._exit(0)
