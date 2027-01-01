#!/usr/bin/env python3
"""Isaac Sim runtime child process (Robot Lab).

Runs under the dedicated Isaac Sim Python (3.12) virtual environment —
NOT under the ROS 2 interpreter (rclpy is 3.10-only on Humble, while
isaacsim >= 5.0 requires 3.12).  The parent ROS 2 node
(:mod:`robot_lab_isaac.isaac_spawner`) spawns this script and exchanges
line-delimited JSON over stdin/stdout:

* stdin  — commands:  {"cmd_vel": [linear_x, angular_z]}, {"reset": true}
                      /  EOF stops
* FIFO   — events:    {"event": "ready", "dofs": [...], "root_body": ...}
                      {"event": "state", "t": ..., "pos": ..., ...}
                      {"event": "scan", "t": ..., "ranges": [...]}
                      {"event": "rgbd", "t": ..., "rgb": b64, "depth": b64}
                      {"event": "error", "message": "..."}

The child owns SimulationApp, the stage (map meshes), the robot
articulation and the physics loop.
"""
import base64
import json
import math
import os
import struct
import sys
import threading
import time

# Upper bound on SimulationApp.close() before the runtime exits hard.
_CLOSE_TIMEOUT_S = 5.0

# Damping of the wheel joints' velocity drive. A pure damping drive (zero
# stiffness) tracks a velocity target; the importer's default position
# stiffness instead holds the wheels at their initial angle.
_WHEEL_DRIVE_DAMPING = 1.0e4

# Rotor inertia added to driven wheel joints (kg*m^2).  Bumperbot's 53 g
# wheels have ~2e-5 kg*m^2 about the axle; under a velocity drive the PhysX
# articulation then swung the wheels between -24 and +31 rad/s for a 9 rad/s
# target.  0.005 is a small geared motor's reflected rotor inertia, the value
# the MuJoCo bridge uses for the same reason.
_WHEEL_ARMATURE = 0.005

# Hard joint velocity bound for tracked-vehicle flipper joints (deg/s, PhysX
# units): far above the servo's slew, so it only guards against blow-ups.
FLIPPER_MAX_VELOCITY_DEG_S = 1146.0     # 20 rad/s


class ParkedWheelHold:
    """Use wheel encoders to oppose creep through the existing velocity drives."""

    def __init__(self, names, dofs):
        self.indices = {name: dofs.index(name) for name in names}
        self.anchor = None

    def apply(self, robot, targets):
        rates = targets.get('velocity') or {}
        if any(rates.get(name) != 0. for name in self.indices):
            self.anchor = None
            return targets
        positions = robot.get_joint_positions()
        measured = {name: float(positions[i]) for name, i in self.indices.items()}
        if not all(map(math.isfinite, measured.values())):
            self.anchor = None
            return targets
        if self.anchor is None:
            speeds = robot.get_joint_velocities()
            if not all(abs(float(speeds[i])) < .05 for i in self.indices.values()):
                return targets
            self.anchor = measured
        # A wheel can wrap at +/-pi. Limit correction to 4 mm/s on TIAGo
        # and release both wheels together on the first commanded motion.
        commands = dict(rates)
        for name, angle in measured.items():
            error = math.remainder(self.anchor[name] - angle, math.tau)
            commands[name] = max(-.04, min(.04, 12. * error))
        return dict(targets, velocity=commands)


def _wheel_velocities(linear, angular, radius, separation):
    """Differential-drive (left, right) wheel angular velocities in rad/s.

    The spawner forwards /cmd_vel as ``[linear_x, angular_z]``.  Applying
    those two numbers directly as the left and right wheel velocities made a
    0.3 m/s forward command turn only the left wheel at 0.3 rad/s, so the
    robot did not drive.
    """
    radius = max(float(radius), 1e-6)
    half_track = float(separation) / 2.0
    return ((float(linear) - float(angular) * half_track) / radius,
            (float(linear) + float(angular) * half_track) / radius)


def _isaac_quat_from_yaw(yaw):
    """Scalar-first (w, x, y, z) quaternion for a yaw, as Isaac Sim expects.

    Isaac Sim's core API is scalar-first.  The runtime used to pass ROS order
    (x, y, z, w), which turns a yaw of 0 into (w=0, x=0, y=0, z=1): every
    robot spawned rotated 180 degrees and a forward command drove it
    backwards.
    """
    return (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))


def _spawn_quaternion(cfg):
    """Scalar-first spawn attitude: Rz(yaw) * Ry(pitch) * Rx(roll), as on MuJoCo."""
    pitch, roll = (float(cfg.get("spawn_" + key, 0.0)) for key in ("pitch", "roll"))
    quaternion = _isaac_quat_from_yaw(float(cfg.get("spawn_yaw", 0.0)))
    if pitch:
        quaternion = _multiply_wxyz(quaternion, (math.cos(pitch / 2.0), 0.0, math.sin(pitch / 2.0), 0.0))
    if roll:
        quaternion = _multiply_wxyz(quaternion, (math.cos(roll / 2.0), math.sin(roll / 2.0), 0.0, 0.0))
    return quaternion


def _perturbation_force(perturbation, now):
    """World-frame force of the configured pulse at sim time *now*, or None outside it."""
    force, start, duration = (float(perturbation.get(key, 0.0)) for key in ("force_n", "start_s", "duration_s"))
    if not (force > 0.0 and duration > 0.0 and start <= now < start + duration):
        return None
    axis = int(perturbation.get("axis", 1))
    return [force if index == axis else 0.0 for index in range(3)]


def _ros_quat_from_isaac(quaternion):
    """Isaac's scalar-first (w, x, y, z) as ROS (x, y, z, w).

    The state events carry ROS order, which is what the spawner publishes on
    /odom/ground_truth and /imu/out; copying Isaac's order straight through
    scrambled every published orientation.
    """
    w, x, y, z = (float(v) for v in list(quaternion)[:4])
    return [x, y, z, w]


# Scan origin for a robot without a laser link, relative to its root body:
# the same 0.12 m above the base the PyBullet and MuJoCo bridges use.
_DEFAULT_SCAN_OFFSET = [[0.0, 0.0, 0.12], [1.0, 0.0, 0.0, 0.0]]


def _multiply_wxyz(a, b):
    aw, ax, ay, az = (float(v) for v in a)
    bw, bx, by, bz = (float(v) for v in b)
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def _mounted_origin_and_yaw(base_position, base_quaternion, offset):
    """World origin and heading of a sensor rigidly mounted on the base.

    *base_quaternion* and the offset's quaternion are scalar-first; *offset*
    is ``[[x, y, z], [w, x, y, z]]`` in the base frame.  This interpreter has
    no robot_lab_utils, so the two-line frame composition lives here.
    """
    offset_position, offset_quaternion = offset
    w, x, y, z = (float(v) for v in base_quaternion)
    vx, vy, vz = (float(v) for v in offset_position)
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    rotated = (vx + w * tx + (y * tz - z * ty),
               vy + w * ty + (z * tx - x * tz),
               vz + w * tz + (x * ty - y * tx))
    origin = [float(b) + r for b, r in zip(base_position, rotated)]
    qw, qx, qy, qz = _multiply_wxyz(base_quaternion, offset_quaternion)
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return origin, yaw


def _scan_ranges(cast, origin, yaw, samples, range_min, range_max,
                 ignored_bodies):
    """One planar 360-degree scan; angles run from -pi in the sensor frame.

    *cast(origin, direction, distance, report)* is PhysX ``raycast_all``.
    The rays start inside the sensor link's own collider, so hits on the
    robot's bodies are ignored.  No return is ``inf``, as in the PyBullet and
    MuJoCo bridges.
    """
    samples = max(int(samples), 1)
    increment = 2.0 * math.pi / samples
    ranges = []
    for index in range(samples):
        angle = yaw - math.pi + index * increment
        nearest = [float("inf")]

        def report(hit, nearest=nearest):
            body=hit.get('rigidBody') if isinstance(hit,dict) else hit.rigid_body
            distance=float(hit.get('distance',math.inf)) if isinstance(hit,dict) else float(hit.distance)
            if body not in ignored_bodies and 0<=distance<nearest[0]:
                nearest[0] = distance
            return True

        cast(tuple(origin), (math.cos(angle), math.sin(angle), 0.0),
             float(range_max), report)
        distance = nearest[0]
        ranges.append(max(float(range_min), distance)
                      if distance < float(range_max) else float("inf"))
    return ranges


def _articulation_root_body(robot):
    """Name of the articulation's root rigid body, or '' when unknown.

    ``get_world_pose`` reports this body, which the importer may choose
    differently from the URDF root link (Bumperbot: ``base_link``, not
    ``base_footprint``).
    """
    for owner in (getattr(robot, "_articulation_view", None), robot):
        try:
            return str(list(owner.body_names)[0])
        except Exception:
            continue
    return ""


def _spawn_body_pose(cfg, root_body):
    """Translate the requested URDF-root pose to PhysX's root rigid body."""
    position = [float(cfg.get("spawn_" + axis, 0.0)) for axis in "xyz"]
    quaternion = _spawn_quaternion(cfg)
    offset = cfg.get("root_offsets", {}).get(root_body)
    if offset is not None:
        position, _ = _mounted_origin_and_yaw(position, quaternion, offset)
        quaternion = _multiply_wxyz(quaternion, offset[1])
    return position, quaternion


def _prepare_perturbation(cfg, robot, stage):
    """A function applying the configured force pulse to the root body before a step, or None."""
    perturbation = cfg.get("perturbation") or {}
    if robot is None or not (float(perturbation.get("force_n", 0.0)) > 0.0
                             and float(perturbation.get("duration_s", 0.0)) > 0.0):
        return None
    import carb
    import numpy as np
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, UsdPhysics, UsdUtils
    name = _articulation_root_body(robot)
    prims = [prim for prim in stage.Traverse()
             if prim.GetName() == name and prim.HasAPI(UsdPhysics.RigidBodyAPI)]
    if not prims:
        raise RuntimeError("No rigid body %r for the force pulse" % name)
    body = PhysicsSchemaTools.sdfPathToInt(prims[0].GetPath())
    stage_id = UsdUtils.StageCache.Get().GetId(stage).ToLongInt()
    simulation = get_physx_simulation_interface()
    view = robot._articulation_view
    coms, _ = view.get_body_coms(body_indices=np.array([view.get_body_index(name)]))
    com = [[float(v) for v in np.asarray(coms, dtype=float).reshape(-1, 3)[0]], (1.0, 0.0, 0.0, 0.0)]
    _emit({"event": "log", "msg": "Force pulse on %s: %s" % (name, json.dumps(perturbation))})

    def step(now):
        force = _perturbation_force(perturbation, now)
        if force is None:
            return
        position, quaternion = robot.get_world_pose()
        point, _ = _mounted_origin_and_yaw(position, quaternion, com)
        simulation.apply_force_at_pos(stage_id, body, carb.Float3(*force), carb.Float3(*point), "Force")

    return step


def _prepare_scan(cfg, dt, robot, stage):
    """Settings for the planar scan, or None when scanning is off.

    The spawner sends the laser link's offset from each link that carries it;
    the one used is for the link Isaac reports as the articulation's root
    body, which the importer may pick differently from the URDF root.
    """
    scan_cfg = cfg.get("scan") or {}
    rate = float(scan_cfg.get("rate", 0.0) or 0.0)
    if rate <= 0.0:
        return None
    import carb
    try:
        from omni.physics.core import get_physics_scene_query_interface as scene_query
        unified_queries=True
    except ImportError:
        from omni.physx import get_physx_scene_query_interface as scene_query
        unified_queries=False
    from pxr import UsdPhysics

    root_body = _articulation_root_body(robot)
    offsets = scan_cfg.get("offsets") or {}
    base = root_body if root_body in offsets else scan_cfg.get("urdf_root", "")
    offset = offsets.get(base) or _DEFAULT_SCAN_OFFSET
    # Scripted actors (/World/actors, kinematic) are obstacles, not robot
    # bodies; until 2026-12-06 they were skipped and the lidar never saw them.
    # Loose objects stay ignored, as before (a payload rides on the deck).
    ignored = {str(prim.GetPath()) for prim in stage.Traverse()
               if prim.HasAPI(UsdPhysics.RigidBodyAPI)
               and not str(prim.GetPath()).startswith(("/World/map/", "/World/actors/"))}
    query = scene_query()

    def cast(origin, direction, distance, report):
        def native_report(hit):
            from pxr import PhysicsSchemaTools
            return report(dict(rigidBody=str(PhysicsSchemaTools.intToSdfPath(hit.rigid_body)),
                collision=str(PhysicsSchemaTools.intToSdfPath(getattr(hit,'collision',getattr(hit,'collider',0)))),distance=float(hit.distance)))
        arguments=[carb.Float3(*origin),carb.Float3(*direction),float(distance),native_report if unified_queries else report]
        query.raycast_all(*arguments,*([True] if unified_queries else []))

    every = max(1, int(round(1.0 / (dt * rate))))
    _emit({"event": "log",
           "msg": "Scan: %d rays every %d steps from offset %s of '%s' "
                  "(root body '%s'); %d robot bodies ignored"
                  % (int(scan_cfg.get("samples", 360)), every, offset[0],
                     base or "default", root_body or "?", len(ignored))})
    return {"cast": cast, "offset": offset, "every": every,
            "samples": int(scan_cfg.get("samples", 360)),
            "range_min": float(scan_cfg.get("range_min", 0.12)),
            "range_max": float(scan_cfg.get("range_max", 12.0)),
            "ignored": ignored}


# Rotation from a camera link (x forward, z up) to a USD camera, which looks
# along its -z axis with +y up; the same as camera_model.LINK_TO_OPENGL_CAMERA.
_LINK_TO_USD_CAMERA = (0.5, 0.5, -0.5, -0.5)


def _camera_apertures(horizontal_fov, width, height, focal_length):
    """(horizontal, vertical) USD apertures giving *horizontal_fov*.

    Only the aperture/focal-length ratio sets the field of view; square
    pixels make the vertical aperture follow the image aspect.
    """
    horizontal = 2.0 * float(focal_length) * math.tan(float(horizontal_fov) / 2.0)
    return horizontal, horizontal * float(height) / float(width)


def _encode_rgbd(rgba, depth, width, height, far):
    """JSON-safe RGB-D frame, or None while the annotators have no image yet.

    Colour is RGB uint8 and depth float32 metres along the optical axis with
    ``inf`` for no return, both base64 of their raw bytes.
    """
    import numpy as np

    rgba = np.asarray(rgba)
    depth = np.asarray(depth, dtype=np.float32)
    if rgba.size != width * height * 4 or depth.size != width * height:
        return None
    rgb = np.ascontiguousarray(
        rgba.reshape(height, width, 4)[:, :, :3], dtype=np.uint8)
    depth = depth.reshape(height, width).copy()
    depth[~np.isfinite(depth) | (depth <= 0.0) | (depth >= float(far))] = np.inf
    return {"width": int(width), "height": int(height),
            "rgb": base64.b64encode(rgb.tobytes()).decode("ascii"),
            "depth": base64.b64encode(depth.astype("<f4").tobytes()).decode("ascii")}


def _camera_mount(camera_cfg, robot, stage):
    """Return a USD parent, translation and camera rotation in WXYZ order."""
    pose = camera_cfg.get('workcell_pose')
    if pose is not None:
        # ROS optical +Z forward / +Y down becomes USD -Z forward / +Y up.
        return stage.GetPseudoRoot(), pose[:3], _multiply_wxyz(pose[3:], (0., 1., 0., 0.))

    link = camera_cfg.get("link", "")
    root_body = _articulation_root_body(robot)
    parent, offset = None, [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]]
    root_prim = None
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if path.startswith("/World/Physics") or path.startswith("/World/map"):
            continue
        if prim.GetName() == link and parent is None:
            parent = prim
        if prim.GetName() == root_body and root_prim is None:
            root_prim = prim
    if parent is None:
        offsets = camera_cfg.get("offsets") or {}
        # Fixed camera frames may be fused into the moving head. Only rigid
        # ancestors are valid carriers; a zero-pose base offset freezes the
        # rendered camera while ROS TF correctly moves with the head.
        carriers = camera_cfg.get('rigid_carriers')
        if carriers is not None:
            available = {}
            for prim in stage.Traverse():
                path = str(prim.GetPath())
                if path.startswith('/World/Physics') or path.startswith('/World/map'):
                    continue
                if prim.GetName() in carriers:
                    available.setdefault(prim.GetName(), prim)
            for carrier in carriers:
                if carrier in available and carrier in offsets:
                    parent, offset = available[carrier], offsets[carrier]
                    break
        elif root_prim is not None and root_body in offsets:
            parent, offset = root_prim, offsets[root_body]
        if parent is None:
            _emit({"event": "log",
                   "msg": "Camera link '%s' not found; no RGB-D camera" % link})
            return None

    return parent, offset[0], _multiply_wxyz(offset[1], _LINK_TO_USD_CAMERA)


def _prepare_camera(cfg, dt, robot, stage, key="camera", prim_name="robot_lab_rgbd"):
    """USD camera plus replicator annotators, or None when there is no camera.

    The camera is parented to the camera link prim when the importer kept
    one, otherwise to the nearest retained rigid carrier. Legacy configs
    without carrier metadata retain their original root-body mount. *key*
    selects the main camera or the optional wrist camera.
    """
    camera_cfg = cfg.get(key) or {}
    rate = float(camera_cfg.get("rate", 0.0) or 0.0)
    if rate <= 0.0:
        return None
    from pxr import Gf, UsdGeom

    mount = _camera_mount(camera_cfg, robot, stage)
    if mount is None:
        return None
    parent, translation, rotation = mount
    width, height = int(camera_cfg["width"]), int(camera_cfg["height"])
    focal_length = 18.0
    horizontal, vertical = _camera_apertures(
        camera_cfg["horizontal_fov"], width, height, focal_length)
    camera = UsdGeom.Camera.Define(
        stage, parent.GetPath().AppendChild(prim_name))
    camera.CreateFocalLengthAttr(focal_length)
    camera.CreateHorizontalApertureAttr(horizontal)
    camera.CreateVerticalApertureAttr(vertical)
    camera.CreateClippingRangeAttr(Gf.Vec2f(float(camera_cfg["near"]),
                                            float(camera_cfg["far"])))
    xformable = UsdGeom.Xformable(camera.GetPrim())
    xformable.ClearXformOpOrder()
    xformable.AddTranslateOp().Set(Gf.Vec3d(*[float(v) for v in translation]))
    w, x, y, z = rotation
    xformable.AddOrientOp().Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))

    from isaacsim.core.utils.extensions import enable_extension
    enable_extension("omni.replicator.core")
    import omni.replicator.core as rep
    render_product = rep.create.render_product(
        str(camera.GetPath()), (width, height))
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    depth = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    rgb.attach([render_product])
    depth.attach([render_product])
    every = max(1, int(round(1.0 / (dt * rate))))
    _emit({"event": "log",
           "msg": "RGB-D camera %s: %dx%d every %d steps"
                  % (camera.GetPath(), width, height, every)})
    return {"rgb": rgb, "depth": depth, "every": every, "width": width,
            "height": height, "far": float(camera_cfg["far"]), "product": render_product}


def _set_camera_updates(camera, enabled):
    """Pause or resume a camera's render product; returns whether it renders."""
    try:
        camera["product"].hydra_texture.set_updates_enabled(bool(enabled))
    except Exception as exc:  # noqa: BLE001 - an older replicator keeps rendering
        _emit({"event": "log", "msg": "Camera render updates cannot be switched (%s); it keeps rendering" % exc})
        camera["switchable"] = False
        return True
    return bool(enabled)


def _author_passive_springs(stage, springs):
    """Preserve source spring forces with native USD drives, not pose writes."""
    from pxr import Usd, UsdPhysics
    found = set()
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        name = prim.GetName()
        if name not in springs or prim.IsInstanceProxy():
            continue
        spring = springs[name]
        linear = spring['type'] == 'prismatic'
        if not prim.IsA(UsdPhysics.PrismaticJoint if linear else UsdPhysics.RevoluteJoint):
            raise ValueError('Wrong passive spring joint type: '+name)
        drive = UsdPhysics.DriveAPI.Apply(prim, 'linear' if linear else 'angular')
        drive.CreateTypeAttr('force')
        # USD angular drives use degrees, including their gain denominators;
        # source URDF spring/damping gains use radians. Slides stay in SI.
        gain_units = 1.0 if linear else math.pi / 180.0
        drive.CreateStiffnessAttr(spring['stiffness'] * gain_units)
        drive.CreateDampingAttr(spring['damping'] * gain_units)
        drive.CreateTargetPositionAttr(spring['reference'] if linear else math.degrees(spring['reference']))
        drive.CreateTargetVelocityAttr(0.0)
        # URDF effort=0 disables an actuator, not the passive spring. USD's
        # unbounded maxForce allows the authored elastic/damping force.
        drive.CreateMaxForceAttr(float('inf'))
        found.add(name)
    if found != set(springs):
        raise ValueError('Imported passive spring joints missing: '+str(set(springs)-found))
    return sorted(found)


def _author_wheel_velocity_drives(stage, joint_names,
                                  damping=_WHEEL_DRIVE_DAMPING,
                                  armature=_WHEEL_ARMATURE):
    """Author zero-stiffness velocity drives on the named revolute joints.

    The joints also get rotor inertia (``physxJoint:armature``) when they
    carry none, which keeps a velocity drive on a light wheel stable.

    Isaac Sim 6's URDF importer places joints under ``<robot>/Physics``,
    beside the link hierarchy that holds the articulation root, so they are
    not descendants of the root prim; searching only under the root found
    none and the wheels kept their default drives.  The whole stage is
    searched instead.  Returns the prim paths that were driven.
    """
    from pxr import PhysxSchema, Usd, UsdPhysics

    names = {name for name in joint_names if name}
    driven = []
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if prim.GetName() not in names or prim.IsInstanceProxy():
            continue
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
        (drive.GetStiffnessAttr() or drive.CreateStiffnessAttr()).Set(0.0)
        (drive.GetDampingAttr() or drive.CreateDampingAttr()).Set(float(damping))
        joint = PhysxSchema.PhysxJointAPI.Apply(prim)
        current = joint.GetArmatureAttr().Get() if joint.GetArmatureAttr() else None
        if armature and not current:
            (joint.GetArmatureAttr() or joint.CreateArmatureAttr()).Set(
                float(armature))
        driven.append(str(prim.GetPath()))
    return sorted(driven)


def _author_source_wheel_losses(stage, specifications):
    """URDF torque friction and damping, not a dimensionless bearing factor.

    The importer maps URDF friction to legacy jointFriction (dimensionless).
    Native axis static/dynamic friction efforts carry Nm; angular viscous
    units are Nm/(degree/s), so convert the original Nm/(radian/s) damping.
    Motor limits stay untouched. Only explicitly opted-in wheel joints use it.
    """
    from pxr import Usd, UsdPhysics
    found = {}
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        name = prim.GetName()
        if name not in specifications or prim.IsInstanceProxy():
            continue
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            raise ValueError('Source wheel loss joint is not revolute: '+name)
        spec = specifications[name]
        if (any(not math.isfinite(float(v)) or float(v) < 0 for v in spec.values())
                or float(spec['max_velocity']) <= 0):
            raise ValueError('Invalid source wheel loss envelope: '+name)
        old = prim.GetAttribute('physxJoint:jointFriction')
        if old:
            old.Set(0.)
        armature = prim.GetAttribute('physxJoint:armature')
        armature = armature.Get() if armature else 0.
        prim.ApplyAPI('PhysxJointAxisAPI', 'angular')
        attrs = dict(staticFrictionEffort=float(spec['friction']),
                     dynamicFrictionEffort=float(spec['friction']),
                     viscousFrictionCoefficient=math.radians(float(spec['damping'])),
                     maxJointVelocity=math.degrees(float(spec['max_velocity'])))
        if armature is not None:
            attrs['armature'] = float(armature)
        for key, value in attrs.items():
            if not prim.GetAttribute('physxJointAxis:angular:'+key).Set(value):
                raise ValueError('Native axis friction schema unavailable: '+name)
        found[name] = attrs
    if set(specifications)-set(found):
        raise ValueError('Missing original wheel loss joint')
    return found


def _author_passive_caster_drives(stage, specifications):
    """No centering motors: only source bearing damping at zero velocity."""
    from pxr import Usd, UsdPhysics
    found = set()
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        name = prim.GetName()
        if name not in specifications or prim.IsInstanceProxy() or not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        spec = specifications[name]
        drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
        (drive.GetTypeAttr() or drive.CreateTypeAttr()).Set('force')
        (drive.GetStiffnessAttr() or drive.CreateStiffnessAttr()).Set(0.)
        (drive.GetDampingAttr() or drive.CreateDampingAttr()).Set(float(spec['damping'])*math.pi/180.)
        (drive.GetMaxForceAttr() or drive.CreateMaxForceAttr()).Set(float(spec['effort']))
        (drive.GetTargetVelocityAttr() or drive.CreateTargetVelocityAttr()).Set(0.)
        (drive.GetTargetPositionAttr() or drive.CreateTargetPositionAttr()).Set(0.)
        found.add(name)
    if found != set(specifications):
        raise ValueError('Passive caster joints missing: '+str(sorted(set(specifications)-found)))
    return sorted(found)


def _relax_roller_drives(stage, damping_per_rad=1e-5):
    """Free the passive mecanum/omni rollers from the importer's default drives.

    Isaac Sim's URDF importer gives every revolute joint a drive
    (``joint_drive_type``).  A passive roller must spin freely, so its drive
    stiffness goes to zero and its damping to the URDF's bearing damping
    (1e-5 N*m*s/rad); with the default drive the rollers resisted, and the
    mecanum car strafed at 0.142 of 0.3 m/s in Isaac against 0.25-0.28
    elsewhere (2026-10-12).

    USD angular drive damping is per degree.  The first version set 1e-4
    per degree (0.0057 N*m*s/rad): a 6 mm roller spinning at the ~33 rad/s
    a 0.3 m/s strafe needs then resists with about 30 N at its rim, more
    than the wheel's grip, and the strafe stayed at 0.119 m/s (2026-10-13).
    Returns the prim paths relaxed.
    """
    from pxr import Usd, UsdPhysics

    relaxed = []
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if prim.IsInstanceProxy() or 'roller' not in prim.GetName().lower():
            continue
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
        (drive.GetStiffnessAttr() or drive.CreateStiffnessAttr()).Set(0.0)
        (drive.GetDampingAttr() or drive.CreateDampingAttr()).Set(
            float(damping_per_rad) * math.pi / 180.0)
        relaxed.append(str(prim.GetPath()))
    return sorted(relaxed)


def _roller_capsules(stage):
    """Replace each roller's convex collision mesh by an analytic capsule.

    PhysX rolls a convex hull facet by facet: the 12-sided 6 mm roller
    rests on a flat patch and has to be tipped over each edge.  With the
    drives free, the bearing damping corrected, 32/8 solver iterations and a
    2 mm contact offset, the contact rollers still turned at about half the
    rate a strafe needs (2026-10-13).  A capsule rolls smoothly.  It is
    sized from the mesh's bounds in the roller frame (long axis, largest
    other half-extent as radius); the mesh's collision is disabled, its
    visual stays.  Returns the number of rollers converted.
    """
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(),
                              [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide,
                               UsdGeom.Tokens.proxy, UsdGeom.Tokens.render])
    links = [prim for prim in stage.Traverse()
             if 'roller' in prim.GetName().lower() and prim.HasAPI(UsdPhysics.RigidBodyAPI)]
    converted = 0
    for link in links:
        meshes = [prim for prim in Usd.PrimRange(link)
                  if prim != link and prim.HasAPI(UsdPhysics.CollisionAPI)
                  and not prim.IsA(UsdGeom.Capsule)]
        if not meshes:
            continue
        bounds = Gf.Range3d()
        for mesh in meshes:
            bounds.UnionWith(cache.ComputeRelativeBound(mesh, link).ComputeAlignedRange())
            UsdPhysics.CollisionAPI(mesh).CreateCollisionEnabledAttr(False)
        size, center = bounds.GetSize(), bounds.GetMidpoint()
        axis = max(range(3), key=lambda i: size[i])
        radius = max(size[i] for i in range(3) if i != axis) / 2.0
        capsule = UsdGeom.Capsule.Define(stage, link.GetPath().AppendChild('roller_capsule'))
        capsule.CreateAxisAttr('XYZ'[axis])
        capsule.CreateRadiusAttr(float(radius))
        capsule.CreateHeightAttr(float(max(0.0, size[axis] - 2.0 * radius)))
        capsule.AddTranslateOp().Set(Gf.Vec3d(center))
        capsule.CreatePurposeAttr(UsdGeom.Tokens.guide)
        UsdPhysics.CollisionAPI.Apply(capsule.GetPrim())
        converted += 1
    return converted


def _tune_roller_contacts(stage, root_prim, contact_offset=0.002, position_iterations=32,
                          velocity_iterations=8, capsules=True):
    """Solver and contact settings for an articulation with passive rollers.

    The mecanum car's 60 rollers have a 6 mm radius.  With the drives freed
    and bearing damping, its hubs turned at the ideal rate in a strafe but
    the rollers touching the floor at only 41-57% of theirs (MuJoCo 95-97%),
    so the car strafed at about half speed (2026-10-13).  No solver
    iteration counts were set on this ~65-link articulation, and the
    default contact offset is large next to such a roller.  32/8 iterations
    alone moved the strafe from 0.154 to 0.167 m/s.  Returns
    (roller collision prims tuned, iteration counts set).
    """
    from pxr import PhysxSchema, Usd, UsdPhysics

    # The importer makes collision meshes instanceable; instance proxies
    # cannot be edited (the first version tuned 0 prims), so the roller
    # instances are made local first.
    # Collect first: de-instancing expires the proxies under each instance.
    instances = [prim.GetPath() for prim in stage.Traverse()
                 if prim.IsInstance() and 'roller' in str(prim.GetPath()).lower()]
    for path in instances:
        stage.GetPrimAtPath(path).SetInstanceable(False)
    if capsules:
        _roller_capsules(stage)
    tuned = 0
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if prim.IsInstanceProxy() or 'roller' not in str(prim.GetPath()).lower():
            continue
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        collision = PhysxSchema.PhysxCollisionAPI.Apply(prim)
        (collision.GetContactOffsetAttr() or collision.CreateContactOffsetAttr()).Set(float(contact_offset))
        (collision.GetRestOffsetAttr() or collision.CreateRestOffsetAttr()).Set(0.0)
        tuned += 1
    return tuned, _set_solver_iterations(root_prim, position_iterations, velocity_iterations)


def _set_solver_iterations(root_prim, position_iterations, velocity_iterations):
    """Set PhysX solver precision on the prim carrying the articulation root."""
    from pxr import PhysxSchema, Usd, UsdPhysics

    articulated = next((p for p in Usd.PrimRange(root_prim) if p.HasAPI(UsdPhysics.ArticulationRootAPI)),
                       root_prim)
    articulation = PhysxSchema.PhysxArticulationAPI.Apply(articulated)
    (articulation.GetSolverPositionIterationCountAttr()
     or articulation.CreateSolverPositionIterationCountAttr()).Set(int(position_iterations))
    (articulation.GetSolverVelocityIterationCountAttr()
     or articulation.CreateSolverVelocityIterationCountAttr()).Set(int(velocity_iterations))
    return int(position_iterations), int(velocity_iterations)


def _author_steer_position_drives(stage, joint_names, stiffness=5.0,
                                  damping=0.1, max_force=10.0,
                                  armature=0.01):
    """Position drives on a car's steering joints.

    USD angular drive gains are per degree: 5 N*m/deg is ~290 N*m/rad, a
    stiff servo; PhysX drives are implicit, so it stays stable on the light
    knuckle.  Returns the prim paths that were driven.
    """
    from pxr import PhysxSchema, Usd, UsdPhysics

    names = {name for name in joint_names if name}
    driven = []
    if not names:
        return driven
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if prim.GetName() not in names or prim.IsInstanceProxy():
            continue
        if not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
        (drive.GetStiffnessAttr() or drive.CreateStiffnessAttr()).Set(float(stiffness))
        (drive.GetDampingAttr() or drive.CreateDampingAttr()).Set(float(damping))
        (drive.GetMaxForceAttr() or drive.CreateMaxForceAttr()).Set(float(max_force))
        joint = PhysxSchema.PhysxJointAPI.Apply(prim)
        (joint.GetArmatureAttr() or joint.CreateArmatureAttr()).Set(float(armature))
        driven.append(str(prim.GetPath()))
    return sorted(driven)


def _author_joint_pd_drives(stage, joint_pd, armature=0.0, explicit=False):
    """PhysX drives with a learned policy's own PD law on its joints.

    ``joint_pd`` is the bridge config the MuJoCo spawner also takes
    (robot_lab_adapter.legged_policy.mujoco_pd_config): per joint a mode,
    kp, kd and torque limit in training order.  A PhysX drive applies
    ``stiffness (q* - q) + damping (dq* - dq)`` implicitly at every physics
    step, capped at maxForce - the law the policy was trained with:

    * position joints (legs): stiffness kp, damping kd, target = default pose;
    * velocity joints (wheels): stiffness 0, damping kd, target velocity 0.

    USD angular gains are per degree, so radian gains are scaled by pi/180.
    ``armature`` adds rotor inertia to joints that have none, as the MuJoCo
    bridge does (``pd_joint_armature``).  ``explicit`` leaves the position
    joints' drives without gains: the runtime applies the PD torque itself
    (``dc_motor_effort``).
    Returns the driven joint names; a configured joint missing from the
    stage is an error rather than a robot that silently collapses.
    """
    from pxr import PhysxSchema, Usd, UsdPhysics

    config = {name: index for index, name in enumerate(joint_pd['joints'])}
    driven = set()
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        name = prim.GetName()
        if name not in config or prim.IsInstanceProxy() or not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        i = config[name]
        position = joint_pd['mode'][i] == 'position'
        drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
        (drive.GetTypeAttr() or drive.CreateTypeAttr()).Set('force')
        per_degree = math.pi / 180.0
        (drive.GetStiffnessAttr() or drive.CreateStiffnessAttr()).Set(
            float(joint_pd['kp'][i]) * per_degree if position and not explicit else 0.0)
        (drive.GetDampingAttr() or drive.CreateDampingAttr()).Set(
            0.0 if position and explicit else float(joint_pd['kd'][i]) * per_degree)
        (drive.GetMaxForceAttr() or drive.CreateMaxForceAttr()).Set(float(joint_pd['torque_limit'][i]))
        (drive.GetTargetPositionAttr() or drive.CreateTargetPositionAttr()).Set(
            math.degrees(float(joint_pd['default'][i])) if position else 0.0)
        (drive.GetTargetVelocityAttr() or drive.CreateTargetVelocityAttr()).Set(0.0)
        joint_api = PhysxSchema.PhysxJointAPI.Apply(prim)
        if armature > 0 and not (joint_api.GetArmatureAttr() and joint_api.GetArmatureAttr().Get()):
            (joint_api.GetArmatureAttr() or joint_api.CreateArmatureAttr()).Set(float(armature))
        driven.add(name)
    missing = set(config) - driven
    if missing:
        raise ValueError('Policy PD joints missing from the imported robot: %s' % sorted(missing))
    return sorted(driven)


def dc_motor_effort(kp, kd, limit, velocity_limit, target, position, velocity):
    """Explicit PD torque through a DC motor's torque-speed limits.

    Isaac Lab's DCMotorCfg, which the robot_lab policies train with: the
    torque available in the direction of motion falls linearly from
    ``limit`` at rest to zero at ``velocity_limit``.  PhysX drives apply
    the same PD law implicitly with a constant ``maxForce``, which leaves a
    fast-moving leg stronger than in training.
    """
    tau = kp * (target - position) - kd * velocity
    ratio = velocity / velocity_limit if velocity_limit > 0 else 0.0
    high = min(limit, limit * (1.0 - ratio))
    low = max(-limit, limit * (-1.0 - ratio))
    return min(max(tau, low), high)


def _dc_motor_joints(stage, joint_pd, dof_names):
    """(name, dof index, kp, kd, limit, velocity limit rad/s, default) for the
    policy's position joints; the velocity limit is the imported joint's
    maxJointVelocity (the URDF <limit velocity>)."""
    from pxr import PhysxSchema, Usd, UsdPhysics
    limits = {}
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if prim.IsA(UsdPhysics.RevoluteJoint) and not prim.IsInstanceProxy():
            attr = PhysxSchema.PhysxJointAPI(prim).GetMaxJointVelocityAttr()
            value = attr.Get() if attr else None
            if value:
                limits[prim.GetName()] = math.radians(float(value))
    joints = []
    for i, name in enumerate(joint_pd['joints']):
        if joint_pd['mode'][i] != 'position' or name not in dof_names:
            continue
        joints.append((name, dof_names.index(name), float(joint_pd['kp'][i]), float(joint_pd['kd'][i]),
                       float(joint_pd['torque_limit'][i]), limits.get(name, 0.0), float(joint_pd['default'][i])))
    return joints


def joint_pd_targets(joint_pd, values=None):
    """Runtime ``joint_targets`` message for PD values (defaults when None)."""
    values = joint_pd['default'] if values is None else values
    targets = {'position': {}, 'velocity': {}}
    for name, mode, value in zip(joint_pd['joints'], joint_pd['mode'], values):
        targets[mode][name] = float(value)
    return targets


def _place_articulation_spawn(robot, dof_names, spawn_positions):
    """Start (and reset) articulation joints whose range excludes 0 at their contract home, as PyBullet does.

    The importer starts every joint at 0; a measured sample outside the source range faults the contract
    (the Allegro thumb rotation, 0.263-1.396 rad, 2026-12-10).
    """
    import numpy as np
    from isaacsim.core.utils.types import ArticulationAction
    if not spawn_positions:
        return
    positions = np.array([float(v) for v in robot.get_joint_positions()])
    for name, value in spawn_positions.items():
        if name in dof_names:
            positions[dof_names.index(name)] = float(value)
    robot.set_joint_positions(positions)
    robot.set_joint_velocities(np.zeros_like(positions))
    robot.apply_action(ArticulationAction(joint_positions=positions))


def _place_joint_pd_defaults(robot, dof_names, joint_pd):
    """Start (and reset) the robot in the policy's default pose."""
    import numpy as np
    from isaacsim.core.utils.types import ArticulationAction
    positions = np.array([float(v) for v in robot.get_joint_positions()])
    for name, mode, value in zip(joint_pd['joints'], joint_pd['mode'], joint_pd['default']):
        if mode == 'position':
            positions[dof_names.index(name)] = float(value)
    robot.set_joint_positions(positions)
    robot.set_joint_velocities(np.zeros_like(positions))
    try:
        robot.set_joints_default_state(positions=positions)
    except Exception:
        pass
    robot.apply_action(ArticulationAction(joint_positions=positions))


def _load_stl(path):
    """Return (vertices, triangles) for a binary or ASCII STL file."""
    with open(path, "rb") as fh:
        data = fh.read()
    if len(data) > 84:
        n_tri = struct.unpack_from("<I", data, 80)[0]
        if 84 + n_tri * 50 == len(data):
            verts = []
            off = 84
            for _ in range(n_tri):
                vals = struct.unpack_from("<12fH", data, off)
                verts.extend((vals[3:6], vals[6:9], vals[9:12]))
                off += 50
            tris = [(i, i + 1, i + 2) for i in range(0, len(verts), 3)]
            return [tuple(v) for v in verts], tris
    verts, tris, cur = [], [], []
    for line in data.decode("utf-8", "ignore").splitlines():
        line = line.strip()
        if line.startswith("vertex"):
            cur.append(tuple(float(v) for v in line.split()[1:4]))
            if len(cur) == 3:
                base = len(verts)
                verts.extend(cur)
                tris.append((base, base + 1, base + 2))
                cur = []
    return verts, tris


def _author_articulation_drives(stage, joints, armature=None):
    """Optional bounded linear/angular drives; preserve passive caster joints.

    ``armature`` ({joint: kg m^2, or kg on a slide}, isaac_joint_armature) adds declared rotor inertia: without it PhysX left the
    Shadow Hand's 17 g middle links 0.25 rad under their Home targets at 32 solver iterations (2026-12-21)."""
    from pxr import PhysxSchema, Usd, UsdPhysics
    armature = armature or {}
    found = set()
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        name = prim.GetName()
        if name not in joints or prim.IsInstanceProxy():
            continue
        spec = joints[name]
        linear = spec['type'] == 'prismatic'
        if not prim.IsA(UsdPhysics.PrismaticJoint if linear else UsdPhysics.RevoluteJoint):
            raise ValueError('Imported articulation joint has wrong native type: '+name)
        scale = 1. if linear else math.pi/180.
        drive = UsdPhysics.DriveAPI.Apply(prim, 'linear' if linear else 'angular')
        position = spec['mode'] == 'position'
        (drive.GetTypeAttr() or drive.CreateTypeAttr()).Set('force')
        (drive.GetStiffnessAttr() or drive.CreateStiffnessAttr()).Set(spec['kp']*scale if position else 0.)
        (drive.GetDampingAttr() or drive.CreateDampingAttr()).Set(spec['kd']*scale)
        (drive.GetMaxForceAttr() or drive.CreateMaxForceAttr()).Set(spec['effort'])
        (drive.GetTargetPositionAttr() or drive.CreateTargetPositionAttr()).Set(0.)
        (drive.GetTargetVelocityAttr() or drive.CreateTargetVelocityAttr()).Set(0.)
        if name in armature:
            PhysxSchema.PhysxJointAPI.Apply(prim).CreateArmatureAttr().Set(float(armature[name]))
        found.add(name)
    if set(joints)-found:
        raise ValueError('Imported articulation joints missing: '+str(sorted(set(joints)-found)))
    return found


def _measured_articulation_hold(robot, dof_names, joints):
    positions = dict(zip(dof_names, [float(value) for value in robot.get_joint_positions()]))
    return {kind: {name: positions[name] if kind == 'position' else 0.
                  for name,spec in joints.items() if spec['mode'] == kind}
            for kind in ('position','velocity')}


def _author_symmetric_grip(stage, names, dt):
    """Equalize opposed slide coordinates while keeping both bounded drives."""
    from pxr import PhysxSchema, Usd, UsdPhysics

    pair = [prim for prim in stage.Traverse(Usd.TraverseInstanceProxies())
            if prim.GetName() in names and prim.IsA(UsdPhysics.PrismaticJoint) and not prim.IsInstanceProxy()]
    if len(pair) != 2 or {prim.GetName() for prim in pair} != set(names):
        raise ValueError('Expected two unique imported prismatic fingers: '+str(names))
    by_name = {prim.GetName(): prim for prim in pair}
    leader, follower = (UsdPhysics.PrismaticJoint(by_name[name]) for name in names)
    if not leader.GetBody0Rel().GetTargets() or leader.GetBody0Rel().GetTargets() != follower.GetBody0Rel().GetTargets():
        raise ValueError('Symmetric fingers must attach to the same hand body')

    # PhysX uses rotX for single-DOF joint schemas, including sliders. The
    # constraint equation is follower + gearing * leader + offset = 0.
    axis = UsdPhysics.Tokens.rotX
    mimic = PhysxSchema.PhysxMimicJointAPI.Apply(follower.GetPrim(), axis)
    if not mimic:
        raise RuntimeError('Could not apply the PhysX finger mimic schema')
    mimic.CreateReferenceJointRel().SetTargets([leader.GetPath()])
    mimic.CreateReferenceJointAxisAttr(axis)
    mimic.CreateGearingAttr(-1.)
    mimic.CreateOffsetAttr(0.)
    # Keep contact compliance at the initial dt*frequency ≈ 1 setting from
    # NVIDIA's articulation guide. Source motors still supply the squeeze.
    mimic.CreateNaturalFrequencyAttr(1./dt)
    mimic.CreateDampingRatioAttr(1.)
    return str(follower.GetPath())


def _author_passive_rotary_couplings(stage, couplings, dt, keep_drive=False):
    """Author bounded revolute followers on the same PhysX articulation.

    ``keep_drive`` adds the mimic to a follower that keeps its own servo
    (``isaac_mechanical_mimic``): alone, the mimic on a 6e-5 kg m^2 Stretch
    finger yielded 0.25 rad to the squeeze; alone, two equal servos pinned
    the block off-centre wherever the faster finger met it (2026-12-19)."""
    from pxr import PhysxSchema, Usd, UsdPhysics

    names = set(couplings) | {c['joint'] for c in couplings.values()}
    joints = {}
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        name = prim.GetName()
        if name not in names or prim.IsInstanceProxy() or not prim.IsA(UsdPhysics.RevoluteJoint):
            continue
        if name in joints:
            raise ValueError('Ambiguous rotary coupling joint: '+name)
        joints[name] = UsdPhysics.RevoluteJoint(prim)
    if joints.keys() != names:
        raise ValueError('Missing rotary coupling joints: '+str(sorted(names - joints.keys())))
    for name, coupling in couplings.items():
        follower, leader = joints[name], joints[coupling['joint']]
        axis = 'rot' + follower.GetAxisAttr().Get()
        source_axis = 'rot' + leader.GetAxisAttr().Get()
        if any(not math.isfinite(joint.GetLowerLimitAttr().Get()) or not math.isfinite(joint.GetUpperLimitAttr().Get())
               for joint in (follower, leader)):
            raise ValueError('PhysX rotary coupling requires finite joint limits: '+name)
        if not keep_drive:
            drive = UsdPhysics.DriveAPI.Apply(follower.GetPrim(), 'angular')
            drive.CreateStiffnessAttr().Set(0.)
            drive.CreateDampingAttr().Set(0.)
            drive.CreateMaxForceAttr().Set(0.)
        mimic = PhysxSchema.PhysxMimicJointAPI.Apply(follower.GetPrim(), axis)
        if not mimic:
            raise RuntimeError('Could not apply the PhysX rotary mimic schema to '+name)
        mimic.CreateReferenceJointRel().SetTargets([leader.GetPath()])
        mimic.CreateReferenceJointAxisAttr().Set(source_axis)
        mimic.CreateGearingAttr().Set(-float(coupling['multiplier']))
        offset = math.degrees(-float(coupling['offset']))
        mimic.CreateOffsetAttr().Set(offset)
        mimic.CreateNaturalFrequencyAttr().Set(1. / dt)
        mimic.CreateDampingRatioAttr().Set(1.)
    return sorted(couplings)


def _apply_articulation_effort_budget(robot, dof_names, joints, efforts, native_gravity=False):
    """Cap native drive + feedforward together on configured position joints.

    This SDK process has no ROS utility package. Keep the small numerical
    allocation identical to urdf_articulation.effort_budget (source-tested).
    The controller API updates live PhysX max forces without a USD traversal.
    """
    import numpy as np
    names = [name for name, spec in joints.items() if spec['mode'] == 'position']
    if not names:
        return
    indices = np.array([dof_names.index(name) for name in names])
    if native_gravity:
        # PhysX computes actual-pose generalized compensation for the complete
        # floating articulation. The older ROS-side fixed-slide load cannot
        # support a horizontal seven-axis arm. Replace, never add twice.
        # Isaac 6.0.1's deprecated wrapper indexes the first num_dof columns,
        # but PhysX floating-base tensors prepend six root-wrench columns.
        # Read the complete documented tensor and select JOINT columns only.
        # https://nvidia-omniverse.github.io/PhysX/physx/latest/_api_build/classPxArticulationReducedCoordinate.html
        values = np.asarray(robot._articulation_view._physics_view.get_gravity_compensation_forces(), dtype=float)
        if values.shape == (1, len(dof_names)+6):
            offset = 6
        elif values.shape == (1, len(dof_names)):
            offset = 0
        else:
            raise ValueError('Invalid native articulation gravity feedback')
        if not np.all(np.isfinite(values)):
            raise ValueError('Invalid native articulation gravity feedback')
        efforts = dict(zip(names, values[0, indices+offset].tolist()))
    feedforward, limits = [], []
    for name in names:
        limit, value = float(joints[name]['effort']), float(efforts.get(name, 0.))
        if not math.isfinite(value) or not math.isfinite(limit) or limit <= 0:
            raise ValueError('Articulation force budget must be finite with a positive limit')
        value = max(-limit, min(limit, value))
        feedforward.append(value)
        limits.append(max(0., limit-abs(value)))
    robot.get_articulation_controller().set_max_efforts(np.array(limits), joint_indices=indices)
    robot.set_joint_efforts(np.array(feedforward), joint_indices=indices)


class _StdinReader(threading.Thread):
    """Reads JSON commands from stdin; sets stop on EOF."""

    daemon = True

    def __init__(self):
        super().__init__()
        self.cmd = [0.0, 0.0]
        self.joint_targets = None  # {"velocity": {joint: rad/s}, "position": {joint: rad}}
        self.track_twist = (0.0, 0.0)  # tracked vehicle: belt (linear, angular) about the track base
        self.flipper_targets = {}      # tracked vehicle: flipper joint -> target angle (rad)
        self.amphibious_cmd = []       # amphibious rover: commands not yet handed to its drive
        self.targets_received_at = -float('inf')
        self.stop = False
        self.reset_requested = False
        self.enabled = False
        self.terrain_enabled = False
        self.operator_id = ''
        self.camera_demand = True
        self.wrist_camera_demand = False

    def run(self):
        try:
            for line in sys.stdin:
                line = line.strip()
                if not line:
                    continue
                try:
                    msg = json.loads(line)
                except ValueError:
                    continue
                if not isinstance(msg, dict):
                    continue
                if isinstance(msg.get('camera_demand'), bool):
                    self.camera_demand = msg['camera_demand']
                if isinstance(msg.get('wrist_camera_demand'), bool):
                    self.wrist_camera_demand = msg['wrist_camera_demand']
                if isinstance(msg.get("amphibious_cmd"), dict):
                    if msg["amphibious_cmd"]:
                        self.amphibious_cmd.append(msg["amphibious_cmd"])
                elif "track_twist" in msg:
                    self.track_twist = tuple(float(v) for v in list(msg["track_twist"])[:2])
                    if isinstance(msg.get("flipper_targets"), dict):
                        self.flipper_targets = dict(msg["flipper_targets"])
                elif "cmd_vel" in msg:
                    self.cmd = list(msg["cmd_vel"])[:2]
                elif "joint_targets" in msg:
                    self.joint_targets = msg["joint_targets"]
                    self.targets_received_at = time.monotonic()
                elif msg.get("reset"):
                    # Sent by the spawner's /robot_lab/reset service, which
                    # used to report success while this reader ignored it.
                    self.reset_requested = True
                    self.enabled = False
                    self.terrain_enabled = False
                elif msg.get("cmd") == "shutdown":
                    self.stop = True
                    return
                elif msg.get("op") == "terrain":
                    # Terrain mode is a bounded low-relief walk; the terrain
                    # observation and support_fraction gates come from the
                    # Isaac observation pipeline, not from the runtime itself.
                    self.terrain_enabled = bool(msg.get("enabled", True))
                    self.operator_id = msg.get("operator_id", "")
                    if not self.terrain_enabled:
                        self.enabled = False
                elif msg.get("op") == "arm":
                    self.enabled = True
                    self.terrain_enabled = bool(msg.get("terrain_enabled", self.terrain_enabled))
                    self.operator_id = msg.get("operator_id", "")
                elif isinstance(msg.get("op"), str) and not msg["op"]:
                    # Ignore empty/no-op commands.
                    continue
        except Exception:
            pass
        self.stop = True


_EVT_FIFO = os.environ.get("ISAAC_EVENT_FIFO", "")
_EVT_FILE = None
_EVT_OPENED = threading.Event()


def _open_evt():
    global _EVT_FILE
    if _EVT_FIFO:
        try:
            _EVT_FILE = open(_EVT_FIFO, "w", buffering=1)
            _EVT_OPENED.set()
            return
        except Exception:
            pass
    _EVT_FILE = None
    _EVT_OPENED.set()


def _emit(obj):
    line = json.dumps(obj)
    # Ensure the FIFO open has been attempted (non-blocking check)
    if not _EVT_OPENED.is_set() and _EVT_FIFO:
        threading.Thread(target=_open_evt, daemon=True).start()
        _EVT_OPENED.set()  # Mark as attempted to avoid re-spawning
    try:
        if _EVT_FILE is not None:
            _EVT_FILE.write(line + "\n")
            _EVT_FILE.flush()
            return
    except Exception:
        pass
    # Also write to stderr as fallback (Kit may not hijack stderr)
    try:
        sys.stderr.write(line + "\n")
        sys.stderr.flush()
    except Exception:
        pass


def _add_sdf_meshes(stage, world_path):
    """Create static mesh prims from the SDF world file."""
    import re
    import xml.etree.ElementTree as ET
    from ament_index_python.packages import get_package_share_directory
    from pxr import Gf, UsdGeom, UsdPhysics

    _emit({"event": "log", "msg": "Loading SDF world: %s" % world_path})
    tree = ET.parse(world_path)
    count = 0
    for mesh_el in tree.getroot().iter():
        if mesh_el.tag.rsplit("}", 1)[-1] != "mesh":
            continue
        uri_el = scale_el = None
        for child in mesh_el:
            tag = child.tag.rsplit("}", 1)[-1]
            if tag == "uri":
                uri_el = child
            elif tag == "scale":
                scale_el = child
        if uri_el is None:
            continue
        uri = (uri_el.text or "").strip()
        _emit({"event": "log", "msg": "Found mesh URI: %s" % uri})
        if not uri.startswith("package://"):
            continue
        pkg, _, rel = uri[len("package://"):].partition("/")
        try:
            abs_path = os.path.join(get_package_share_directory(pkg), rel)
        except Exception as e:
            _emit({"event": "log", "msg": "Package not found: %s (%s)" % (pkg, e)})
            continue
        if not os.path.isfile(abs_path):
            _emit({"event": "log", "msg": "Mesh file not found: %s" % abs_path})
            continue
        scale = [1.0, 1.0, 1.0]
        if scale_el is not None and scale_el.text:
            try:
                scale = [float(v) for v in scale_el.text.split()]
            except (ValueError, TypeError):
                pass
        _emit({"event": "log", "msg": "Loading STL: %s" % abs_path})
        verts, tris = _load_stl(abs_path)
        if not verts:
            _emit({"event": "log", "msg": "STL load returned no vertices: %s" % abs_path})
            continue
        name = re.sub(r"[^A-Za-z0-9_]", "_", rel)
        mesh = UsdGeom.Mesh.Define(stage, "/World/map_%s" % name)
        mesh.CreatePointsAttr([Gf.Vec3f(*v) for v in verts])
        mesh.CreateFaceVertexCountsAttr([3] * len(tris))
        mesh.CreateFaceVertexIndicesAttr([i for t in tris for i in t])
        UsdGeom.XformCommonAPI(mesh.GetPrim()).SetScale(Gf.Vec3f(*scale))
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        count += 1
        _emit({"event": "log",
               "msg": "Loaded SDF mesh %s (%d tris, scale %s)"
               % (abs_path, len(tris), scale)})
    _emit({"event": "log", "msg": "SDF mesh loading complete: %d meshes" % count})


def run(cfg):
    from isaacsim import SimulationApp

    headless = not bool(cfg.get("gui", False)) or not os.environ.get("DISPLAY")
    app = SimulationApp({
        "headless": bool(headless),
        "width": 1280,
        "height": 720,
        "window_width": 1280,
        "window_height": 720,
        # Renderer choices Kit takes only at start-up (renderer,
        # anti_aliasing, denoiser, samples_per_pixel_per_frame, ...).
        **dict(cfg.get("app_settings") or {}),
    })
    reader = _StdinReader()
    reader.start()
    if cfg.get("rtx_settings"):
        # Renderer settings for the camera (e.g. the anti-aliasing mode);
        # values are applied as given.
        import carb.settings
        settings = carb.settings.get_settings()
        for key, value in dict(cfg["rtx_settings"]).items():
            settings.set(str(key), value)
        _emit({"event": "log", "msg": "RTX settings: %s" % cfg["rtx_settings"]})

    state = {"running": True}
    failed = False
    try:
        _run_stage(app, reader, cfg, state)
    except Exception as exc:
        failed = True
        if cfg.get('gait_probes'):
            import traceback
            _emit({'event':'log','msg':traceback.format_exc()[-4000:]})
        _emit({"event": "error", "message": str(exc)[:500]})
    finally:
        # SimulationApp.close() can SIGABRT - or hang - during Kit teardown on
        # ARM; the state pipeline is done either way, so exit hard afterward.
        # The watchdog bounds a hung close: if the ROS spawner was killed
        # outright, stdin EOF is the only stop signal this process gets, and
        # nothing else would ever end it.
        watchdog = threading.Timer(
            _CLOSE_TIMEOUT_S, lambda: os._exit(1 if failed else 0))
        watchdog.daemon = True
        watchdog.start()
        try:
            app.close()
        except Exception:
            pass
        watchdog.cancel()
        _emit({"event": "exit"})
        try:
            sys.stdout.flush()
        except Exception:
            pass
        if _EVT_FILE is not None:
            try:
                _EVT_FILE.close()
            except Exception:
                pass
        os._exit(1 if failed else 0)


def _ensure_lighting(stage):
    """Add a dome and a sun light when the stage has no light of its own.

    The SDF worlds' <light> elements are not converted, and an unlit USD
    stage renders black: the RGB-D camera produced correct depth with an
    all-zero colour image.  Returns the prim paths added.
    """
    from pxr import Gf, UsdGeom, UsdLux

    if any(prim.HasAPI(UsdLux.LightAPI) for prim in stage.Traverse()):
        return []
    dome = UsdLux.DomeLight.Define(stage, "/World/robot_lab_lights/dome")
    dome.CreateIntensityAttr(600.0)
    sun = UsdLux.DistantLight.Define(stage, "/World/robot_lab_lights/sun")
    sun.CreateIntensityAttr(2500.0)
    sun.CreateAngleAttr(1.0)
    UsdGeom.Xformable(sun.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(-35.0, 20.0, 0.0))
    return [str(dome.GetPath()), str(sun.GetPath())]


def _terrain_friction(shape):
    """The friction a world declares for a heightmap terrain, else None.

    Capped at 1, as on PyBullet: some grounds declare 100 for ODE, which takes
    the smaller value of a pair.
    """
    if shape.get("source_geometry") != "heightmap" or shape.get("mu") is None:
        return None
    return min(float(shape["mu"]), 1.0)


def _bind_terrain_friction(stage, prim, friction):
    """Give a terrain mesh its declared friction.

    Without a material PhysX takes 0.5, and the walking policies stop on
    uphill slopes of 18-20 degrees (2027-01-01).  The combine mode stays
    ``average``: ``max`` would outrank the ``min`` of a track's frictionless
    belt or of a robot's source link friction.
    """
    from pxr import UsdPhysics, UsdShade

    shade = UsdShade.Material.Define(
        stage, "/World/PhysicsMaterials/terrain_%d" % round(friction * 1000))
    api = UsdPhysics.MaterialAPI.Apply(shade.GetPrim())
    api.CreateStaticFrictionAttr(friction)
    api.CreateDynamicFrictionAttr(friction)
    api.CreateRestitutionAttr(0.0)
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        shade, UsdShade.Tokens.weakerThanDescendants, "physics")


def _is_floor_path(path):
    """True for the World ground plane, a world's plane shapes and its terrain."""
    import re
    return bool(re.match(r"/World/map/[^/]*_(plane|terrain)_\d+$", path)) \
        or "groundplane" in path.lower()


def _apply_ground_material(stage, material):
    """Bind a physics material to the floor prims: the World ground plane, the
    world's plane shapes (thin boxes named ``*_plane_*``) and its heightmap
    terrain (meshes named ``*_terrain_*``).

    Learned locomotion policies train on floors with friction 1 and no
    restitution (Isaac Lab, legged_gym).  The floor material's combine modes
    (friction ``max``, restitution ``min``) make its values the contact's,
    whatever the feet carry.  Returns the number of prims bound.
    """
    from pxr import PhysxSchema, Usd, UsdPhysics, UsdShade

    path = "/World/PhysicsMaterials/ground"
    shade = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(shade.GetPrim())
    api.CreateStaticFrictionAttr(float(material.get("static_friction", 1.0)))
    api.CreateDynamicFrictionAttr(float(material.get("dynamic_friction", 1.0)))
    api.CreateRestitutionAttr(float(material.get("restitution", 0.0)))
    physx = PhysxSchema.PhysxMaterialAPI.Apply(shade.GetPrim())
    physx.CreateFrictionCombineModeAttr("max")
    physx.CreateRestitutionCombineModeAttr("min")
    bound = 0
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if not _is_floor_path(str(prim.GetPath())) or prim.IsInstanceProxy() \
                or not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            shade, UsdShade.Tokens.weakerThanDescendants, "physics")
        bound += 1
    return bound


def _urdf_moving_links(path):
    """Links of the imported URDF that are not fixed to their parent, roots included."""
    import xml.etree.ElementTree as ET
    root = ET.parse(path).getroot()
    fixed = {joint.find('child').get('link') for joint in root.findall('joint')
             if joint.get('type') == 'fixed'}
    return {link.get('name') for link in root.findall('link')}-fixed


def _apply_source_link_friction(stage, friction, links=()):
    """Opt-in source scalar friction on original colliders, including fixed frames.

    Fixed TIAGo caster spheres need their authored 0.01 sliding friction.
    Engine defaults prevent the original 6 Nm wheels moving the base. Match
    collider ancestor names rather than only surviving rigid bodies.

    The importer nests child links below their parent. ``links`` names the
    links that move relative to theirs, where a material stops: EVE's
    frictionless base otherwise also made both drive wheels frictionless
    (2026-12-27). Fixed children are the same rigid body and keep it:
    TIAGo's base_footprint has its colliders on such links only.
    """
    from pxr import PhysxSchema, Usd, UsdPhysics, UsdShade
    import re
    materials, bound = {}, {}
    for link, mu in friction.items():
        if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', link) or not math.isfinite(mu) or mu < 0:
            raise ValueError('Invalid source link friction: '+str(link))
        material = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/source_'+link)
        api = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
        api.CreateStaticFrictionAttr(float(mu))
        api.CreateDynamicFrictionAttr(float(mu))
        api.CreateRestitutionAttr(0.)
        PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr('min')
        materials[link] = material
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        path = str(prim.GetPath())
        if (path.startswith('/World/map') or path.startswith('/World/PhysicsMaterials')
                or not prim.HasAPI(UsdPhysics.CollisionAPI)):
            continue
        owners = [part for part in path.split('/') if part in materials or part in links]
        if not owners or owners[-1] not in materials:
            continue
        link = owners[-1]
        target = prim
        while target.IsInstanceProxy():
            target = target.GetParent()
        # An imported mesh collider can be an instance proxy. Author the
        # binding on its editable instance root with descendant precedence;
        # no prototype edits or disabling mesh instancing are required.
        UsdShade.MaterialBindingAPI.Apply(target).Bind(materials[link], UsdShade.Tokens.strongerThanDescendants, 'physics')
        bound[link] = bound.get(link, 0)+1
    if set(materials)-set(bound):
        raise ValueError('Source friction colliders missing: '+str(sorted(set(materials)-set(bound))))
    return bound


def _read_textured_obj(path):
    """(points, uv) of a staged textured part (robot_lab_utils.textured_mesh:
    unindexed corners, ``v``/``vt`` lines, faces ``f i/i j/j k/k``)."""
    points, uv = [], []
    with open(path) as stream:
        for line in stream:
            if line.startswith("v "):
                points.append([float(v) for v in line.split()[1:4]])
            elif line.startswith("vt "):
                uv.append([float(v) for v in line.split()[1:3]])
    return points, uv


def _textured_mesh_prim(stage, path, shape):
    """A drawn-only USD mesh with a UsdPreviewSurface (texture or colour)."""
    from pxr import Gf, Sdf, UsdGeom, UsdShade
    points, uv = _read_textured_obj(shape.get("obj", ""))
    if len(points) < 3:
        return None
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
    mesh.CreateFaceVertexCountsAttr([3] * (len(points) // 3))
    mesh.CreateFaceVertexIndicesAttr(list(range(len(points) // 3 * 3)))
    rgba = (list(shape.get("rgba") or [0.8, 0.8, 0.8, 1.0]) + [1.0])[:4]
    material = UsdShade.Material.Define(stage, path + "_mat")
    surface = UsdShade.Shader.Define(stage, path + "_mat/surface")
    surface.CreateIdAttr("UsdPreviewSurface")
    surface.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.8)
    texture = shape.get("texture")
    if texture and len(uv) == len(points):
        st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
            "st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
        st.Set([Gf.Vec2f(*t) for t in uv])
        reader = UsdShade.Shader.Define(stage, path + "_mat/st")
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
        image = UsdShade.Shader.Define(stage, path + "_mat/image")
        image.CreateIdAttr("UsdUVTexture")
        image.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(texture)
        image.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
        image.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
        image.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(
            reader.ConnectableAPI(), "result")
        surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(
            image.ConnectableAPI(), "rgb")
    else:
        surface.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgba[:3]))
    material.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    return mesh


# A world <plane> collides as a slab this thick whose top face is the plane.
# The former 1 cm slab centred on the plane raised the floor 5 mm, and
# Bumperbot sank and did not drive in simple_office (as in PyBullet, where its
# 5 mm caster touched both faces; 2026-11-28).
PLANE_SLAB_THICKNESS_M = 0.1


def _off_ground_plane(verts, tris, shape, tolerance=0.005):
    """Drop a world mesh's horizontal triangles lying on the z = 0 ground plane.

    The runtime always adds a ground plane at z = 0, so these triangles are
    a coincident second floor.  The detailed CELISCA floors are long
    duplicated slivers there (12 m by 4 cm): the MOLAR base, settling on
    them, was thrown 0.3-1.6 m and tilted up to 0.38 rad within its first
    second, while it stood still with only the plane (2026-10-19).
    Returns the kept triangles and the number dropped.
    """
    if shape.get('source_geometry')=='heightmap':return tris,0
    import numpy as np
    points = np.asarray(verts, dtype=float) * np.asarray(
        [float(v) for v in (shape.get("scale") or [1.0, 1.0, 1.0])[:3]])
    w, x, y, z = [float(v) for v in (shape.get("orientation") or [1, 0, 0, 0])[:4]]
    row = np.array([2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)])   # world z of a local vector
    height = points @ row + float((shape.get("position") or [0, 0, 0])[2])
    corners = np.asarray(tris, dtype=int)
    on_plane = np.all(np.abs(height[corners]) < tolerance, axis=1)
    return [tri for tri, flat in zip(tris, on_plane) if not flat], int(on_plane.sum())


def _offset_inertia(body):
    """True when a loose body's inertial frame is not its model frame."""
    return bool(body['inertia']) and (any(body.get('com', ()))
                                      or list(body.get('inertia_orientation', (1., 0., 0., 0.))) != [1., 0., 0., 0.])


def _author_offset_free_body(stage, path, body, materials):
    """Author a rigid model frame with individually transformed colliders."""
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade

    def add_pose(prim, position, orientation):
        prim.AddTranslateOp().Set(Gf.Vec3d(*position))
        w, x, y, z = orientation
        prim.AddOrientOp().Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))

    model = UsdGeom.Xform.Define(stage, path)
    add_pose(model, body['position'], body['orientation'])
    UsdPhysics.RigidBodyAPI.Apply(model.GetPrim())
    mass = UsdPhysics.MassAPI.Apply(model.GetPrim())
    mass.CreateMassAttr(float(body['mass']))
    shapes = body['shapes']
    if (len(shapes) > 1 or _offset_inertia(body)) and body['inertia']:
        w, x, y, z = body.get('inertia_orientation', (1., 0., 0., 0.))
        mass.CreateCenterOfMassAttr(Gf.Vec3f(*body.get('com', (0., 0., 0.))))
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*body['inertia']))
        mass.CreatePrincipalAxesAttr(Gf.Quatf(w, Gf.Vec3f(x, y, z)))
    for index, shape in enumerate(shapes):
        collider_path = path + ('/collision' if len(shapes) == 1 else f'/collision_{index}')
        if shape['type'] == 'cylinder':
            collider = UsdGeom.Cylinder.Define(stage, collider_path)
            collider.CreateRadiusAttr(float(shape['size'][0]))
            collider.CreateHeightAttr(float(shape['size'][1]))
            collider.CreateAxisAttr('Z')
        elif shape['type'] == 'sphere':
            collider = UsdGeom.Sphere.Define(stage, collider_path)
            collider.CreateRadiusAttr(float(shape['size'][0]))
        elif shape['type'] == 'mesh':
            # A convex mesh or one convex part of a concave one (inline from the spawner).
            collider = UsdGeom.Mesh.Define(stage, collider_path)
            collider.CreatePointsAttr([Gf.Vec3f(*v) for v in shape['vertices']])
            collider.CreateFaceVertexCountsAttr([3] * len(shape['faces']))
            collider.CreateFaceVertexIndicesAttr([int(i) for face in shape['faces'] for i in face])
        else:
            collider = UsdGeom.Cube.Define(stage, collider_path)
            collider.CreateSizeAttr(1.)
        add_pose(collider, shape['position'], shape['orientation'])
        if shape['type'] == 'box':
            collider.AddScaleOp().Set(Gf.Vec3f(*shape['size']))
        collider.CreateDisplayColorAttr([Gf.Vec3f(.85, .2, .15)])
        UsdPhysics.CollisionAPI.Apply(collider.GetPrim())
        if shape['type'] == 'mesh':
            UsdPhysics.MeshCollisionAPI.Apply(collider.GetPrim()).CreateApproximationAttr('convexHull')
        UsdShade.MaterialBindingAPI.Apply(collider.GetPrim()).Bind(
            materials[shape.get('mu', 1.)], UsdShade.Tokens.strongerThanDescendants, 'physics')


def _rolling_damping(body, speed=.02, gravity=9.81):
    """Angular damping (1/s) standing in for a loose body's rolling resistance.

    PhysX has no rolling friction. The damping gives the declared resistance
    torque (coefficient times weight) at a roll of `speed` m/s: less below
    it, more above. 0 when the world declares none.
    """
    damping = 0.
    for shape in body['shapes']:
        rolling = shape.get('rolling_friction', 0.)
        if rolling and shape['type'] in ('cylinder', 'sphere'):
            radius = float(shape['size'][0])
            share = .5 if shape['type'] == 'cylinder' else .4   # of m r^2, about the rolling axis
            damping = max(damping, rolling * gravity / (share * radius * speed))
    return damping


def _add_free_bodies(world, bodies):
    """Loose primitive bodies from ``sdf_world.extract_dynamic_bodies``.

    Each keeps its world-file pose, mass and friction. Returns {name: prim object}.
    """
    import re

    import numpy as np
    from isaacsim.core.api.materials import PhysicsMaterial
    from isaacsim.core.api.objects import DynamicCuboid, DynamicCylinder
    from isaacsim.core.prims import SingleRigidPrim
    from isaacsim.core.utils.stage import get_current_stage
    from pxr import PhysxSchema, UsdShade

    created = {}
    for body in bodies:
        shape = body["shape"]
        name = re.sub(r"[^A-Za-z0-9_]", "_", str(body["name"]))
        materials = {}
        for index, mu in enumerate(dict.fromkeys(s.get('mu', 1.) for s in body['shapes'])):
            path = "/World/PhysicsMaterials/free_" + name
            if shape is None:
                path += f'/surface_{index}'
            materials[mu] = PhysicsMaterial(prim_path=path,
                                            static_friction=mu, dynamic_friction=mu, restitution=0.0)
        params = dict(prim_path='/World/objects/' + name, name='free_' + name,
                      position=[float(v) for v in body['position']],
                      orientation=[float(v) for v in body['orientation']],   # w, x, y, z
                      mass=float(body['mass']), color=np.array([.85, .2, .15]))
        if (shape is None or shape['type'] in ('sphere', 'mesh') or _offset_inertia(body)
                or not np.allclose(shape['position'], (0., 0., 0.))
                or not np.allclose(shape['orientation'], (1., 0., 0., 0.))):
            stage = get_current_stage()
            materials_by_mu = {mu: UsdShade.Material(stage.GetPrimAtPath(mat.prim_path))
                               for mu, mat in materials.items()}
            _author_offset_free_body(stage, params['prim_path'], body, materials_by_mu)
            obj = SingleRigidPrim(prim_path=params['prim_path'], name=params['name'], reset_xform_properties=False)
        elif shape['type'] == 'cylinder':
            radius, length = (float(v) for v in shape['size'][:2])
            obj = DynamicCylinder(radius=radius, height=length,
                                  physics_material=materials[shape.get('mu', 1.)], **params)
        else:
            obj = DynamicCuboid(scale=list(shape['size']), size=1.,
                                physics_material=materials[shape.get('mu', 1.)], **params)
        damping = _rolling_damping(body)
        if damping:
            PhysxSchema.PhysxRigidBodyAPI.Apply(obj.prim).CreateAngularDampingAttr(damping)
        world.scene.add(obj)
        created[str(body['name'])] = obj
    if created:
        _emit({"event": "log", "msg": "Free bodies: %s" % sorted(created)})
    return created


def _add_actors(world, world_path):
    """A kinematic stand-in per scripted world actor (robot_lab_utils.actor_motion).

    PhysX ray casts (the lidar) and cameras see them; _move_actors sets their
    scripted pose before every step. Returns [(track, rigid prim)].
    """
    import re

    import numpy as np
    from isaacsim.core.prims import SingleRigidPrim
    from isaacsim.core.utils.stage import get_current_stage
    from pxr import Gf, UsdGeom, UsdPhysics

    from robot_lab_utils.actor_motion import actor_tracks
    stage = get_current_stage()
    actors = []
    for track in actor_tracks(world_path):
        actor = track.actor
        path = '/World/actors/' + re.sub(r"[^A-Za-z0-9_]", "_", actor['name'])
        UsdGeom.Xform.Define(stage, path)
        if actor['shape'] == 'box':
            geometry = UsdGeom.Cube.Define(stage, path + '/geometry')
            geometry.CreateSizeAttr(1.)
            geometry.AddScaleOp().Set(Gf.Vec3f(*actor['size']))
        else:
            geometry = UsdGeom.Cylinder.Define(stage, path + '/geometry')
            geometry.CreateRadiusAttr(actor['size'][0])
            geometry.CreateHeightAttr(actor['size'][1])
            geometry.CreateAxisAttr('Z')
        geometry.CreateDisplayColorAttr([Gf.Vec3f(.85, .55, .3)])
        UsdPhysics.CollisionAPI.Apply(geometry.GetPrim())
        body = UsdPhysics.RigidBodyAPI.Apply(stage.GetPrimAtPath(path))
        body.CreateKinematicEnabledAttr(True)
        pose = track.pose(0.) or (0., 0., actor['half_height'], 0.)
        prim = SingleRigidPrim(prim_path=path, name='actor_' + path.rsplit('/', 1)[1],
                               position=np.array(pose[:3]),
                               orientation=np.array(_isaac_quat_from_yaw(pose[3])))
        world.scene.add(prim)
        actors.append((track, prim))
    if actors:
        _emit({"event": "log", "msg": "Actors: %s" % [track.actor['name'] for track, _ in actors]})
    return actors


def _filter_actor_contacts(actors, robot_path):
    """Without actor_collisions, actors pass through the robot; rays still see them."""
    from isaacsim.core.utils.stage import get_current_stage
    from pxr import UsdPhysics
    stage = get_current_stage()
    for _, prim in actors:
        UsdPhysics.FilteredPairsAPI.Apply(stage.GetPrimAtPath(prim.prim_path)) \
            .CreateFilteredPairsRel().AddTarget(robot_path)


def _move_actors(actors, t):
    import numpy as np
    for track, prim in actors:
        pose = track.pose(t)
        if pose is not None:
            prim.set_world_pose(position=np.array(pose[:3]), orientation=np.array(_isaac_quat_from_yaw(pose[3])))


def _deck_belt(stage, cfg, dof_names):
    """MOLAR's deck belt as PhysX surface velocity on the deck link (R11).

    Isaac's own conveyor (isaacsim.asset.gen.conveyor) drives loose bodies
    this way: contacts with the deck body see its surface moving along the
    deck's local x. The speed follows the measured roller rate times the
    roller radius. Returns a step function (joint velocities -> None), or
    None when the deck or roller is missing.
    """
    from pxr import Gf, PhysxSchema, UsdPhysics
    belt = cfg.get('belt') or {}
    if not belt or belt.get('roller') not in dof_names:
        return None
    deck = next((prim for prim in stage.Traverse()
                 if prim.GetName() == belt['deck'] and prim.HasAPI(UsdPhysics.RigidBodyAPI)), None)
    if deck is None:
        return None
    api = PhysxSchema.PhysxSurfaceVelocityAPI.Apply(deck)
    api.CreateSurfaceVelocityLocalSpaceAttr().Set(True)
    api.CreateSurfaceVelocityAttr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    enabled = api.CreateSurfaceVelocityEnabledAttr()
    # Cycling the flag makes PhysX take the API on a running stage (as the conveyor node does).
    enabled.Set(False)
    enabled.Set(True)
    index, radius, last = dof_names.index(belt['roller']), float(belt['radius']), [0.0]

    def step(joint_velocities):
        speed = float(joint_velocities[index]) * radius
        if abs(speed - last[0]) > 1e-4:
            # Measured on Isaac Sim 6.0.1: +x surface velocity drove the payload
            # towards the deck's -x (it fell off the rear, 2026-11-18), so the
            # belt's forward motion is authored as -x.
            api.GetSurfaceVelocityAttr().Set(Gf.Vec3f(-speed, 0.0, 0.0))
            last[0] = speed
    _emit({"event": "log", "msg": "Deck belt: surface velocity on %s from %s" % (deck.GetPath(), belt['roller'])})
    return step


def _author_track_contacts(stage, cfg):
    """Before the simulation starts: frictionless belt colliders and contact reports.

    Authored on a running stage, the material did not reach PhysX: the belts
    kept their ground friction, the law's force sat at the friction bound
    (about 250 N for 277 N of weight) and the vehicle ran at half speed
    (2026-12-07). Returns the number of belt colliders.
    """
    from pxr import PhysxSchema, Sdf, Usd, UsdPhysics, UsdShade

    tracks = cfg.get('tracks') or {}
    names = {name for side in ('left', 'right') for name in tracks['config'][side]}
    material = UsdShade.Material.Define(stage, Sdf.Path('/World/RobotLabTrackBelt'))
    physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics.CreateStaticFrictionAttr().Set(0.0)
    physics.CreateDynamicFrictionAttr().Set(0.0)
    physics.CreateRestitutionAttr().Set(0.0)
    # 'min' outranks the default 'average', so a belt contact carries no friction.
    PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr().Set('min')
    colliders, seen = 0, set()
    for prim in stage.Traverse():
        name = prim.GetName()
        if name not in names or name in seen or not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        seen.add(name)
        PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
        for child in Usd.PrimRange(prim):
            if child.HasAPI(UsdPhysics.CollisionAPI):
                UsdShade.MaterialBindingAPI.Apply(child).Bind(
                    material, UsdShade.Tokens.strongerThanDescendants, 'physics')
                colliders += 1
    # Flipper servos: Gazebo's JointPositionController P and D as PhysX's implicit
    # angular drive (gains per degree), capped at the servo's limit. Applied as an
    # explicit effort every 1/60 s step, the 40 Nm variant's gains oscillated
    # between the joint limits (2026-12-07); the integral term is not carried over.
    # The URDF's 0.3 rad/s flipper velocity is the servo's slew, which the ROS side
    # already applies to the targets. The importer made it PhysX's hard joint
    # maximum velocity, which also bounds back-driven motion; on the riser the
    # flippers then ran at 2.9 rad/s while the drive delivered a median 6 Nm of
    # its 40 Nm (2026-12-08). The joints get FLIPPER_MAX_VELOCITY_DEG_S instead.
    flippers = dict(tracks['config'].get('flippers') or {})
    efforts = tracks.get('efforts') or {}
    max_velocities = {}
    for prim in stage.Traverse():
        gains = flippers.get(prim.GetName())
        if gains and prim.IsA(UsdPhysics.RevoluteJoint):
            joint = PhysxSchema.PhysxJointAPI.Apply(prim)
            before = joint.GetMaxJointVelocityAttr().Get() if joint.GetMaxJointVelocityAttr() else None
            (joint.GetMaxJointVelocityAttr() or joint.CreateMaxJointVelocityAttr()).Set(FLIPPER_MAX_VELOCITY_DEG_S)
            max_velocities[prim.GetName()] = before
            drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
            limit = min(float(gains['cmd_max']), float(efforts.get(prim.GetName(), 0.0)) or float(gains['cmd_max']))
            (drive.GetTypeAttr() or drive.CreateTypeAttr()).Set('force')
            (drive.GetStiffnessAttr() or drive.CreateStiffnessAttr()).Set(float(gains['p']) * math.pi / 180.0)
            (drive.GetDampingAttr() or drive.CreateDampingAttr()).Set(float(gains['d']) * math.pi / 180.0)
            (drive.GetMaxForceAttr() or drive.CreateMaxForceAttr()).Set(limit)
            (drive.GetTargetPositionAttr() or drive.CreateTargetPositionAttr()).Set(0.0)
    _emit({"event": "log", "msg": "Tracks: %d belt colliders frictionless on %s; %d flipper servos" % (
        colliders, sorted(seen), len(flippers))})
    if max_velocities:
        _emit({"event": "log", "msg": "Tracks: flipper joint maximum velocity (deg/s) as imported %s, now %s" % (
            max_velocities, FLIPPER_MAX_VELOCITY_DEG_S)})
    return colliders


def _quaternion_xyzw(R):
    """Unit quaternion (x, y, z, w) of a rotation matrix (Shepperd's method)."""
    import numpy as np
    R = np.asarray(R, dtype=float)
    trace = R[0, 0] + R[1, 1] + R[2, 2]
    if trace > 0:
        s = 2.0 * math.sqrt(1.0 + trace)
        q = [(R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, .25 * s]
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        q = [.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s]
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        q = [(R[0, 1] + R[1, 0]) / s, .25 * s, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s]
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        q = [(R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, .25 * s, (R[1, 0] - R[0, 1]) / s]
    norm = math.sqrt(sum(v * v for v in q))
    return [float(v / norm) for v in q]


def _author_amphibious_joints(stage):
    """The amphibious rover's wheel servos and suspension springs as implicit PhysX drives.

    They carry the shared law's gains and limits (robot_lab_utils.amphibious_drive):
    wheels a velocity drive of 12 Nm per rad/s capped at 8 Nm, suspension a
    spring of 10,000 N/m and 200 N s/m capped at 600 N about zero travel.
    Applied as explicit efforts they needed 500 Hz physics on the light wheels,
    where Isaac ran at 0.1x real time (2026-12-08). The propellers spin freely,
    as Gazebo's Thruster leaves the joint. Returns {joint: drive}.
    """
    from pxr import Usd, UsdPhysics
    from robot_lab_utils.amphibious_drive import AmphibiousDrive as law, PROPELLERS, SUSPENSION, WHEELS
    settings = {name: ('angular', 0.0, law.wheel_gain * math.pi / 180.0, law.torque_limit) for name in WHEELS}
    settings.update({name: ('linear', law.spring, law.damper, law.spring_limit) for name in SUSPENSION})
    settings.update({name: ('angular', 0.0, 0.0, None) for name in PROPELLERS})
    found = {}
    for prim in stage.Traverse(Usd.TraverseInstanceProxies()):
        if prim.GetName() not in settings or prim.IsInstanceProxy() or prim.GetName() in found:
            continue
        kind, stiffness, damping, cap = settings[prim.GetName()]
        drive = UsdPhysics.DriveAPI.Apply(prim, kind)
        (drive.GetTypeAttr() or drive.CreateTypeAttr()).Set('force')
        (drive.GetStiffnessAttr() or drive.CreateStiffnessAttr()).Set(float(stiffness))
        (drive.GetDampingAttr() or drive.CreateDampingAttr()).Set(float(damping))
        if cap is not None:
            (drive.GetMaxForceAttr() or drive.CreateMaxForceAttr()).Set(float(cap))
        (drive.GetTargetPositionAttr() or drive.CreateTargetPositionAttr()).Set(0.0)
        (drive.GetTargetVelocityAttr() or drive.CreateTargetVelocityAttr()).Set(0.0)
        found[prim.GetName()] = kind
    return found


def _amphibious_plant(stage, cfg, robot, dof_names):
    """The amphibious rover's drive, suspension, propellers and water on Isaac (R10.7).

    As the MuJoCo and PyBullet plants, robot_lab_utils.amphibious_drive
    computes the world forces (buoyancy, thrust, drag) from the hull and
    link poses every physics step; they go through PhysX apply_force_at_pos,
    the hull drag torque as a force couple. The law's wheel servos and
    suspension springs are implicit PhysX drives with its gains and limits;
    the wheels get the law's target rates.
    Returns step(now) -> dict for the 'amphibious' event, and the drive.
    """
    import carb
    import numpy as np
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, Usd, UsdGeom, UsdPhysics, UsdUtils
    from robot_lab_utils.amphibious_drive import AmphibiousDrive, SUSPENSION, WHEELS

    spec = cfg['amphibious']
    drive = AmphibiousDrive(spec['description'], spec['config'])
    missing = [name for name in WHEELS + SUSPENSION if name not in dof_names]
    if missing:
        raise RuntimeError('Amphibious joints missing from the articulation: ' + ', '.join(missing))
    from isaacsim.core.utils.types import ArticulationAction
    names = list(WHEELS + SUSPENSION)
    indices = np.array([list(dof_names).index(name) for name in names])
    wheel_indices = np.array([list(dof_names).index(name) for name in WHEELS])
    state = dict(fresh=None)
    links = {shape[0] for shape in drive.shapes} | {'base_link'}
    bodies = {}
    for prim in stage.Traverse():
        if prim.GetName() in links and prim.GetName() not in bodies and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            bodies[prim.GetName()] = prim
    if set(links) - set(bodies):
        raise RuntimeError('Amphibious collision links missing: ' + ', '.join(sorted(set(links) - set(bodies))))
    ids = {name: PhysicsSchemaTools.sdfPathToInt(prim.GetPath()) for name, prim in bodies.items()}
    stage_id = UsdUtils.StageCache.Get().GetId(stage).ToLongInt()
    simulation = get_physx_simulation_interface()
    try:
        # The hull's centre of mass in its own frame (PhysX's mass frame).
        index = robot._articulation_view.get_body_index('base_link')
        coms, _ = robot._articulation_view.get_body_coms(body_indices=np.array([index]))
        com_local = np.asarray(coms, dtype=float).reshape(-1, 3)[0]
    except Exception as exc:
        com_local = np.zeros(3)
        _emit({"event": "log", "msg": "Amphibious: hull centre of mass unavailable (%r); using the origin" % (exc,)})
    _emit({"event": "log", "msg": "Amphibious plant: %d buoyant shapes on %s; hull centre of mass %s" % (
        len(drive.shapes), sorted(bodies), [round(float(v), 4) for v in com_local])})

    def force(name, vector, point):
        simulation.apply_force_at_pos(stage_id, ids[name], carb.Float3(*(float(v) for v in vector)),
                                      carb.Float3(*(float(v) for v in point)), "Force")

    def step(now):
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        poses = {}
        for name, prim in bodies.items():
            matrix = cache.GetLocalToWorldTransform(prim)
            rotation = np.array([[matrix[i][j] for i in range(3)] for j in range(3)], dtype=float)
            # Gf matrices are row-vector transforms: the rotation is the transpose of the upper 3x3.
            scale = np.linalg.norm(rotation, axis=0)
            poses[name] = (np.array(matrix.ExtractTranslation(), dtype=float), rotation / np.where(scale > 0, scale, 1.0))
        origin, R = poses['base_link']
        com = origin + R @ com_local
        com_linear = np.asarray(robot.get_linear_velocity(), dtype=float)
        angular = np.asarray(robot.get_angular_velocity(), dtype=float)
        linear = com_linear + np.cross(angular, origin - com)
        positions, rates = robot.get_joint_positions(), robot.get_joint_velocities()
        joints = {name: (float(positions[i]), float(rates[i])) for name, i in zip(names, indices)}
        efforts, forces, (drag, torque, at) = drive.step(now, R, origin, com, linear, angular, joints, poses)
        # The wheel servos are the implicit drives (_author_amphibious_joints): their target rates
        # are the law's; without a fresh wheel command the law applies no effort, so the cap drops to 0.
        fresh = now - drive.drive_at <= drive.lease
        targets = [max(-drive.wheel_rate, min(drive.wheel_rate, (drive.drive[0] + (-1. if i < 2 else 1.)
                   * drive.half_track * drive.drive[1]) / drive.radius)) if fresh else 0. for i in range(len(WHEELS))]
        robot.apply_action(ArticulationAction(joint_velocities=targets, joint_indices=wheel_indices))
        if fresh != state['fresh']:
            state['fresh'] = fresh
            robot.get_articulation_controller().set_max_efforts(
                np.full(len(WHEELS), drive.torque_limit if fresh else 0.0), joint_indices=wheel_indices)
        for link, vector, point in forces:
            force(link, vector, point)
        force('base_link', drag, at)
        size = float(np.linalg.norm(torque))
        if size > 1e-9:
            # The hull drag torque as two equal and opposite forces 0.5 m apart about the centre of mass.
            axis = torque / size
            arm = np.cross(axis, [1., 0., 0.])
            if np.linalg.norm(arm) < 1e-6:
                arm = np.cross(axis, [0., 1., 0.])
            arm = arm / np.linalg.norm(arm) * .5
            couple = np.cross(axis, arm)
            couple = couple / np.linalg.norm(couple) * size / .5
            force('base_link', couple, at + arm / 2)
            force('base_link', -couple, at - arm / 2)
        return dict(origin=origin.tolist(), quaternion_xyzw=_quaternion_xyzw(R),
                    body_linear=(R.T @ linear).tolist(), body_angular=(R.T @ angular).tolist())

    return step, drive


def _track_forces(stage, cfg, dt, robot=None, dof_names=()):
    """The shared track law on Isaac (R10.7): normal-only belts and contact forces.

    As the MuJoCo and PyBullet plants (robot_lab_utils.track_drive): the
    track links' colliders get a frictionless material (combine mode min),
    PhysX reports their contacts with the world, and the law's tangential
    force is applied at each contact point. PhysX surface velocity, tried
    first, gives a link one uniform belt speed with isotropic friction: turns
    in place wandered 0.2-0.6 m and Nav2 aborted (2026-12-07).
    Articulated variants' flippers hold their targets with PhysX position
    drives carrying the JointPositionController's P and D gains.
    Returns step(twist, position, isaac_quat_wxyz, angular, flipper_targets) or None.
    """
    import carb
    import numpy as np
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools, UsdPhysics, UsdUtils
    from robot_lab_utils.track_drive import TrackDrive

    tracks = cfg.get('tracks') or {}
    drive = TrackDrive(tracks['config'], float(tracks['mass']))
    sides = {name: side for side in ('left', 'right') for name in tracks['config'][side]}
    bodies = {}
    robot_bodies = set()
    for prim in stage.Traverse():
        if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
            continue
        name = prim.GetName()
        if name in tracks.get('masses', {}):
            robot_bodies.add(PhysicsSchemaTools.sdfPathToInt(prim.GetPath()))
        if name in sides and name not in bodies:
            bodies[name] = prim
    missing = sorted(set(sides) - set(bodies))
    if missing:
        _emit({"event": "log", "msg": "Tracks: rigid bodies missing %s; tracks disabled" % missing})
        return None
    track_ids = {PhysicsSchemaTools.sdfPathToInt(prim.GetPath()): name for name, prim in bodies.items()}
    stage_id = UsdUtils.StageCache.Get().GetId(stage).ToLongInt()
    simulation = get_physx_simulation_interface()
    masses = {name: float(tracks['masses'].get(name, 0.0)) or 1.0 for name in bodies}
    servos = {}
    for joint in tracks['config'].get('flippers') or {}:
        if joint not in dof_names:
            _emit({"event": "log", "msg": "Tracks: flipper joint %s missing; tracks disabled" % joint})
            return None
        servos[joint] = [0.0, list(dof_names).index(joint)]      # target (rad), DOF index
    if servos and robot is not None:
        # The articulation's live gains, then the servo's P and D (per radian) and
        # effort cap set through the articulation controller in SI units, so they
        # cannot differ from the authored USD drive. The authored drive delivered
        # 4-12 Nm at 0.8 rad of error where P = 80 Nm/rad saturates its 40 Nm cap
        # (2026-12-07).
        try:
            controller = robot.get_articulation_controller()
            indices = np.array([index for _, index in servos.values()])
            kps, kds = (np.array(g, dtype=float).reshape(-1) for g in controller.get_gains())
            before = [kps[indices].round(3).tolist(), kds[indices].round(3).tolist()]
            _emit({"event": "log", "msg": "Tracks: flipper gains (kp, kd) as loaded %s" % (before,)})
            gains = [tracks['config']['flippers'][joint] for joint in servos]
            efforts = tracks.get('efforts') or {}
            limits = [min(float(g['cmd_max']), float(efforts.get(joint, 0.0)) or float(g['cmd_max']))
                      for joint, g in zip(servos, gains)]
            # set_gains takes every DOF; only the flipper entries change.
            kps[indices] = [float(g['p']) for g in gains]
            kds[indices] = [float(g['d']) for g in gains]
            controller.set_gains(kps=kps, kds=kds)
            controller.set_max_efforts(np.array(limits), joint_indices=indices)
            after = [np.asarray(g).reshape(-1)[indices].round(3).tolist() for g in controller.get_gains()]
            _emit({"event": "log", "msg": "Tracks: flipper gains (kp, kd) before %s, after %s; effort caps %s" % (
                before, after, limits)})
        except Exception as exc:
            _emit({"event": "log", "msg": "Tracks: flipper gains not set through the controller: %r" % (exc,)})
    state = dict(previous=None, report=dict(contacts=0, normal_N=0.0))

    def rotation(q):
        w, x, y, z = (float(v) for v in q)
        return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                         [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                         [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])

    def step(twist, position, quat, angular, flipper_targets=None, physx_linear=None):
        if servos and robot is not None:
            from isaacsim.core.utils.types import ArticulationAction
            for joint, value in (flipper_targets or {}).items():
                if joint in servos and math.isfinite(float(value)):
                    servos[joint][0] = float(value)
            robot.apply_action(ArticulationAction(joint_positions=[target for target, _ in servos.values()],
                                                  joint_indices=[index for _, index in servos.values()]))
            joint_positions = robot.get_joint_positions()
            try:            # the drive's measured joint effort (Nm), for the log
                efforts = robot.get_measured_joint_efforts()
            except Exception:
                efforts = None
            state['flippers'] = {joint: (round(target, 3), round(float(joint_positions[index]), 3))
                                 + (() if efforts is None else (round(float(efforts[index]), 1),))
                                 for joint, (target, index) in servos.items()}
            # Every step while a flipper is over 0.5 rad from its target: the drive target the
            # articulation holds, angle, rate and effort. A back-driven rear flipper read 2-7 Nm
            # at 1.3 rad of error where the servo law asks for its 40 Nm cap (2026-12-08).
            far = [joint for joint, (target, index) in servos.items()
                   if abs(target - float(joint_positions[index])) > .5]
            if far and state.setdefault('far_lines', 0) < 600:
                state['far_lines'] += 1
                try:
                    applied = robot.get_applied_action().joint_positions
                    rates = robot.get_joint_velocities()
                    _emit({"event": "log", "msg": "Tracks: flipper far %s" % {
                        joint: (round(servos[joint][0], 3), round(float(applied[servos[joint][1]]), 3),
                                round(float(joint_positions[servos[joint][1]]), 3),
                                round(float(rates[servos[joint][1]]), 3),
                                None if efforts is None else round(float(efforts[servos[joint][1]]), 1))
                        for joint in far}})
                except Exception as exc:
                    _emit({"event": "log", "msg": "Tracks: flipper far log failed: %r" % (exc,)})
        position = np.asarray(position, dtype=float)
        linear = (np.zeros(3) if state['previous'] is None else (position - state['previous']) / dt)
        state['previous'] = position
        # The angular rate also from the pose change over the step, as the
        # linear velocity. PhysX's reported rate carries contact jitter
        # (-0.05 to -0.25 rad/s about x on a hull at rest against a riser);
        # through the lever arms it became load-correlated slip, and the
        # traction integral wound up to full push with a zero command: the
        # hull kept rearing to 1.26 rad after the tilt stop (2026-12-07).
        hull_now = rotation(quat)
        if state.get('previous_hull') is None:
            omega = np.asarray(angular, dtype=float)
        else:
            delta = hull_now @ state['previous_hull'].T
            angle = math.acos(max(-1.0, min(1.0, (float(np.trace(delta)) - 1.0) / 2.0)))
            axis = np.array([delta[2, 1] - delta[1, 2], delta[0, 2] - delta[2, 0], delta[1, 0] - delta[0, 1]])
            scale = 0.5 if angle < 1e-6 else angle / (2.0 * math.sin(angle))
            omega = axis * scale / dt
        state['previous_hull'] = hull_now
        drive.velocity = [float(twist[0]), float(twist[1])]
        headers, data = simulation.get_contact_report()
        sides_rows, normals, loads, points, names = [], [], [], [], []
        for header in headers:
            a0, a1 = int(header.actor0), int(header.actor1)
            if a0 in track_ids and a1 not in robot_bodies:
                own, sign = a0, 1.0          # PhysX normals point from the second actor to the first
            elif a1 in track_ids and a0 not in robot_bodies:
                own, sign = a1, -1.0
            else:
                continue
            for item in data[header.contact_data_offset:header.contact_data_offset + header.num_contact_data]:
                normal = np.array([item.normal[0], item.normal[1], item.normal[2]], dtype=float) * sign
                impulse = np.array([item.impulse[0], item.impulse[1], item.impulse[2]], dtype=float)
                load = abs(float(impulse @ normal)) / dt
                if load <= 0.0:
                    continue
                sides_rows.append(sides[track_ids[own]])
                normals.append(normal)
                loads.append(load)
                points.append([item.position[0], item.position[1], item.position[2]])
                names.append(track_ids[own])
        if not loads:
            drive.forces([], np.zeros((0, 3)), [], np.zeros((0, 3)), np.zeros(3), dt)
            state['report'] = dict(contacts=0, normal_N=0.0)
            return
        points = np.asarray(points)
        velocities = linear + np.cross(omega, points - position)
        hull = hull_now
        # Contacts take the hull's rigid motion only. A term for the flipper's own
        # joint rate (2026-12-07) was needed only while the importer bounded the
        # flipper joints at 0.3 rad/s; without that bound it kicked the hull's yaw
        # at each riser, and the flight and up-and-over climbs stopped (2026-12-08).
        forces = drive.forces(sides_rows, np.asarray(normals), loads, velocities, hull[:, 1], dt,
                              points, position, hull[:, 2], names, masses)
        for name, point, force in zip(names, points, forces):
            simulation.apply_force_at_pos(stage_id, PhysicsSchemaTools.sdfPathToInt(bodies[name].GetPath()),
                                          carb.Float3(*(float(v) for v in force)),
                                          carb.Float3(*(float(v) for v in point)), "Force")
        state['report'] = dict(contacts=len(loads), normal_N=round(float(sum(loads)), 1))
        state['steps'] = state.get('steps', 0) + 1
        if state['steps'] % max(1, int(round(0.5 / dt))) == 0:
            # Belt load against the weight: a deficit is load carried elsewhere (hull, flippers' rims).
            # The net belt force (world x, y, z), traction bias and twist show what drives a stopped hull.
            total = forces.sum(axis=0)
            # Velocities behind the slip: the hull origin's (pose difference), PhysX's root velocity, the
            # angular rate and the load-weighted contact velocity along the hull's forward axis.
            forward = hull[:, 0]
            along = float(np.dot(np.asarray(loads), velocities @ forward) / max(sum(loads), 1e-9))
            _emit({"event": "log", "msg": "Tracks: %d contacts, %.1f N on the belts, weight %.1f N, belt force %.1f N (%.1f, %.1f, %.1f); bias %s; twist %s; v_origin %s; v_physx %s; omega %s; contact v along %.3f; flippers (target, angle[, effort Nm]) %s" % (
                len(loads), sum(loads), 9.81 * float(tracks['mass']), float(np.linalg.norm(total)),
                float(total[0]), float(total[1]), float(total[2]),
                {k: round(float(v), 3) for k, v in drive.bias.items()}, [round(float(v), 3) for v in twist],
                [round(float(v), 3) for v in linear],
                None if physx_linear is None else [round(float(v), 3) for v in physx_linear],
                [round(float(v), 3) for v in omega], along, state.get('flippers'))})

    step.report = lambda: state['report']
    _emit({"event": "log", "msg": "Tracks: contact-force law on %s" % sorted(bodies)})
    return step


def _traced_link_prims(stage, names):
    """{name: prim} for the first prim of each traced link name (the importer keeps link names)."""
    wanted, found = set(names), {}
    for prim in stage.Traverse():
        if prim.GetName() in wanted and prim.GetName() not in found:
            found[prim.GetName()] = prim
    return found


def _link_world_poses(prims):
    """{name: [x, y, z, qw, qx, qy, qz]} world poses of traced link prims."""
    from pxr import Usd, UsdGeom
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    poses = {}
    for name, prim in prims.items():
        matrix = cache.GetLocalToWorldTransform(prim)
        t = matrix.ExtractTranslation()
        q = matrix.ExtractRotationQuat()
        poses[name] = [float(t[0]), float(t[1]), float(t[2]), float(q.GetReal())] + [float(v) for v in q.GetImaginary()]
    return poses


def _free_body_poses(bodies):
    """{name: [x, y, z, qw, qx, qy, qz]} for /simulation/free_bodies."""
    poses = {}
    for name, body in bodies.items():
        try:
            position, orientation = body.get_world_pose()
        except Exception:
            continue
        poses[name] = [float(v) for v in position] + [float(v) for v in orientation]
    return poses


def _add_world_shapes(stage, shapes):
    """Create static collision prims from the spawner's world shapes.

    The ROS-side spawner parses the SDF world (robot_lab_utils.sdf_world)
    and hands over backend-neutral records, so primitives, the full pose
    chain and model:// includes are honoured without ROS in this
    interpreter.  Each prim carries translate -> orient -> scale ops.
    """
    import re
    from pxr import Gf, UsdGeom, UsdPhysics

    counts = {}
    for index, shape in enumerate(shapes):
        kind = shape.get("type")
        size = [float(v) for v in (shape.get("size") or [])]
        name = re.sub(r"[^A-Za-z0-9_]", "_",
                      "%s_%s_%d" % (shape.get("model", "map"),
                                    "terrain" if shape.get("source_geometry") == "heightmap" else kind, index))
        path = "/World/map/%s" % name
        scale = Gf.Vec3f(1.0, 1.0, 1.0)
        if kind == "box":
            prim = UsdGeom.Cube.Define(stage, path)
            prim.CreateSizeAttr(1.0)  # unit cube scaled to full extents
            scale = Gf.Vec3f(*[max(v, 1e-6) for v in (size + [1.0] * 3)[:3]])
        elif kind == "plane":
            prim = UsdGeom.Cube.Define(stage, path)
            prim.CreateSizeAttr(1.0)  # a slab keeps the plane's pose/extent
            full = (size + [100.0, 100.0])[:2]
            scale = Gf.Vec3f(max(full[0], 1e-6), max(full[1], 1e-6), PLANE_SLAB_THICKNESS_M)
        elif kind == "sphere":
            prim = UsdGeom.Sphere.Define(stage, path)
            prim.CreateRadiusAttr((size + [0.5])[0])
        elif kind == "cylinder":
            prim = UsdGeom.Cylinder.Define(stage, path)
            radius, height = (size + [0.5, 1.0])[:2]
            prim.CreateRadiusAttr(radius)
            prim.CreateHeightAttr(height)
            prim.CreateAxisAttr("Z")
        elif kind == "textured_mesh":
            prim = _textured_mesh_prim(stage, path, shape)
            if prim is None:
                continue
        elif kind == "mesh":
            verts, tris = _load_stl(shape.get("mesh", ""))
            if not verts:
                _emit({"event": "log",
                       "msg": "World mesh has no vertices: %s" % shape.get("mesh")})
                continue
            tris, dropped = _off_ground_plane(verts, tris, shape)
            if dropped:
                _emit({"event": "log", "msg": "World mesh %s: %d floor triangle(s) on z=0 left "
                       "to the ground plane" % (os.path.basename(shape.get("mesh", "")), dropped)})
            if not tris:
                continue
            prim = UsdGeom.Mesh.Define(stage, path)
            prim.CreateDoubleSidedAttr(True)
            prim.CreatePointsAttr([Gf.Vec3f(*v) for v in verts])
            prim.CreateFaceVertexCountsAttr([3] * len(tris))
            prim.CreateFaceVertexIndicesAttr([i for tri in tris for i in tri])
            scale = Gf.Vec3f(*[float(v) for v in
                               (shape.get("scale") or [1.0, 1.0, 1.0])[:3]])
        else:
            continue
        position = [float(v) for v in (shape.get("position") or [0, 0, 0])[:3]]
        w, x, y, z = [float(v) for v in
                      (shape.get("orientation") or [1, 0, 0, 0])[:4]]
        if kind == "plane":
            # The slab's top face is the plane: half its thickness below the
            # surface along the normal (local +z).
            normal = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
            position = [p - n * PLANE_SLAB_THICKNESS_M / 2.0 for p, n in zip(position, normal)]
        prim.AddTranslateOp().Set(Gf.Vec3d(*position))
        prim.AddOrientOp().Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))
        prim.AddScaleOp().Set(scale)
        if kind == "textured_mesh":
            counts[kind] = counts.get(kind, 0) + 1
            continue   # drawn only
        if shape.get("hidden"):
            # Collides and reflects the lidar's rays; drawn by its visuals.
            UsdGeom.Imageable(prim.GetPrim()).MakeInvisible()
        UsdPhysics.CollisionAPI.Apply(prim.GetPrim())
        if kind == "mesh":
            UsdPhysics.MeshCollisionAPI.Apply(prim.GetPrim()).CreateApproximationAttr("none")
        friction = _terrain_friction(shape)
        if friction is not None:
            _bind_terrain_friction(stage, prim.GetPrim(), friction)
            _emit({"event": "log", "msg": "Terrain %s: declared friction %g" % (path, friction)})
        counts[kind] = counts.get(kind, 0) + 1
    _emit({"event": "log",
           "msg": "World shapes created: %s" % (
               ", ".join("%d %s" % (n, k) for k, n in sorted(counts.items()))
               or "none")})
    return counts


def _run_stage(app, reader, cfg, state):
    import isaacsim.core.utils.stage as stage_utils
    from isaacsim.core.api import World

    dt = 1.0 / max(float(cfg.get("physics_rate", 60.0)), 1.0)

    _emit({"event": "log", "msg": "Config received: world_path=%r world_stage=%r" % (cfg.get("world_path"), cfg.get("world_stage"))})

    if cfg.get("world_stage") and os.path.isfile(cfg["world_stage"]):
        _emit({"event": "log", "msg": "Opening USD stage: %s" % cfg["world_stage"]})
        stage_utils.open_stage(cfg["world_stage"])
    else:
        stage_utils.create_new_stage()
        if cfg.get("world_shapes") is not None:
            _add_world_shapes(stage_utils.get_current_stage(),
                              cfg["world_shapes"])
        elif cfg.get("world_path") and os.path.isfile(cfg["world_path"]):
            # Fallback when the spawner could not pre-parse the world.
            _emit({"event": "log", "msg": "Loading SDF world: %s" % cfg["world_path"]})
            _add_sdf_meshes(stage_utils.get_current_stage(), cfg["world_path"])
        else:
            _emit({"event": "log", "msg": "No world_path or file not found: %r" % cfg.get("world_path")})

    world = World(physics_dt=dt, stage_units_in_meters=1.0)
    if cfg.get('gait_probes'):
        world.get_physics_context().set_enable_scene_query_support(True)
    try:
        # A water world has its own seabed: a plane at z 0 would be a solid lid on
        # the shore world's water surface (as on PyBullet, 2026-11-21).
        if not cfg.get('amphibious'):
            world.scene.add_ground_plane()
    except Exception:
        pass
    free_bodies = _add_free_bodies(world, cfg.get("free_bodies") or [])
    actors = _add_actors(world, cfg.get("world_path") or "")
    grip_contacts = None
    if cfg.get("ground_material"):
        floors = _apply_ground_material(stage_utils.get_current_stage(), cfg["ground_material"])
        _emit({"event": "log", "msg": "Ground material %s on %d floor prims"
               % (cfg["ground_material"], floors)})
    try:
        lights = _ensure_lighting(stage_utils.get_current_stage())
        if lights:
            _emit({"event": "log", "msg": "Default lighting added: %s" % lights})
    except Exception as exc:
        _emit({"event": "log", "msg": "Lighting not added: %s" % exc})

    try:
        from isaacsim.asset.importer.urdf import URDFImporterConfig, URDFImporter
    except ImportError:
        URDFImporter = URDFImporterConfig = None

    robot_name = cfg.get("robot_name", "bumperbot")
    prim_path = "/World/%s" % robot_name

    robot_free = bool(cfg.get("robot_free")) or not cfg.get("urdf_file")
    root_prim = None
    fixed_base = False
    if not robot_free:
        # A URDF anchored to its own 'world' link is a fixed-base arm.
        from robot_lab_utils.urdf_base import fixed_to_world
        with open(cfg["urdf_file"]) as handle:
            fixed_base = fixed_to_world(handle.read())
        prim = None
        if URDFImporter is not None:
            # isaacsim 6.0 API: URDFImporter -> generated USD -> stage reference.
            try:
                imp_cfg = URDFImporterConfig(urdf_path=cfg["urdf_file"])
                imp_cfg.merge_fixed_joints = False
                imp_cfg.fix_base = fixed_base
                imp_cfg.collision_from_visuals = bool(
                    cfg.get("collision_from_visuals", False))
                imp_cfg.joint_drive_type = "force"
                usd_path = URDFImporter(imp_cfg).import_urdf()
                prim = stage_utils.add_reference_to_stage(usd_path, "/World")
            except Exception as exc:
                # The legacy fallback's own error hides this one (an unnamed
                # Stretch material surfaced only as an ImportConfig error).
                _emit({"event": "log", "msg": "URDF importer failed, trying the legacy importer: %r" % exc})
                prim = None
        if prim is None:
            # Legacy importer path (4.x/5.x style bindings).
            try:
                from isaacsim.asset.importer.urdf.impl import _urdf
            except ImportError:
                from omni.isaac.urdf import _urdf
            cfg_impl = _urdf.ImportConfig()
            cfg_impl.merge_fixed_joints = False
            cfg_impl.fix_base = fixed_base
            cfg_impl.import_inertia_tensor = True
            prim = _urdf.import_urdf(cfg_impl, cfg["urdf_file"],
                                     prim_path=prim_path)
        if prim is None:
            raise RuntimeError("URDF import failed (%s)" % cfg["urdf_file"])

    # Resolve the exact robot root: prefer /World/<robot_name>, else the
    # first child of /World carrying a PhysX ArticulationRoot API.
    from pxr import Usd, UsdPhysics
    stage_obj = stage_utils.get_current_stage()
    scan = None
    camera = None
    wrist, wrist_rendering = None, False
    robot = None
    dof_names = []
    gait_observation=None
    if not robot_free:
        root_prim = prim
        cand = stage_obj.GetPrimAtPath("/World/%s" % robot_name)
        if cand and cand.IsValid():
            root_prim = cand
        else:
            for cand_prim in Usd.PrimRange(stage_obj.GetPrimAtPath("/World")):
                if cand_prim.IsValid() and UsdPhysics.ArticulationRootAPI(cand_prim):
                    root_prim = cand_prim
                    break
        _emit({"event": "debug_prim", "path": str(prim.GetPath()),
               "root": str(root_prim.GetPath())})

    if not robot_free:
        # Author velocity drives on the wheel joints before the world reset, so
        # PhysX parses them with the articulation.
        spring_joints = _author_passive_springs(stage_obj, cfg.get('joint_springs', {}))
        if spring_joints:
            _emit({'event': 'log', 'msg': 'Original passive springs: '+str(spring_joints)})
        driven = _author_wheel_velocity_drives(
            stage_obj, [cfg.get("left_wheel_joint", ""),
                        cfg.get("right_wheel_joint", "")]
            + list(cfg.get("drive_wheel_joints", [])))
        _emit({"event": "log",
               "msg": "Wheel velocity drives: %s" % (driven or "none found")})
        if cfg.get('source_wheel_losses'):
            loss_contract = _author_source_wheel_losses(stage_obj, cfg['source_wheel_losses'])
            _emit({'event': 'log', 'msg': 'Source wheel torque losses: '+str(loss_contract)})
        if cfg.get('park_wheels'):
            iterations = _set_solver_iterations(root_prim, 32, 8)
            _emit({'event': 'log', 'msg': 'Parked wheel solver iterations: %s' % (iterations,)})
        if cfg.get('source_link_friction'):
            friction_bound = _apply_source_link_friction(
                stage_obj, cfg['source_link_friction'], _urdf_moving_links(cfg['urdf_file']))
            _emit({'event': 'log', 'msg': 'Source collider friction (min combine): '+str(friction_bound)})
        steered = _author_steer_position_drives(
            stage_obj, cfg.get("drive_steer_joints", []),
            max_force=cfg.get("drive_steer_force_limit", 10.0))
        if steered:
            _emit({"event": "log", "msg": "Steering position drives: %s" % steered})
        rollers = _relax_roller_drives(stage_obj)
        if rollers:
            _emit({"event": "log", "msg": "Free roller joints: %d" % len(rollers)})
            tuned, iterations = _tune_roller_contacts(stage_obj, root_prim)
            _emit({"event": "log", "msg": "Roller contacts: %d collision prims at a 2 mm "
                   "contact offset; solver iterations %s" % (tuned, iterations)})
        joint_pd = cfg.get("joint_pd") or None
        passive_couplings = cfg.get('articulation_passive_couplings', {})
        articulation_joints = {name: spec for name, spec in cfg.get('articulation_joints', {}).items()
                               if name not in passive_couplings}
        if articulation_joints:
            _author_articulation_drives(stage_obj, articulation_joints, cfg.get('articulation_armature') or {})
            if passive_couplings:
                followers = _author_passive_rotary_couplings(stage_obj, passive_couplings, dt)
                _emit({'event': 'log', 'msg': 'Passive rotary joint followers: '+str(followers)})
            if cfg.get('articulation_mimic_couplings'):
                followers = _author_passive_rotary_couplings(stage_obj, cfg['articulation_mimic_couplings'], dt, keep_drive=True)
                _emit({'event': 'log', 'msg': 'Driven rotary joint followers with a mimic: '+str(followers)})
            if free_bodies and cfg.get('grip_contact_geoms'):
                from grip_contacts import GripContacts, pad_colliders
                pads = pad_colliders(stage_obj, root_prim, cfg['urdf_file'], cfg['grip_contact_geoms'], _load_stl)
                grip_contacts = GripContacts(stage_obj, pads, {name: body.prim_path for name, body in free_bodies.items()}, dt)
                _emit({'event': 'log', 'msg': 'PhysX named grip pad contacts: '+str(pads)})
            if cfg.get('articulation_symmetric_grip'):
                linked = _author_symmetric_grip(stage_obj, cfg['articulation_symmetric_grip'], dt)
                _emit({'event': 'log', 'msg': 'Compliant symmetric grip: '+linked})
            passive = _author_passive_caster_drives(stage_obj, cfg.get('passive_casters', {}))
            _emit({'event': 'log', 'msg': 'Passive caster bearing joints: '+str(passive)})
        if joint_pd:
            armature = float(cfg.get("pd_joint_armature") or 0.0)
            explicit = str(cfg.get("pd_actuator") or "implicit") == "dc_motor"
            pd_joints = _author_joint_pd_drives(stage_obj, joint_pd, armature, explicit)
            _emit({"event": "log", "msg": "Policy PD drives (physics %.0f Hz, armature %g, %s): %s"
                   % (1.0 / dt, armature, "explicit DC motor" if explicit else "implicit", pd_joints)})

        from isaacsim.core.api.robots import Robot
        orn = _spawn_quaternion(cfg)
        robot = Robot(
            prim_path=str(root_prim.GetPath()), name=robot_name,
            position=(float(cfg.get("spawn_x", 0.0)),
                      float(cfg.get("spawn_y", 0.0)),
                      float(cfg.get("spawn_z", 0.0))),
            orientation=orn,
        )
        # The deprecated core API only initializes the PhysX articulation for
        # objects registered in the world scene.
        try:
            world.scene.add(robot)
        except Exception:
            pass
        if cfg.get('gait_probes'):
            from gait_observation import GaitObservation
            gait_observation=GaitObservation(stage_obj,str(root_prim.GetPath()),world,cfg['gait_probes'],cfg['gait_terrain_helper'])
        if actors and not cfg.get('actor_collisions'):
            _filter_actor_contacts(actors, str(root_prim.GetPath()))
        if cfg.get('tracks'):
            _author_track_contacts(stage_obj, cfg)
        if cfg.get('amphibious'):
            _emit({"event": "log", "msg": "Amphibious implicit drives: %s" % _author_amphibious_joints(stage_obj)})
        world.reset()
        if gait_observation:gait_observation.initialize()

        # Give the articulation a moment to initialize, then read the DOFs.
        try:
            robot.initialize()
        except Exception:
            pass
        try:
            dof_names = list(robot.dof_names)
        except Exception:
            dof_names = []
        # PhysX reports/moves the root rigid body, not necessarily the URDF
        # root frame selected in the GUI. Apply its fixed offset after the
        # importer has identified that body; preserve it for world.reset().
        spawn_position, spawn_orientation = _spawn_body_pose(
            cfg, _articulation_root_body(robot))
        robot.set_world_pose(position=spawn_position, orientation=spawn_orientation)
        robot.set_default_state(position=spawn_position, orientation=spawn_orientation)
        robot.set_linear_velocity([0.0, 0.0, 0.0])
        robot.set_angular_velocity([0.0, 0.0, 0.0])
        if joint_pd:
            _place_joint_pd_defaults(robot, dof_names, joint_pd)
            reader.joint_targets = joint_pd_targets(joint_pd)
        if gait_observation and cfg.get('gait_floor_reference'):
            # Scene queries need the application/physics synchronization
            # after imported collision cooking, before initial support rays.
            # Do it with the feet in the air: a spawn height a little inside
            # the relief would otherwise push the legs apart before they are
            # measured. The robot falls 4 cm meanwhile; placement undoes both.
            x,y,z=spawn_position
            robot.set_world_pose(position=[x,y,z+.10],orientation=spawn_orientation)
            for _ in range(5):world.step(render=True)
            gait_observation.align_initial(robot,float(cfg['gait_floor_reference']))
            robot.set_linear_velocity([0.0, 0.0, 0.0])
            robot.set_angular_velocity([0.0, 0.0, 0.0])
        if articulation_joints:
            _place_articulation_spawn(robot, dof_names, cfg.get('articulation_spawn_positions') or {})
            reader.joint_targets = _measured_articulation_hold(robot, dof_names, articulation_joints)
            reader.targets_received_at = time.monotonic()
    else:
        joint_pd = None
        articulation_joints, passive_couplings = {}, {}
        # Robot-free display: still step the world so the map renders; there
        # is simply no articulation to drive or report joints for.
        world.reset()
        _emit({"event": "ready", "dofs": [],
               "root_body": ""})
    lw = cfg.get("left_wheel_joint", "")
    rw = cfg.get("right_wheel_joint", "")
    lw_idx = dof_names.index(lw) if lw in dof_names else -1
    rw_idx = dof_names.index(rw) if rw in dof_names else -1
    if not robot_free:
        _emit({"event": "log", "msg": "Initial articulation pose %s; root body %s; URDF offset %s" % (
            robot.get_world_pose(), _articulation_root_body(robot),
            cfg.get("root_offsets", {}).get(_articulation_root_body(robot)))})
        _emit({"event": "ready", "dofs": dof_names,
               "root_body": _articulation_root_body(robot)})

    deck_belt = _deck_belt(stage_obj, cfg, dof_names) if not robot_free and cfg.get("belt") else None
    track_belts = (_track_forces(stage_obj, cfg, dt, robot, dof_names)
                   if not robot_free and cfg.get("tracks") else None)
    amphibious, amphibious_drive = ((_amphibious_plant(stage_obj, cfg, robot, dof_names))
                                    if not robot_free and cfg.get("amphibious") else (None, None))
    traced_links = (_traced_link_prims(stage_obj, cfg.get("trace_links") or [])
                    if not robot_free and cfg.get("trace_links") else {})
    if cfg.get("trace_links"):
        _emit({"event": "log", "msg": "Traced links %s (missing %s)" % (
            sorted(traced_links), sorted(set(cfg["trace_links"]) - set(traced_links)))})
    if not robot_free:
        try:
            scan = _prepare_scan(cfg, dt, robot, stage_obj)
        except Exception as exc:
            scan = None
            _emit({"event": "log", "msg": "Scan unavailable: %s" % exc})
        try:
            camera = _prepare_camera(cfg, dt, robot, stage_obj)
        except Exception as exc:
            camera = None
            _emit({"event": "log", "msg": "RGB-D camera unavailable: %s" % exc})
        if camera is not None and cfg.get('wrist_camera'):
            try:
                wrist = _prepare_camera(cfg, dt, robot, stage_obj, 'wrist_camera', 'robot_lab_wrist_rgbd')
            except Exception as exc:
                _emit({"event": "log", "msg": "Wrist RGB-D camera unavailable: %s" % exc})
            else:
                # Rendered only while the spawner reports subscribers.
                wrist_rendering = _set_camera_updates(wrist, False)

    wheel_radius = float(cfg.get("wheel_radius", 0.033))
    wheel_separation = float(cfg.get("wheel_separation", 0.17))
    action_error_reported = False
    sim_step = 0
    gait_observed_at=-math.inf
    headless = not bool(cfg.get('gui', False)) or not os.environ.get('DISPLAY')
    on_demand = bool((cfg.get('camera') or {}).get('on_demand'))
    idle_every = max(1, int(round((.5 if on_demand and camera is not None else .1)/dt)))
    render_every = camera['every'] if camera is not None else idle_every
    render_subframes = max(1, int(cfg.get('render_subframes') or 1)) if camera is not None else 1
    if render_subframes > 1:
        _emit({'event': 'log', 'msg': 'Camera frames rendered %d times each' % render_subframes})
    if headless:
        _emit({'event': 'log', 'msg': 'Headless rendering every %d physics steps%s; '
               'physics dt remains %.6f s' % (render_every, ' while the camera is requested' if on_demand else '', dt)})
    # Display hold: freeze joints at spawn so passive visualization of
    # legged/humanoid robots stays stable instead of collapsing under
    # gravity (the RViz "jump like crazy").  'true' always holds; 'auto'
    # holds only when there are no drive joints (the display case).
    hold_mode = str(cfg.get("hold_position", "auto") or "auto").lower()
    hold_joints = (hold_mode == "true") or (hold_mode == "auto" and lw_idx < 0 and rw_idx < 0)
    dc_motor = None
    if joint_pd:
        # The policy's PD drives hold the stance; a pose hold would override
        # every target it sends.
        hold_joints = False
        if str(cfg.get("pd_actuator") or "implicit") == "dc_motor" and robot is not None:
            dc_motor = _dc_motor_joints(stage_utils.get_current_stage(), joint_pd, dof_names)
            _emit({"event": "log", "msg": "DC motor PD on %d joints (velocity limits %s rad/s)"
                   % (len(dc_motor), sorted({round(j[5], 2) for j in dc_motor}))})
    if articulation_joints:
        hold_joints = False  # articulated servos hold selected joints; casters stay free
    perturb = None if robot_free else _prepare_perturbation(cfg, robot, stage_utils.get_current_stage())
    articulation_watchdog_hold = None
    parking = ParkedWheelHold(cfg['drive_wheel_joints'], dof_names) if cfg.get('park_wheels') else None
    hold_pose = None
    if hold_joints and not robot_free and robot is not None:
        try:
            hold_pose = [float(v) for v in robot.get_joint_positions()]
            # Hold with stiff position targets each tick.
            from isaacsim.core.utils.types import ArticulationAction as _HoldAction
            robot.apply_action(_HoldAction(joint_positions=list(hold_pose)))
        except Exception:
            hold_pose = None
            hold_joints = False
    while state["running"] and not reader.stop and app.is_running():
        if reader.reset_requested:
            reader.reset_requested = False
            try:
                world.reset()
                if gait_observation:gait_observation.initialize()
            except Exception as exc:
                _emit({"event": "log", "msg": "Reset failed: %s" % exc})
                _emit({'event': 'reset_done', 'error': str(exc)})
            else:
                reader.cmd = (0.0, 0.0)
                articulation_watchdog_hold = None
                if parking:
                    parking.anchor = None
                if amphibious_drive is not None:
                    amphibious_drive.reset()
                if joint_pd and robot is not None:
                    # Back to the policy's standing pose, not zero angles.
                    _place_joint_pd_defaults(robot, dof_names, joint_pd)
                    reader.joint_targets = joint_pd_targets(joint_pd)
                elif reader.joint_targets is not None:
                    reader.joint_targets = {kind: {name: 0.0 for name in values}
                        for kind, values in reader.joint_targets.items()}
                if articulation_joints and robot is not None:
                    _place_articulation_spawn(robot, dof_names, cfg.get('articulation_spawn_positions') or {})
                    reader.joint_targets = _measured_articulation_hold(robot, dof_names, articulation_joints)
                    reader.targets_received_at = time.monotonic()
                # The step counter keeps running so /clock never goes back.
                _emit({"event": "log",
                       "msg": "Reset applied: world returned to its initial state"})
                _emit({'event': 'reset_done'})
        linear, angular = reader.cmd
        vl, vr = _wheel_velocities(linear, angular, wheel_radius,
                                   wheel_separation)
        if hold_joints and not robot_free and robot is not None and hold_pose is not None:
            # Re-assert the frozen spawn pose instead of stepping physics
            # freely; drive joints still follow /cmd_vel below.
            try:
                from isaacsim.core.utils.types import ArticulationAction
                robot.apply_action(
                    ArticulationAction(joint_positions=list(hold_pose)))
            except Exception:
                pass
        targets = reader.joint_targets
        if articulation_joints and robot is not None:
            if time.monotonic()-reader.targets_received_at > .5:
                if articulation_watchdog_hold is None:
                    articulation_watchdog_hold = _measured_articulation_hold(robot, dof_names, articulation_joints)
                # Stop every wheel and the roller while holding measured lift/slide.
                targets = {'position': dict(articulation_watchdog_hold['position']),
                           'velocity': {name: 0. for name in cfg.get('drive_wheel_joints', [])},
                           'effort': dict((reader.joint_targets or {}).get('effort') or {})}
                targets['velocity'].update(articulation_watchdog_hold['velocity'])
            else:
                articulation_watchdog_hold = None
            if parking:
                if articulation_watchdog_hold is None:
                    targets = parking.apply(robot, targets)
                else:
                    parking.anchor = None
        if dc_motor and targets is not None and robot is not None:
            # Explicit PD through the motors' torque-speed limits, every
            # physics step; the position targets stop at this torque.
            import numpy as np
            positions = robot.get_joint_positions()
            velocities = robot.get_joint_velocities()
            wanted = targets.get("position") or {}
            robot.set_joint_efforts(
                np.array([dc_motor_effort(kp, kd, limit, vlim, float(wanted.get(name, default)),
                                          float(positions[i]), float(velocities[i]))
                          for name, i, kp, kd, limit, vlim, default in dc_motor]),
                joint_indices=np.array([joint[1] for joint in dc_motor]))
            targets = dict(targets, position={name: value for name, value in wanted.items()
                                              if name not in {joint[0] for joint in dc_motor}})
        if targets is not None and robot is not None and not robot_free:
            # A car: per-joint wheel rates and steering angles computed on
            # the ROS side (robot_lab_utils.drive_kinematics).
            try:
                from isaacsim.core.utils.types import ArticulationAction
                if articulation_joints:
                    _apply_articulation_effort_budget(
                        robot, dof_names, articulation_joints, targets.get('effort') or {},
                        native_gravity=bool(cfg.get('articulation_native_gravity', False)))
                for kind in ("velocity", "position"):
                    pairs = [(dof_names.index(name), float(value))
                             for name, value in (targets.get(kind) or {}).items()
                             if name in dof_names and name not in passive_couplings]
                    if not pairs:
                        continue
                    idx = [i for i, _ in pairs]
                    values = [v for _, v in pairs]
                    if kind == "velocity":
                        robot.apply_action(ArticulationAction(
                            joint_velocities=values, joint_indices=idx))
                    else:
                        robot.apply_action(ArticulationAction(
                            joint_positions=values, joint_indices=idx))
                # Feedforward joint forces on top of the drives (an
                # articulation's gravity load); they persist until replaced.
                pairs = [(dof_names.index(name), float(value))
                         for name, value in (targets.get("effort") or {}).items()
                         if name in dof_names and not articulation_joints]
                if pairs:
                    import numpy as np
                    robot.set_joint_efforts(np.array([v for _, v in pairs]),
                                            joint_indices=np.array([i for i, _ in pairs]))
            except Exception as exc:
                if articulation_joints and cfg.get('articulation_native_gravity', False):
                    raise RuntimeError('Native articulation gravity/control failed') from exc
                if not action_error_reported:
                    action_error_reported = True
                    _emit({"event": "log", "msg": "Drive command failed: %s" % exc})
        else:
            try:
                from isaacsim.core.utils.types import ArticulationAction
                idx, vels = [], []
                if lw_idx >= 0:
                    idx.append(lw_idx)
                    vels.append(vl)
                if rw_idx >= 0:
                    idx.append(rw_idx)
                    vels.append(vr)
                if idx and robot is not None:
                    robot.apply_action(
                        ArticulationAction(joint_velocities=vels,
                                           joint_indices=idx)
                    )
            except Exception as exc:
                # Reported once: a silently swallowed failure here is exactly how
                # a robot that never moves looks healthy in every other signal.
                if not action_error_reported:
                    action_error_reported = True
                    _emit({"event": "log",
                           "msg": "Wheel command failed: %s" % exc})

        if grip_contacts is not None:
            grip_contacts.begin_step()
        if actors:
            _move_actors(actors, sim_step * dt)
        if perturb is not None:
            perturb(sim_step * dt)
        camera_active = camera is not None and (not on_demand or reader.camera_demand)
        camera_due = camera_active and (sim_step + 1) % camera['every'] == 0
        wrist_due = False
        if wrist is not None:
            if wrist.get('switchable', True) and reader.wrist_camera_demand != wrist_rendering:
                wrist_rendering = _set_camera_updates(wrist, reader.wrist_camera_demand)
            wrist_due = reader.wrist_camera_demand and (sim_step + 1) % wrist['every'] == 0
        if headless:
            # Keep every physics/control step. Render only when a camera
            # sample is due (or periodically to service Kit without a camera).
            # render() disables Kit physics advancement, so this remains one
            # physical dt per loop, including loops with an image.
            # render_subframes > 1 renders the same pose again, so RTX's
            # temporal accumulation and anti-aliasing see more than one
            # sample of it before the annotators are read.
            world.step(render=False)
            if camera_due or wrist_due or (not camera_active and (sim_step + 1) % idle_every == 0):
                for _ in range(render_subframes if camera_due or wrist_due else 1):
                    world.render()
        else:
            world.step(render=True)
        sim_step += 1
        t = sim_step * dt

        q = None
        if robot_free or robot is None:
            # No articulation: still advance the clock so the world renders.
            q = None
            pos = [0.0, 0.0, 0.0]
            orn = [0.0, 0.0, 0.0, 1.0]
            lin = [0.0, 0.0, 0.0]
            ang = [0.0, 0.0, 0.0]
            jpos = []
            jvel = []
        else:
            try:
                pose = robot.get_world_pose()
                pos = [float(v) for v in pose[0]]
                q = [float(v) for v in pose[1]]
                orn = _ros_quat_from_isaac(q)  # events carry ROS (x, y, z, w)
                lin = [float(v) for v in robot.get_linear_velocity()]
                ang = [float(v) for v in robot.get_angular_velocity()]
                jpos = [float(v) for v in robot.get_joint_positions()]
                jvel = [float(v) for v in robot.get_joint_velocities()]
            except Exception:
                q = None
                pos = [0.0, 0.0, 0.0]
                orn = [0.0, 0.0, 0.0, 1.0]
                lin = [0.0, 0.0, 0.0]
                ang = [0.0, 0.0, 0.0]
                jpos = [0.0] * len(dof_names)
                jvel = [0.0] * len(dof_names)

        if deck_belt is not None and jvel:
            deck_belt(jvel)
        if track_belts is not None and q is not None:
            track_belts(reader.track_twist, pos, q, ang, reader.flipper_targets, physx_linear=lin)
        if amphibious is not None and q is not None:
            while reader.amphibious_cmd:
                command = reader.amphibious_cmd.pop(0)
                if command.get('wheels') is not None:
                    amphibious_drive.command_wheels(*(float(v) for v in command['wheels'][:4]), t)
                for joint, value in (command.get('thrust') or {}).items():
                    amphibious_drive.command_thrust(joint, float(value), t)
            hull = amphibious(t)
            if sim_step % max(1, int(round(.02 / dt))) == 0:
                # The plant state every event: the controller wants it within 0.6 s of wall time,
                # and Isaac can run well below real time.
                _emit(dict(event='amphibious', t=t, plant=amphibious_drive.plant_message(t), **hull))
        free_poses = None
        if free_bodies and sim_step % max(1, int(round(.1 / dt))) == 0:
            free_poses = _free_body_poses(free_bodies)
        if traced_links and sim_step % max(1, int(round(.25 / dt))) == 0:
            try:
                _emit({"event": "links", "t": t, "poses": _link_world_poses(traced_links)})
            except Exception as exc:
                _emit({"event": "log", "msg": "Link poses unavailable: %s" % exc})
                traced_links = {}
        _emit({"event": "state", "t": t, "pos": pos, "orn": orn,
               "lin": lin, "ang": ang, "jpos": jpos, "jvel": jvel,
               **({"free_bodies": free_poses} if free_poses else {}),
               **({'grip_contacts': grip_contacts.measure(t)} if grip_contacts is not None else {}),
               "runtime_debug_flags": dict(enabled=reader.enabled,terrain_enabled=reader.terrain_enabled,
                   operator_id=reader.operator_id) if reader else {}})
        if gait_observation and time.monotonic()-gait_observed_at>=.1:
            gait_observed_at=time.monotonic()
            _emit(dict(event='gait',contacts=gait_observation.contacts(t,dt),terrain=gait_observation.terrain(t)))

        if scan is not None and q is not None and sim_step % scan["every"] == 0:
            origin, yaw = _mounted_origin_and_yaw(pos, q, scan["offset"])
            try:
                ranges = _scan_ranges(scan["cast"], origin, yaw,
                                      scan["samples"], scan["range_min"],
                                      scan["range_max"], scan["ignored"])
            except Exception as exc:
                _emit({"event": "log",
                       "msg": "Scan disabled after raycast failure: %s" % exc})
                scan = None
            else:
                _emit({"event": "scan", "t": t, "ranges": ranges})

        if camera_due:
            try:
                frame = _encode_rgbd(camera["rgb"].get_data(),
                                     camera["depth"].get_data(),
                                     camera["width"], camera["height"],
                                     camera["far"])
            except Exception as exc:
                _emit({"event": "log",
                       "msg": "RGB-D camera disabled after read failure: %s" % exc})
                camera = None
            else:
                if frame is not None:
                    frame.update(event="rgbd", t=t)
                    _emit(frame)
        if wrist_due:
            try:
                frame = _encode_rgbd(wrist["rgb"].get_data(), wrist["depth"].get_data(),
                                     wrist["width"], wrist["height"], wrist["far"])
            except Exception as exc:
                _emit({"event": "log", "msg": "Wrist RGB-D camera disabled after read failure: %s" % exc})
                wrist = None
            else:
                if frame is not None:
                    frame.update(event="rgbd", camera="wrist", t=t)
                    _emit(frame)

    if grip_contacts is not None:
        grip_contacts.subscription = None
    state["running"] = False


if __name__ == "__main__":
    try:
        cfg = json.loads(sys.stdin.readline())
        run(cfg)
    except Exception as exc:  # report failures to the parent node
        if globals().get('cfg',{}).get('gait_probes'):
            import traceback
            _emit({'event':'log','msg':traceback.format_exc()[-4000:]})
        _emit({"event": "error", "message": str(exc)[:500]})
        try:
            sys.stdout.flush()
        except Exception:
            pass
        if _EVT_FILE is not None:
            try:
                _EVT_FILE.close()
            except Exception:
                pass
        sys.exit(1)
