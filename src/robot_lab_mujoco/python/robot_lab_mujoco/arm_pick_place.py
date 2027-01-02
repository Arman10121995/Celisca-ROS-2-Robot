"""Top-down pick-and-place planning for a fixed URDF arm (ROADMAP R5.7).

Backend-neutral: MuJoCo is used here only as a private kinematics and
collision engine. It holds the robot's URDF import (the bridges' own
``_build_mjcf_from_urdf``), the world's static primitives and one
mocap object. The live plant can be PyBullet, MuJoCo or Isaac. The node
(``robot_lab_bringup/scripts/urdf_pick_place.py``) executes the returned
joint waypoints through the shared articulation contract and judges grasp
and release from simulator truth. Nothing here commands or reads a plant.

Stages: open -> above the object -> down to the grasp -> close -> lift ->
over the support -> down to the place height -> open -> retreat up.

- Vertical moves are Cartesian straight lines: IK every ``CART_STEP_M`` along
  the line, each solve seeded from the previous one.
- The transfer is a joint-space segment. A profile can bound the hand's tilt
  on it (``carry_max_tilt_deg``) and ramp its speed (``carry_ramp_s``).
- Every sampled configuration is collision-checked, with the object attached
  to the tool after the grasp.
- Finger/object contacts are allowed while grasping or holding, and
  object/support contacts while the object rests or is set down. Everything
  else is a collision.
"""
from __future__ import annotations

import math
import time
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field, replace
from typing import Dict, List, Optional, Sequence

import numpy as np
from scipy.spatial.transform import Rotation

CART_STEP_M = 0.01          # spacing of IK solves along straight Cartesian moves
JOINT_STEP_RAD = 0.02       # collision samples along joint-space segments
POSITION_TOLERANCE_M = 0.002
ANGLE_TOLERANCE_RAD = 0.02
CONTACT_MARGIN_M = 0.002    # penetration below which a contact counts (dist < -margin)
CONTACT_DEPTH_EPSILON_M = 0.0001  # numeric tolerance when replaying the same held pair
# Routes that may not touch the object (the approach to the pre-grasp) keep
# every robot part this far from it. With penetration alone, TIAGo's 9 cm
# fingertips swept past the block within millimetres, and Isaac's tracking
# pushed it over (2026-11-18).
OBJECT_CLEARANCE_M = 0.015
CAP_FRACTION = 0.9           # of a joint's contract rate cap, when below the pacing rate
SEARCH_SECONDS = 15.0       # RRT-Connect budget when direct and via routes collide
GRASP_RAISE_STEP_M = 0.006


def _bounded(config, key, upper):
    value = config.get(key, 0.)
    if type(value) not in (int, float) or not 0. <= value <= upper:
        raise ValueError('%s must be within 0-%g' % (key, upper))
    return float(value)


def _couplings(config, arm_joints, finger_joints):
    leaders = set(arm_joints) | set(finger_joints)
    couplings = {}
    for follower, spec in dict(config).items():
        leader, multiplier = str(spec['joint']), float(spec.get('multiplier', 1.))
        if leader not in leaders or follower in leaders or not math.isfinite(multiplier) or multiplier == 0.:
            raise ValueError('A planned coupling follows one planned joint: ' + follower)
        couplings[str(follower)] = (leader, multiplier)
    return couplings


def _route_clearance(value):
    value = float(value)
    if not 0. <= value <= .1:
        raise ValueError('route_clearance_m must be within 0-0.1 m')
    return value


def _pad_reach(samples):
    samples = tuple(tuple(map(float, pair)) for pair in samples)
    if samples and (len(samples) < 2 or any(len(pair) != 2 or not all(map(math.isfinite, pair)) for pair in samples)
                    or any(a[0] >= b[0] for a, b in zip(samples, samples[1:]))):
        raise ValueError('pad_reach needs finite (gap, reach) samples with rising gaps')
    return samples


def _rotation_step(value):
    if value not in ('cross', 'exact'):
        raise ValueError("ik_rotation_step must be 'cross' or 'exact'")
    return value


@dataclass
class ArmSpec:
    """The arm's planning description (robot profile ``pick_place``)."""
    arm_joints: List[str]
    finger_joints: List[str]
    tool_body: str
    tcp_offset: Sequence[float] = (0.0, 0.0, 0.1034)
    finger_open: float = 0.04
    finger_closed: float = 0.0
    max_object_width: float = 0.075
    tool_yaw_offset: float = -math.pi / 4      # Panda: hand x axis is 45 deg from link8
    tcp_quat: Sequence[float] = (1., 0., 0., 0.)
    pad_geoms: Sequence[str] = ()
    aperture: Sequence[Sequence[float]] = ()
    min_object_width: float = 0.
    # IK rotation step: 'cross' (sin-like, every arm measured before 2026-11-20)
    # or 'exact' (full rotation vector; the F100 profile was developed on it).
    ik_rotation_step: str = 'cross'
    # Followers moved by a planned joint, {follower: (leader, multiplier)}:
    # a telescope's segments or a gripper's second finger (Stretch 3).
    couplings: Dict[str, Sequence[float]] = field(default_factory=dict)
    # Exclude robot body pairs that interpenetrate at the zero pose (nested
    # telescope tubes, a lift carriage around its mast), as the spawner does.
    exclude_rest_contacts: bool = False
    # Declared body pairs whose convex collision hulls always touch across
    # one joint (the Stretch wrist pitch link under its arm's end).
    exclude_contacts: Sequence[Sequence[str]] = ()
    # Links inside the convex hull of the welded base (both YuMi shoulders).
    exclude_base_contacts: Sequence[str] = ()
    # Distance moving robot parts keep from the scenery on free joint routes
    # (not on the straight descents to a grasp or place). The plant does not
    # track the straight joint line exactly: the Stretch 3's slow lift lags
    # while its wrist pitches down, and a 1.7 mm plan swept its fingers
    # through the pickup table (2026-12-19).
    route_clearance_m: float = 0.
    # Seconds in which a move with the object held reaches and leaves its full
    # speed; 0 starts and stops in one step. A hand that holds a part along a
    # line lets it turn at a sudden start (2F-140 on PyBullet, 2027-01-02).
    carry_ramp_s: float = 0.
    # How far the hand may lean from straight down while it carries the object
    # over the support; 0 leaves it free. Joint-space detours leaned it 23
    # degrees, and the part hung askew afterwards (same hand and date).
    carry_max_tilt_deg: float = 0.
    # (gap m, reach m) samples of fingers on a linkage, narrowest gap first:
    # how far beyond tcp_offset the pads stand at that gap. The Robotiq
    # 2F-85's pads advance 14 mm along the tool while they close.
    pad_reach: Sequence[Sequence[float]] = ()

    @classmethod
    def from_config(cls, config):
        return cls(arm_joints=list(config['arm_joints']), finger_joints=list(config['finger_joints']),
                   tool_body=str(config['tool_body']), tcp_offset=tuple(config.get('tcp_offset', (0., 0., .1034))),
                   finger_open=float(config.get('finger_open', .04)), finger_closed=float(config.get('finger_closed', 0.)),
                   max_object_width=float(config.get('max_object_width', .075)),
                   tool_yaw_offset=float(config.get('tool_yaw_offset', -math.pi / 4)),
                   tcp_quat=tuple(config.get('tcp_quat', (1., 0., 0., 0.))),
                   pad_geoms=tuple(config.get('pad_geoms', ())),
                   min_object_width=float(config.get('min_object_width', 0.)),
                   ik_rotation_step=_rotation_step(config.get('ik_rotation_step', 'cross')),
                   couplings=_couplings(config.get('couplings', {}), config['arm_joints'], config['finger_joints']),
                   exclude_rest_contacts=bool(config.get('exclude_rest_contacts', False)),
                   exclude_contacts=tuple(tuple(map(str, pair)) for pair in config.get('exclude_contacts', ())),
                   exclude_base_contacts=tuple(map(str, config.get('exclude_base_contacts', ()))),
                   route_clearance_m=_route_clearance(config.get('route_clearance_m', 0.)),
                   carry_ramp_s=_bounded(config, 'carry_ramp_s', 1.),
                   carry_max_tilt_deg=_bounded(config, 'carry_max_tilt_deg', 45.),
                   pad_reach=_pad_reach(config.get('pad_reach', ())))

    def reach_at(self, width):
        """Pad travel along the tool beyond ``tcp_offset`` when holding ``width``."""
        if not self.pad_reach:
            return 0.
        return float(np.interp(width, *zip(*self.pad_reach)))

    def closing_targets(self, width, squeeze=.004):
        """Position-servo references. F100 targets a small calibrated squeeze."""
        if not self.aperture:
            angle = self.finger_closed
        else:
            from robot_lab_utils.urdf_articulation import grip_aperture_interpolate
            angle = grip_aperture_interpolate(max(0., width-squeeze), self.aperture, by_gap=True)
        return dict.fromkeys(self.finger_joints, angle)


@dataclass
class Box:
    name: str
    position: Sequence[float]
    quaternion: Sequence[float]      # w, x, y, z
    size: Sequence[float]            # full extents (a cylinder: diameter, diameter, length)
    shape: str = 'box'               # box, sphere, or cylinder (local axis along z)
    floor: bool = False

    @property
    def top(self):
        return float(self.position[2]) + float(self.size[2]) / 2.0

    def rotation(self):
        return Rotation.from_quat(np.asarray(self.quaternion, dtype=float)[[1, 2, 3, 0]]).as_matrix()

    def half_extent(self, direction):
        """Distance from centre to support plane along a unit world direction."""
        local = self.rotation().T @ direction
        half = np.asarray(self.size, dtype=float) * .5
        if self.shape == 'cylinder':
            return float(half[2]*abs(local[2]) + half[0]*math.hypot(local[0], local[1]))
        if self.shape == 'sphere':
            return float(half[0])
        return float(half @ np.abs(local))

    def mjcf_geometry(self):
        dimensions = self.size
        if self.shape == 'sphere':
            dimensions = self.size[:1]
        elif self.shape == 'cylinder':
            dimensions = (self.size[0], self.size[2])
        return dict(type=self.shape, size=' '.join('%g' % (max(value, 1e-6)/2) for value in dimensions))

    def at_pose(self, position, quaternion):
        return replace(self, position=position, quaternion=quaternion)

    def grasp_primitive(self):
        return self

    def supports(self, obj, tolerance=0.):
        """Check the whole projected object against this level table's edges."""
        yaw = yaw_of(self.quaternion)
        c, s = math.cos(yaw), math.sin(yaw)
        centre = _local(self, obj.position)
        axes = ((c, s, 0.), (-s, c, 0.))
        return all(sign * offset + obj.half_extent(np.asarray(axis) * sign) <= limit * .5 + tolerance
                   for offset, axis, limit in zip(centre, axes, self.size)
                   for sign in (-1., 1.))

    def rests_on(self, support, height_tolerance):
        if support.shape != 'box' or support.rotation()[2, 2] < math.cos(math.radians(.5)):
            return False
        bottom = self.position[2] - self.half_extent((0., 0., -1.))
        return abs(bottom - support.top) <= height_tolerance and support.supports(self, tolerance=.001)


@dataclass
class CompoundPayload(Box):
    """Colliders in a single rigid model frame, with a reviewed pinch surface."""

    parts: tuple[Box, ...] = ()
    grasp_index: int = 0

    def half_extent(self, direction):
        local = self.rotation().T @ direction
        return max(float(local @ part.position) + part.half_extent(local) for part in self.parts)

    def grasp_primitive(self):
        part = self.parts[self.grasp_index]
        frame = self.rotation()
        orientation = Rotation.from_matrix(frame @ part.rotation()).as_quat()[[3, 0, 1, 2]]
        return part.at_pose(np.asarray(self.position) + frame @ part.position, orientation)


@dataclass
class MeshObstacle(Box):
    """One authored collision mesh represented by its enclosing convex hull."""

    vertices: tuple = ()
    planes: tuple = ()

    @classmethod
    def from_sdf(cls, name, shape):
        from scipy.spatial import ConvexHull
        from robot_lab_utils.mesh_assets import _load_indexed_mesh

        vertices, _ = _load_indexed_mesh(shape['mesh'])
        vertices = np.asarray(vertices, dtype=float) * np.asarray(shape['scale'], dtype=float)
        low, high = vertices.min(axis=0), vertices.max(axis=0)
        bounds_center = (low + high) / 2
        orientation = shape['orientation']
        rotation = Rotation.from_quat(np.asarray(orientation)[[1, 2, 3, 0]])
        position = np.asarray(shape['position']) + rotation.apply(bounds_center)
        hull = ConvexHull(vertices)
        local_vertices = tuple(map(tuple, vertices[hull.vertices] - bounds_center))
        planes = hull.equations.copy()
        planes[:, 3] += planes[:, :3] @ bounds_center
        return cls(name, position, orientation, high-low, shape='mesh',
                   vertices=local_vertices, planes=tuple(map(tuple, planes)))

    def half_extent(self, direction):
        return float(np.max(np.asarray(self.vertices) @ (self.rotation().T @ direction)))

    def contained_depth(self, point):
        local = self.rotation().T @ (point - self.position)
        planes = np.asarray(self.planes)
        return min(0., float(np.max(planes[:, :3] @ local + planes[:, 3])))


def yaw_of(quaternion):
    w, x, y, z = quaternion
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def top_down_rotation(yaw):
    """Rotation matrix of a tool pointing straight down (tool z = -world z), turned by yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    # tool x = (c, s, 0); tool z = (0, 0, -1); tool y = z cross x
    x = np.array([c, s, 0.0])
    z = np.array([0.0, 0.0, -1.0])
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


class PlanningError(RuntimeError):
    pass


def mounted_rotation(yaw, base_up):
    """Orientation from odometry yaw and world vertical expressed in base axes."""
    from scipy.spatial.transform import Rotation
    sx, sy, sz = base_up
    norm = math.hypot(sx, sy, sz)
    if (not .99 <= norm <= 1.01 or sz / norm < math.cos(math.radians(3.))
            or not math.isfinite(yaw)):
        raise ValueError('Invalid or excessive tilt at the arm workcell')
    pitch = math.atan2(-sx, math.hypot(sy, sz))
    roll = math.atan2(sy, sz)
    return Rotation.from_euler('ZYX', [yaw, pitch, roll])


class ArmScene:
    """Private MuJoCo model for the arm, static primitives and one mocap object."""

    def __init__(self, robot_mjcf, spec: ArmSpec, obstacles: Sequence[Box], obj: Box,
                 base=(0.0, 0.0, 0.0, 0.0), held: Optional[Dict[str, float]] = None, *, base_up=None):
        import mujoco
        self.mj, self.spec = mujoco, spec
        self.base = base
        self.base_up = base_up
        if spec.exclude_base_contacts:
            from .mujoco_spawner import _exclude_fixed_base_contacts
            robot_mjcf = _exclude_fixed_base_contacts(robot_mjcf, spec.exclude_base_contacts)
        root = ET.fromstring(robot_mjcf)
        world = root.find('worldbody')
        tool = next((b for b in world.iter('body') if b.get('name') == spec.tool_body), None)
        if tool is None:
            raise ValueError('tool body %s not in the robot model' % spec.tool_body)
        # A mobile robot's import floats its root; planning welds it at the
        # measured base pose instead.
        for body in [c for c in world if c.tag == 'body']:
            for joint in [j for j in body if j.tag == 'freejoint' or (j.tag == 'joint' and j.get('type') == 'free')]:
                body.remove(joint)
        if spec.exclude_rest_contacts:
            # Welded to the world, the root loses MuJoCo's parent-child filter.
            from .mujoco_spawner import _exclude_rest_pose_self_contacts
            root = ET.fromstring(_exclude_rest_pose_self_contacts(ET.tostring(root, encoding='unicode')))
            world = root.find('worldbody')
            tool = next(b for b in world.iter('body') if b.get('name') == spec.tool_body)
        if spec.exclude_contacts:
            bodies = {b.get('name') for b in world.iter('body')}
            contact = root.find('contact')
            if contact is None:
                contact = ET.SubElement(root, 'contact')
            for pair in spec.exclude_contacts:
                if len(pair) != 2 or not set(pair) <= bodies:
                    raise ValueError('excluded contact pair %s not in the robot model' % (pair,))
                ET.SubElement(contact, 'exclude', body1=pair[0], body2=pair[1])
        ET.SubElement(tool, 'site', name='pick_place_tcp', size='0.005',
                      pos='%g %g %g' % tuple(spec.tcp_offset), quat='%.10g %.10g %.10g %.10g' % tuple(spec.tcp_quat))
        if base_up is not None or any(abs(v) > 1e-12 for v in base):
            # Tilt only the robot tree. Obstacles and payload stay in world coordinates.
            if base_up is None:
                orientation = '%g 0 0 %g' % (math.cos(base[3] / 2), math.sin(base[3] / 2))
            else:
                quat = mounted_rotation(base[3], base_up).as_quat()
                orientation = ' '.join('%.12g' % v for v in quat[[3, 0, 1, 2]])
            wrapper = ET.Element('body', name='pick_place_base', pos='%g %g %g' % tuple(base[:3]),
                                 quat=orientation)
            for child in [c for c in world if c.tag in ('body', 'geom', 'frame')]:
                world.remove(child)
                wrapper.append(child)
            world.append(wrapper)
        def geometry(part, mesh_name):
            if not isinstance(part, MeshObstacle):
                return part.mjcf_geometry()
            asset = root.find('asset')
            if asset is None:
                asset = ET.SubElement(root, 'asset')
            ET.SubElement(asset, 'mesh', name=mesh_name,
                          vertex=' '.join('%.10g' % value for vertex in part.vertices for value in vertex))
            return dict(type='mesh', mesh=mesh_name)

        for index, box in enumerate(obstacles):
            # Contacts up to the route clearance are generated, then judged per motion.
            margin = {} if box.floor or not spec.route_clearance_m else dict(margin='%g' % spec.route_clearance_m)
            ET.SubElement(world, 'geom', name='obstacle_' + box.name,
                          pos='%g %g %g' % tuple(box.position), quat='%g %g %g %g' % tuple(box.quaternion),
                          **geometry(box, f'pick_place_obstacle_mesh_{index}'), **margin)
        holder = ET.SubElement(world, 'body', name='pick_place_object', mocap='true',
                               pos='%g %g %g' % tuple(obj.position), quat='%g %g %g %g' % tuple(obj.quaternion))
        # Retain every collider in the object's frame. Only the declared
        # pinch primitive may touch the fingers as a planned grasp contact.
        compound = isinstance(obj, CompoundPayload)
        parts = obj.parts if compound else (obj,)
        names = [f'object_part_{index}' for index in range(len(parts))] if compound else ['object']
        for part, name in zip(parts, names):
            local = dict(pos='%g %g %g' % tuple(part.position),
                         quat='%g %g %g %g' % tuple(part.quaternion)) if compound else {}
            ET.SubElement(holder, 'geom', name=name, contype='1', conaffinity='1',
                          margin='%g' % OBJECT_CLEARANCE_M, **local, **geometry(part, f'pick_place_{name}_mesh'))
        option = root.find('option')
        if option is None:
            option = ET.SubElement(root, 'option')
        option.set('gravity', '0 0 0')
        self.model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding='unicode'))
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.site = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, 'pick_place_tcp')
        object_ids = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name) for name in names]
        self.object_geom = object_ids[obj.grasp_index if compound else 0]
        self.payload_parts = dict(zip(object_ids, parts))
        self.compound = compound
        self.payload_radii = {geom: min(part.size) / 2 for geom, part in zip(object_ids, parts)}
        self.object_mocap = m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'pick_place_object')]
        self.obstacles = {box.name: box for box in obstacles}
        self.obstacle_geoms = {box.name: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'obstacle_' + box.name)
                               for box in obstacles}
        self.floor_geoms = {self.obstacle_geoms[box.name] for box in obstacles if box.floor}
        self.joint_qpos, self.joint_dof, self.limits = {}, {}, {}
        for name in spec.arm_joints + spec.finger_joints:
            j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
            if j < 0:
                raise ValueError('joint %s not in the robot model' % name)
            self.joint_qpos[name] = int(m.jnt_qposadr[j])
            self.joint_dof[name] = int(m.jnt_dofadr[j])
            self.limits[name] = (float(m.jnt_range[j][0]), float(m.jnt_range[j][1])) if m.jnt_limited[j] \
                else (-math.pi, math.pi)
        self.followers = {}          # leader -> [(qpos, dof, multiplier, body)]
        for follower, (leader, multiplier) in spec.couplings.items():
            j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, follower)
            if j < 0:
                raise ValueError('coupled joint %s not in the robot model' % follower)
            self.followers.setdefault(leader, []).append(
                (int(m.jnt_qposadr[j]), int(m.jnt_dofadr[j]), multiplier, int(m.jnt_bodyid[j])))
        object_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'pick_place_object')
        robot_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] != 0 and m.geom_bodyid[g] != object_body
                       and (m.geom_contype[g] or m.geom_conaffinity[g])]
        finger_bodies = {int(m.jnt_bodyid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, f)]) for f in spec.finger_joints}
        finger_bodies |= {body for f in spec.finger_joints for *_, body in self.followers.get(f, ())}
        self.robot_geoms = set(robot_geoms)
        # Geoms the plan moves: bodies at or below a planned joint. Contacts
        # between two robot geoms that never move (a mobile base's wheels in
        # its chassis) are fixed by the source model and ignored.
        planned = {int(m.jnt_bodyid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)])
                   for n in spec.arm_joints + spec.finger_joints}

        def moved(body):
            while body > 0:
                if body in planned:
                    return True
                body = int(m.body_parentid[body])
            return False
        self.moving_geoms = {g for g in robot_geoms if moved(int(m.geom_bodyid[g]))}
        self.finger_geoms = {g for g in robot_geoms if int(m.geom_bodyid[g]) in finger_bodies}
        self.grasp_jaw_geoms = set()
        if spec.pad_geoms:
            pads = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, name) for name in spec.pad_geoms}
            if len(pads) != 2 or not pads <= self.finger_geoms:
                raise ValueError('The compiled grasp scene needs both declared jaw pads')
            self.finger_geoms = pads
            pad_bodies = {int(m.geom_bodyid[g]) for g in pads}
            self.grasp_jaw_geoms = {g for g in robot_geoms if int(m.geom_bodyid[g]) in pad_bodies} - pads
        self.attached = None        # object pose in the TCP frame while held
        self.held_jaw_depths = {}
        # Joints the plan never moves (a mobile manipulator's torso and head)
        # stay at their measured values.
        for name, value in (held or {}).items():
            j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
            if j < 0:
                raise ValueError('held joint %s not in the robot model' % name)
            self.data.qpos[int(m.jnt_qposadr[j])] = float(value)
        mujoco.mj_forward(m, self.data)

    # --- state ---------------------------------------------------------------
    def set_joints(self, q: Dict[str, float]):
        for name, value in q.items():
            self.data.qpos[self.joint_qpos[name]] = value
            for qpos, _dof, multiplier, _body in self.followers.get(name, ()):
                self.data.qpos[qpos] = multiplier * value
        self.mj.mj_kinematics(self.model, self.data)
        if self.attached is not None:
            position, rotation = self.tcp()
            self._place_object(position + rotation @ self.attached[0], rotation @ self.attached[1])
        self.mj.mj_forward(self.model, self.data)

    def tcp(self):
        return (self.data.site_xpos[self.site].copy(), self.data.site_xmat[self.site].reshape(3, 3).copy())

    def robot_collision_points(self):
        """Project the source collision bounds at the scene's joint state into base XY."""
        from robot_lab_utils.native_footprint import geometry_corners

        if not self.robot_geoms:
            raise ValueError('Planning model has no source robot collision bounds')
        x, y, _z, yaw = self.base
        c, s = math.cos(yaw), math.sin(yaw)
        yaw_rotation = np.array(((c, -s), (s, c)))
        world = np.concatenate([geometry_corners(self.model, self.data, geom) for geom in sorted(self.robot_geoms)])
        return (world[:, :2] - (x, y)) @ yaw_rotation

    def _place_object(self, position, rotation):
        quat = np.zeros(4)
        self.mj.mju_mat2Quat(quat, np.asarray(rotation, dtype=float).ravel())
        self.data.mocap_pos[self.object_mocap] = position
        self.data.mocap_quat[self.object_mocap] = quat

    def move_object(self, position, quaternion):
        rotation = np.zeros(9)
        self.mj.mju_quat2Mat(rotation, np.asarray(quaternion, dtype=float))
        self._place_object(np.asarray(position, dtype=float), rotation.reshape(3, 3))
        self.mj.mj_forward(self.model, self.data)

    def attach(self, *, measured_grasp=False):
        """Hold the object at its current pose relative to the TCP.

        A measured grasp may already touch the rigid jaw behind a pad. Keep
        that contact at its observed depth while moving the attached object.
        New or deeper contacts and contacts with other links still block.
        """
        position, rotation = self.tcp()
        obj_rotation = np.zeros(9)
        self.mj.mju_quat2Mat(obj_rotation, self.data.mocap_quat[self.object_mocap])
        self.attached = (rotation.T @ (self.data.mocap_pos[self.object_mocap] - position),
                         rotation.T @ obj_rotation.reshape(3, 3))
        self.held_jaw_depths.clear()
        if measured_grasp and self.grasp_jaw_geoms:
            for contact in self.data.contact:
                pair = {int(contact.geom1), int(contact.geom2)}
                jaws = pair & self.grasp_jaw_geoms
                if self.object_geom in pair and jaws and contact.dist < -CONTACT_MARGIN_M:
                    jaw = jaws.pop()
                    self.held_jaw_depths[jaw] = min(self.held_jaw_depths.get(jaw, 0.), float(contact.dist))

    def detach(self):
        self.attached = None
        self.held_jaw_depths.clear()

    # --- collision -------------------------------------------------------------
    def _mesh_overlap_bound(self, part, obstacle):
        """Bound a convex distance query with the original hull projections."""
        center = self.data.mocap_pos[self.object_mocap]
        q = self.data.mocap_quat[self.object_mocap]
        rotation = Rotation.from_quat(q[[1, 2, 3, 0]]).as_matrix()
        if self.compound:
            center = center + rotation @ part.position
        else:
            part = part.at_pose((0., 0., 0.), (1., 0., 0., 0.))
        delta = center - obstacle.position
        # Include the support's axes so a flat resting contact stays at zero.
        axes = np.vstack((np.eye(3), obstacle.rotation().T))
        return max(float(delta @ axis) - part.half_extent(-rotation.T @ axis) - obstacle.half_extent(axis)
                   for axis in (*axes, *(-axes)))

    def collisions(self, allow_fingers=False, allow_supports=(), object_clearance=True, scenery_clearance=False):
        """Contacts deeper than the margin, excluding allowed pairs: [(geom name, geom name, depth)].

        Robot parts must also keep OBJECT_CLEARANCE_M from the object, unless
        fingers may touch it or ``object_clearance`` is off (the short drop
        into a pre-grasp that straddles the object)."""
        m, d, found = self.model, self.data, []
        allowed_supports = {self.obstacle_geoms[name] for name in allow_supports}
        obstacle_geoms = set(self.obstacle_geoms.values())
        # The mocap payload and static world geoms have no free degrees of
        # freedom. Native distance queries check them outside the solver.
        for name, geom in self.obstacle_geoms.items():
            if geom in allowed_supports:
                continue
            obstacle = self.obstacles[name]
            for part, radius in self.payload_radii.items():
                distance = self.mj.mj_geomDistance(m, d, part, geom, CONTACT_MARGIN_M, None)
                part_shape = self.payload_parts[part]
                if distance <= 0. and isinstance(part_shape, MeshObstacle):
                    bound = self._mesh_overlap_bound(part_shape, obstacle)
                    distance = bound if distance == 0. else max(bound, distance)
                elif isinstance(obstacle, MeshObstacle) and distance >= 0.:
                    # Check complete containment independently of surface contact.
                    distance = obstacle.contained_depth(d.geom_xpos[part])
                elif distance == 0.:
                    # A coincident convex pair can yield zero from the distance query.
                    separation = np.linalg.norm(d.geom_xpos[part] - d.geom_xpos[geom])
                    distance = separation - radius - min(obstacle.size) / 2
                if distance <= -CONTACT_MARGIN_M:
                    part_name = self.mj.mj_id2name(m, self.mj.mjtObj.mjOBJ_GEOM, part)
                    found.append((part_name, 'obstacle_' + name, round(float(distance), 4)))
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            pair = {g1, g2}
            parts = pair & self.payload_radii.keys()
            if parts:
                if parts == pair:
                    continue
                part = parts.pop()
                other = (pair - {part}).pop()
                finger_contact = allow_fingers and part == self.object_geom
                if finger_contact and other in self.finger_geoms:
                    continue
                resting_depth = self.held_jaw_depths.get(other)
                if (finger_contact and resting_depth is not None
                        and c.dist >= resting_depth - CONTACT_DEPTH_EPSILON_M):
                    continue
                if other in allowed_supports:
                    continue
                clearance = object_clearance and not finger_contact and other in self.robot_geoms
                if c.dist > (OBJECT_CLEARANCE_M if clearance else -CONTACT_MARGIN_M):
                    continue
            elif (scenery_clearance and pair & self.moving_geoms and pair & obstacle_geoms
                    and not pair & allowed_supports and not pair & self.floor_geoms):
                if c.dist >= self.spec.route_clearance_m:
                    continue
            elif c.dist > -CONTACT_MARGIN_M:
                continue
            elif not (pair & self.robot_geoms):
                continue                # scenery against scenery
            elif pair & self.floor_geoms and not (pair & self.moving_geoms):
                continue                # the planning scene freezes the chassis on the floor
            elif pair <= self.robot_geoms and not (pair & self.moving_geoms):
                continue                # fixed robot parts against each other
            found.append((self.mj.mj_id2name(m, self.mj.mjtObj.mjOBJ_GEOM, g1) or str(g1),
                          self.mj.mj_id2name(m, self.mj.mjtObj.mjOBJ_GEOM, g2) or str(g2), round(float(c.dist), 4)))
        return found

    # --- inverse kinematics ------------------------------------------------------
    def solve(self, position, rotation, seed: Dict[str, float], fingers: Dict[str, float], iterations=300,
              *, position_tolerance=POSITION_TOLERANCE_M):
        """Arm joints placing the TCP at position/rotation (damped least squares), or None.

        Convergence is always judged on the exact rotation vector. The step
        follows the arm's declared form: neither keeps every arm on its seed's
        branch. Stepping by the exact vector moved the TIAGo fetch onto a wrist
        branch its arm never settled into; the cross-product step swung the
        Pro630 base joint by 2.9 rad (V6 / R14.3, 2026-11-22)."""
        names = self.spec.arm_joints
        start = np.array([seed[n] for n in names], dtype=float)
        solution = self._descend(position, rotation, start, fingers, iterations, position_tolerance,
                                 exact_step=self.spec.ik_rotation_step == 'exact')
        if solution is None:
            return None
        self.set_joints(dict(zip(names, solution), **fingers))
        return dict(zip(names, map(float, solution)))

    def _descend(self, position, rotation, q, fingers, iterations, position_tolerance, *, exact_step):
        m, d, names = self.model, self.data, self.spec.arm_joints
        q = q.copy()
        low = np.array([self.limits[n][0] for n in names])
        high = np.array([self.limits[n][1] for n in names])
        dofs = [self.joint_dof[n] for n in names]
        jacp, jacr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        target_rotation = np.asarray(rotation, dtype=float)
        for _ in range(iterations):
            self.set_joints(dict(zip(names, q), **fingers))
            tcp_position, tcp_rotation = self.tcp()
            error_position = np.asarray(position) - tcp_position
            # Convergence is judged on the exact rotation vector; the
            # cross-product form also vanishes at a 180 degree error.
            exact_rotation = Rotation.from_matrix(target_rotation @ tcp_rotation.T).as_rotvec()
            if np.linalg.norm(error_position) < position_tolerance and np.linalg.norm(exact_rotation) < ANGLE_TOLERANCE_RAD:
                return q
            error_rotation = exact_rotation if exact_step else \
                0.5 * sum(np.cross(tcp_rotation[:, k], target_rotation[:, k]) for k in range(3))
            self.mj.mj_jacSite(m, d, jacp, jacr, self.site)
            jacobian = np.vstack([jacp[:, dofs], jacr[:, dofs]])
            for column, name in enumerate(names):
                for _qpos, dof, multiplier, _body in self.followers.get(name, ()):
                    jacobian[:, column] += multiplier * np.concatenate([jacp[:, dof], jacr[:, dof]])
            error = np.concatenate([error_position, error_rotation])
            damping = 1e-3
            step = jacobian.T @ np.linalg.solve(jacobian @ jacobian.T + damping * np.eye(6), error)
            q = np.clip(q + np.clip(step, -0.2, 0.2), low, high)
        return None

    def solve_seeded(self, position, rotation, seeds: Sequence[Dict[str, float]], fingers):
        """First IK solution over several seeds (a straight-up start is near singular)."""
        for seed in seeds:
            solution = self.solve(position, rotation, seed, fingers)
            if solution is not None:
                return solution
        return None

    # --- paths -----------------------------------------------------------------
    def straight_line(self, start: Dict[str, float], end_position, rotation, fingers, **allow):
        """IK waypoints along the straight TCP line from the current TCP position to end_position."""
        self.set_joints(dict(start, **fingers))
        begin = self.tcp()[0]
        length = float(np.linalg.norm(np.asarray(end_position) - begin))
        steps = max(1, int(math.ceil(length / CART_STEP_M)))
        q, path = dict(start), []
        for k in range(1, steps + 1):
            point = begin + (np.asarray(end_position) - begin) * k / steps
            solution = self.solve(point, rotation, q, fingers)
            if solution is None:
                raise PlanningError('no IK %.0f%% along a straight move' % (100 * k / steps))
            if max(abs(solution[n] - q[n]) for n in q) > 0.25:
                raise PlanningError('IK jumped %.2f rad along a straight move' % max(abs(solution[n] - q[n]) for n in q))
            self.set_joints(dict(solution, **fingers))
            hits = self.collisions(**allow)
            if hits:
                raise PlanningError('collision along a straight move: %s' % hits[:3])
            q = solution
            path.append(dict(solution))
        return path

    def joint_route(self, start, end, vias, fingers, high=(), **allow):
        """Up and over, then down: through the first ``high`` pose above the
        target that is reachable by any route below (keeping OBJECT_CLEARANCE_M
        from the object) and whose last, short leg straight down to ``end`` is
        clear of penetration. A sweep at the target's height can
        graze it when the plant tracks less exactly than this model (Isaac
        TIAGo knocked its block over, 2026-11-18), so the first leg may use
        every fallback rather than giving the high approach up. Without a
        usable high pose: a direct segment; else through the first other via
        (e.g. Home); else a bounded RRT-Connect search
        (``robot_lab_utils.bounded_control_planner``)."""
        for via in high:
            try:
                down = self.joint_segment(via, end, fingers, **dict(allow, object_clearance=False))
                return self.joint_route(start, via, vias, fingers, **allow) + down
            except PlanningError:
                continue
        if self.spec.route_clearance_m:
            allow = dict(allow, scenery_clearance=True)
        try:
            return self.joint_segment(start, end, fingers, **allow)
        except PlanningError as direct:
            for via in vias:
                try:
                    return self.joint_segment(start, via, fingers, **allow) + self.joint_segment(via, end, fingers, **allow)
                except PlanningError:
                    continue
            from robot_lab_utils.bounded_control_planner import connect_controls
            names = self.spec.arm_joints

            def clear(a, b):
                try:
                    self.joint_segment(dict(zip(names, a)), dict(zip(names, b)), fingers, **allow)
                    return True
                except PlanningError:
                    return False
            try:
                found = connect_controls([start[n] for n in names], [end[n] for n in names],
                                         [self.limits[n] for n in names], clear,
                                         deadline=time.monotonic() + SEARCH_SECONDS, max_nodes=600, max_edges=4000)
            except ValueError as exc:
                raise PlanningError('%s; search: %s' % (direct, exc)) from None
            return [dict(zip(names, map(float, point))) for point in found['path'][1:]]

    def upright_route(self, start, end_position, end_rotation, fingers, heights=(0., .05, .10, .20), **allow):
        """Raise the tool, move it over ``end_position`` and lower it, without leaning it.

        Turns the tool about the vertical on the way, by the shorter side
        first. Raises PlanningError when no height works."""
        self.set_joints(dict(start, **fingers))
        begin, begin_rotation = self.tcp()
        begin, begin_rotation = np.array(begin), np.array(begin_rotation)
        turn = Rotation.from_matrix(np.asarray(end_rotation) @ begin_rotation.T).as_rotvec()[2]
        error = None
        for height in heights:
            top = max(begin[2], end_position[2]) + height
            for angle in (turn, turn - math.copysign(2 * math.pi, turn)):
                try:
                    path = self.straight_line(start, [begin[0], begin[1], top], begin_rotation, fingers, **allow)
                    path += self._turning_line(path[-1], [end_position[0], end_position[1], top], end_rotation, angle,
                                               fingers, **allow)
                    return path + self.straight_line(path[-1], end_position, end_rotation, fingers, **allow)
                except PlanningError as exc:
                    error = error or exc
        raise PlanningError('no upright route: %s' % error)

    def _turning_line(self, start, end_position, end_rotation, angle, fingers, **allow):
        """Like ``straight_line``, while the tool turns by ``angle`` about the vertical."""
        self.set_joints(dict(start, **fingers))
        begin = np.array(self.tcp()[0])
        steps = max(1, int(math.ceil(max(np.linalg.norm(end_position - begin) / CART_STEP_M, abs(angle) / .05))))
        q, path = dict(start), []
        for k in range(1, steps + 1):
            rotation = Rotation.from_rotvec([0., 0., angle * (k / steps - 1.)]).as_matrix() @ end_rotation
            path += self.straight_line(q, begin + (end_position - begin) * k / steps, rotation, fingers, **allow)
            q = path[-1]
        return path

    def joint_segment(self, start: Dict[str, float], end: Dict[str, float], fingers, max_tilt_deg=0., **allow):
        """Collision-checked linear joint interpolation; returns [end].

        ``max_tilt_deg`` also refuses a segment that leans the tool further
        than this from straight down."""
        a = np.array([start[n] for n in self.spec.arm_joints])
        b = np.array([end[n] for n in self.spec.arm_joints])
        steps = max(1, int(math.ceil(np.abs(b - a).max() / JOINT_STEP_RAD)))
        for k in range(1, steps + 1):
            q = dict(zip(self.spec.arm_joints, a + (b - a) * k / steps))
            self.set_joints(dict(q, **fingers))
            if max_tilt_deg and -self.tcp()[1][2, 2] < math.cos(math.radians(max_tilt_deg)):
                raise PlanningError('the hand leans more than %g degrees on a joint move' % max_tilt_deg)
            hits = self.collisions(**allow)
            if hits:
                raise PlanningError('collision on a joint move: %s' % hits[:3])
        return [dict(end)]


def plan_grasp_retraction(scene: ArmScene, current, measured_fingers, approach_height):
    """Open and lift the empty tool vertically above a failed supported grasp."""
    opened = dict.fromkeys(scene.spec.finger_joints, scene.spec.finger_open)
    count = max(1, math.ceil(max(abs(opened[n] - measured_fingers[n]) for n in opened) / JOINT_STEP_RAD))
    for index in range(count + 1):
        fingers = {name: measured_fingers[name] + (value - measured_fingers[name]) * index / count
                   for name, value in opened.items()}
        scene.set_joints(dict(current, **fingers))
        hits = scene.collisions(allow_fingers=True, object_clearance=False)
        if hits:
            raise PlanningError('Cannot open at the failed grasp: %s' % hits[:3])
    position, rotation = scene.tcp()
    position[2] = max(approach_height, position[2] + OBJECT_CLEARANCE_M + .005)
    lifted = scene.straight_line(current, position, rotation, opened,
                                 allow_fingers=True, object_clearance=False)
    return [dict(stage='reopen', waypoints=[dict(current)], fingers=opened),
            dict(stage='retract_grasp', waypoints=lifted, fingers=opened)]


def plan_pick(scene: ArmScene, current: Dict[str, float], obj: Box, *, approach=0.10, lift=0.10,
              seeds: Sequence[Dict[str, float]] = (), grasp_raise=0.0, preferred_tool_yaw=None, then=None):
    """Stages open -> above the object -> down to the grasp -> close -> lift.

    The object is grasped top-down at its centre, or *grasp_raise* metres
    above it (a wrist camera then sees the held object's top), fingers across the
    object's x or y extent (whichever is narrower, within the gripper), or
    across a cylinder's diameter. For a lying cylinder, the fingers close
    perpendicular to its horizontal axis. The scene holds the lifted object.

    ``then(pick)`` plans what follows the lift; a grasp that it refuses with a
    PlanningError is dropped for the next one. Its result is kept as ``then``.
    """
    spec = scene.spec
    open_f = {n: spec.finger_open for n in spec.finger_joints}
    # Fingers close along tool y, across one horizontal extent of the object.
    # Grip across each extent that fits (narrower first), facing either way.
    primitive = obj.grasp_primitive()
    sides = sorted(((float(primitive.size[0]), 0.0), (float(primitive.size[1]), math.pi / 2)))
    object_yaw = yaw_of(primitive.quaternion)
    if primitive.shape == 'cylinder':
        axis = primitive.rotation()[:, 2]
        if abs(axis[2]) >= math.cos(math.radians(5.)):
            sides = [(float(primitive.size[0]), k * math.pi / 4) for k in range(4)]
        elif abs(axis[2]) <= math.sin(math.radians(5.)):
            closing = math.atan2(axis[1], axis[0]) + math.pi/2
            sides = [(float(primitive.size[0]), closing-object_yaw)]
        else:
            raise PlanningError('Cylinder must rest upright or on its side')
    sides = [side for side in sides if spec.min_object_width <= side[0] <= spec.max_object_width]
    if not sides:
        if spec.min_object_width == 0.:
            raise PlanningError('object %.3f m wider than the gripper (%.3f m)' %
                                (min(primitive.size[:2]), spec.max_object_width))
        raise PlanningError('object has no grasp width in the gripper range %.3f–%.3f m' %
                            (spec.min_object_width, spec.max_object_width))
    scene.set_joints(dict(current, **open_f))
    current_rotation = scene.tcp()[1]
    current_yaw = math.atan2(current_rotation[1, 0], current_rotation[0, 0])

    # A nearly symmetric wrist turn can select opposite IK branches from
    # tiny differences at docking. Rank equivalent grasps using a measured
    # preference when supplied. Each still goes through the full planner.
    reference = current_yaw if preferred_tool_yaw is None else float(preferred_tool_yaw)
    if not math.isfinite(reference):
        raise PlanningError('Grasp orientation must be finite')

    def turn_from_reference(yaw):
        return abs(math.atan2(math.sin(yaw - reference), math.cos(yaw - reference)))
    candidates = []
    for rank, (width, turn) in enumerate(sides):
        base_yaw = object_yaw + turn + math.pi / 2 + spec.tool_yaw_offset
        candidates += sorted(((rank, width, yaw) for yaw in (base_yaw, base_yaw + math.pi)),
                             key=lambda c: turn_from_reference(c[2]))
    errors = []
    for _rank, width, candidate in candidates:
        try:
            pick = _plan_pick_at(scene, current, obj, candidate, width, approach, lift, seeds, grasp_raise)
            return dict(pick, then=then(pick)) if then else pick
        except PlanningError as exc:
            errors.append(str(exc))
    raise PlanningError(' / '.join(errors))


def _plan_pick_at(scene, current, obj, tool_yaw, width, approach, lift, seeds, grasp_raise=0.0):
    spec = scene.spec
    open_f = {n: spec.finger_open for n in spec.finger_joints}
    rotation = top_down_rotation(tool_yaw)
    primitive = obj.grasp_primitive()
    centre = np.asarray(primitive.position, dtype=float)
    half = primitive.half_extent((0., 0., 1.))
    if not 0. <= grasp_raise <= half - GRASP_RAISE_STEP_M:
        raise PlanningError('grasp raise %.3f m outside 0-%.3f m for this object' % (grasp_raise, half - GRASP_RAISE_STEP_M))
    # TCP at the object's centre unless raised. Pads on a linkage advance
    # while closing, so the tool stops that much higher.
    centre = centre + [0, 0, spec.reach_at(width)]
    grasp_point = centre + [0, 0, grasp_raise]
    above_object = centre + [0, 0, approach]
    stages = []
    scene.detach()
    scene.move_object(obj.position, obj.quaternion)
    # Like MoveIt, never plan from a start that is already in collision (the
    # Panda's all-zero pose has link5 inside a finger): move Home first.
    scene.set_joints(dict(current, **open_f))
    start_hits = scene.collisions()
    if start_hits:
        raise PlanningError('start pose in collision (%s); move the arm Home first' % start_hits[:2])
    # Pre-grasp: any collision-free joint path to the solve above the object.
    # Seeds: the current pose, then the given ones (e.g. Home) and two
    # perturbed copies of them.
    seeds = _seeds(current, seeds)
    above = scene.solve_seeded(above_object, rotation, seeds, open_f)
    if above is None:
        raise PlanningError('no IK above the object')
    stages.append(dict(stage='open', waypoints=[dict(current)], fingers=open_f))
    high = _high_vias(scene, above_object, rotation, above, open_f)
    vias = [{n: s[n] for n in spec.arm_joints} for s in seeds[1:]]
    stages.append(dict(stage='above_object', waypoints=scene.joint_route(current, above, vias, open_f, high=high),
                       fingers=open_f))
    # Fingertips may reach below the TCP: grip higher on the object (in
    # GRASP_RAISE_STEP_M steps, keeping that much of its upper half) until
    # they clear what the object stands on.
    raise_m = grasp_raise
    while True:
        try:
            down = scene.straight_line(above, grasp_point, rotation, open_f, allow_fingers=True)
            if spec.pad_reach:
                scene.set_joints(dict(down[-1], **spec.closing_targets(width, squeeze=0.)))
                hits = scene.collisions(allow_fingers=True)
                if hits:
                    raise PlanningError('closing fingers would collide: %s' % hits[:3])
            break
        except PlanningError:
            raise_m += GRASP_RAISE_STEP_M
            if raise_m > half - GRASP_RAISE_STEP_M:
                raise
            grasp_point = centre + [0, 0, raise_m]
    stages.append(dict(stage='down_to_grasp', waypoints=down, fingers=open_f))
    grasp = down[-1]
    up, closed = plan_pick_lift(scene, grasp, obj, grasp_point, rotation, width, lift)
    stages.append(dict(stage='close', waypoints=[dict(grasp)], fingers=closed))
    stages.append(dict(stage='lift', waypoints=up, fingers=closed))
    return dict(stages=stages, grasp_width_m=width, tool_yaw=tool_yaw, grasp_point=grasp_point.tolist())


def plan_pick_lift(scene, grasp, obj, grasp_point, rotation, width, lift):
    """Build the loaded vertical path and leave the source scene attached."""
    spec = scene.spec
    closed = spec.closing_targets(width)
    holding_f = (spec.closing_targets(width, squeeze=0.) if spec.aperture
                 else dict.fromkeys(spec.finger_joints, spec.finger_open))
    scene.set_joints(dict(grasp, **holding_f))
    scene.attach()
    pickup_supports = tuple(box.name for box in scene.obstacles.values() if obj.rests_on(box, height_tolerance=.01))
    up = scene.straight_line(grasp, grasp_point + [0, 0, lift], rotation, holding_f, allow_fingers=True,
                             allow_supports=pickup_supports)
    return up, closed


def plan_place(scene: ArmScene, current: Dict[str, float], obj: Box, support: Box, *, place_xy=None, turn=0.,
               approach=0.10, lift=0.10, seeds: Sequence[Dict[str, float]] = (), grasp_width=0.,
               measured_fingers: Optional[Dict[str, float]] = None, over_seed=None, home=None):
    """Stages over the support -> down to the place height -> open -> retreat up.

    The scene must already hold the object (``ArmScene.attach``) at the arm
    pose ``current``. The object is set down at ``place_xy`` (default: the
    support's centre) on the support's top, keeping its pose relative to the
    tool; the tool stays pointing straight down, turned by ``turn`` rad about
    the vertical from its heading at ``current``.

    A calibrated jaw may stop against the object before reaching its commanded
    angle. Plan the loaded motion at the measured geometry while retaining the
    closing reference for custody.

    With ``home`` (arm joints) a last stage takes the arm there around the
    placed object: a plain joint target swept the Panda's finger through it.
    """
    spec = scene.spec
    if scene.attached is None:
        raise PlanningError('the scene does not hold the object')
    open_f = {n: spec.finger_open for n in spec.finger_joints}
    closed = spec.closing_targets(grasp_width)
    holding_f = open_f
    if spec.aperture:
        holding_f = measured_fingers if measured_fingers is not None else spec.closing_targets(grasp_width, squeeze=0.)
    scene.set_joints(dict(current, **holding_f))
    _, tool_rotation = scene.tcp()
    tool_yaw = math.atan2(tool_rotation[1, 0], tool_rotation[0, 0])
    rotation = top_down_rotation(tool_yaw + turn)
    xy = support.position[:2] if place_xy is None else place_xy
    orientation = Rotation.from_matrix(rotation @ scene.attached[1]).as_quat()[[3, 0, 1, 2]]
    placed = obj.at_pose([float(xy[0]), float(xy[1]), 0.], orientation)
    placed.position[2] = support.top + placed.half_extent((0., 0., -1.))
    if not support.supports(placed):
        raise PlanningError('The object projection exceeds the selected support')
    place_centre = np.asarray(placed.position)
    place_point = place_centre - rotation @ scene.attached[0]
    above_place = place_point + [0, 0, lift]
    seeds = _seeds(current, seeds)
    # Only vary the IK initial guess. Keep the actual grasp, commanded
    # orientation, route start and collision-checked descent unchanged.
    over = scene.solve_seeded(above_place, rotation, [over_seed] if over_seed is not None else seeds, holding_f)
    if over is None:
        raise PlanningError('no IK above the support')
    high = _high_vias(scene, above_place, rotation, over, holding_f)
    vias = [{n: s[n] for n in spec.arm_joints} for s in seeds[1:]]
    carry, over = _carry_route(scene, current, over, above_place, rotation, vias, high, holding_f)
    stages = [dict(stage='over_support', waypoints=carry, fingers=closed)]
    lower = scene.straight_line(over, place_point, rotation, holding_f, allow_fingers=True,
                                allow_supports=(support.name,))
    stages.append(dict(stage='lower', waypoints=lower, fingers=closed))
    stages.append(dict(stage='release', waypoints=[dict(lower[-1])], fingers=open_f))
    scene.detach()
    scene.move_object(place_centre, orientation)
    retreat = scene.straight_line(lower[-1], place_point + [0, 0, approach], rotation, open_f, allow_fingers=True)
    stages.append(dict(stage='retreat', waypoints=retreat, fingers=open_f))
    if home is not None:
        above = _high_vias(scene, place_point + [0, 0, approach], rotation, retreat[-1], open_f)
        stages.append(dict(stage='return_home', waypoints=scene.joint_route(retreat[-1], home, above, open_f), fingers=open_f))
    return dict(stages=stages, place_centre=place_centre.tolist(), place_orientation=orientation.tolist())


def _carry_route(scene, current, over, above_place, rotation, vias, high, fingers):
    """Route of the held object to above its support, and the arm pose at its end.

    With ``carry_max_tilt_deg``: the first joint route that keeps the hand
    upright, else straight lines. Only if the arm can do neither may it lean."""
    limit = scene.spec.carry_max_tilt_deg
    if limit:
        for via in high:
            try:
                carry = scene.joint_segment(current, via, fingers, max_tilt_deg=limit, allow_fingers=True)
                return carry + scene.joint_segment(via, over, fingers, max_tilt_deg=limit, allow_fingers=True), over
            except PlanningError:
                continue
        for attempt in (lambda: scene.joint_segment(current, over, fingers, max_tilt_deg=limit, allow_fingers=True),
                        lambda: scene.upright_route(current, above_place, rotation, fingers, allow_fingers=True)):
            try:
                carry = attempt()
                return carry, carry[-1]
            except PlanningError:
                continue
    return scene.joint_route(current, over, vias, fingers, high=high, allow_fingers=True), over


def _high_vias(scene, point, rotation, seed, fingers, heights=(0.10, 0.15, 0.30)):
    """Arm poses with the tool straight above ``point``: detours that clear a table edge.

    0.10 m lifts TIAGo's 9 cm fingertips clear of its block's top and is
    within its reach; 0.15 and 0.30 m are not (2026-11-18)."""
    vias = []
    for height in heights:
        solution = scene.solve(np.asarray(point) + [0, 0, height], rotation, seed, fingers)
        if solution is not None:
            vias.append(solution)
    return vias


def _seeds(current, seeds):
    rng = np.random.default_rng(0)
    return [dict(current)] + [dict(s) for s in seeds] + [
        {n: v + float(rng.uniform(-0.3, 0.3)) for n, v in s.items()} for s in seeds for _ in range(2)]


def plan_pick_place(scene: ArmScene, current: Dict[str, float], obj: Box, support: Box, *,
                    approach=0.10, lift=0.10, seeds: Sequence[Dict[str, float]] = (), place_xy=None, turn=0.,
                    home=None):
    """Stage list [{stage, waypoints (arm joints), fingers}] for one pick and place
    from a fixed base: ``plan_pick`` then ``plan_place`` (default: at the support's centre).
    The wrist may have no room left for the turn: then the next grasp is tried."""
    def set_down(pick):
        return plan_place(scene, pick['stages'][-1]['waypoints'][-1], obj, support, approach=approach, lift=lift,
                          seeds=seeds, grasp_width=pick['grasp_width_m'], place_xy=place_xy, turn=turn, home=home)

    pick = plan_pick(scene, current, obj, approach=approach, lift=lift, seeds=seeds, then=set_down)
    place = pick['then']
    return dict(stages=pick['stages'] + place['stages'], grasp_width_m=pick['grasp_width_m'],
                tool_yaw=pick['tool_yaw'], place_centre=place['place_centre'],
                place_orientation=place['place_orientation'], grasp_point=pick['grasp_point'])


# --- mobile manipulators: where the base stands -------------------------------
def _local(box: Box, point):
    yaw = yaw_of(box.quaternion)
    dx, dy = float(point[0]) - float(box.position[0]), float(point[1]) - float(box.position[1])
    return np.array([math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy])


def from_box_frame(box: Box, local):
    yaw = yaw_of(box.quaternion)
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([box.position[0] + c * local[0] - s * local[1], box.position[1] + s * local[0] + c * local[1]])


def _edges(box: Box):
    """(outward unit normal in the box frame, half extent across, half extent along) per side."""
    hx, hy = float(box.size[0]) / 2.0, float(box.size[1]) / 2.0
    return [(np.array([1.0, 0.0]), hx, hy), (np.array([-1.0, 0.0]), hx, hy),
            (np.array([0.0, 1.0]), hy, hx), (np.array([0.0, -1.0]), hy, hx)]


def box_distance(box: Box, point):
    """2D distance from a point to a box footprint (0 inside)."""
    local = np.abs(_local(box, point)) - np.array([float(box.size[0]), float(box.size[1])]) / 2.0
    return float(np.linalg.norm(np.maximum(local, 0.0)))


def standoff(box: Box, target_xy, reach: float, robot_xy=None):
    """Base pose (x, y, yaw) facing the box side nearest ``target_xy``, ``reach`` m short of it.

    The side is the one with the target closest to its edge; on a tie, the
    side facing ``robot_xy``. Returns (x, y, yaw, depth): depth is how far the
    target lies inside that edge.
    """
    local = _local(box, target_xy)
    robot = _local(box, robot_xy) if robot_xy is not None else np.zeros(2)
    best = None
    for normal, across, _along in _edges(box):
        depth = across - float(normal @ local)
        key = (round(depth, 3), -float(normal @ robot))
        if best is None or key < best[0]:
            best = (key, normal, depth)
    _key, normal, depth = best
    base_local = local + normal * reach
    yaw = yaw_of(box.quaternion) + math.atan2(-normal[1], -normal[0])
    xy = from_box_frame(box, base_local)
    return float(xy[0]), float(xy[1]), math.atan2(math.sin(yaw), math.cos(yaw)), float(depth)


def place_standoff(box: Box, robot_xy, inset: float, reach: float, margin: float = 0.05):
    """Where to set an object down on ``box`` from the side facing ``robot_xy``, and where the base stands.

    The place point is ``inset`` m inside that edge, level with the robot
    along it (kept ``margin`` from the corners). The base faces the edge,
    ``reach`` m from the place point. Returns ((x, y, yaw), (place x, place y)).
    """
    robot = _local(box, robot_xy)
    best = None
    for normal, across, along in _edges(box):
        outside = float(normal @ robot) - across
        if best is None or outside > best[0]:
            best = (outside, normal, across, along)
    _outside, normal, across, along = best
    tangent = np.array([-normal[1], normal[0]])
    offset = max(-(along - margin), min(along - margin, float(tangent @ robot)))
    local = normal * (across - inset) + tangent * offset
    place = from_box_frame(box, local)
    base = from_box_frame(box, local + normal * reach)
    yaw = yaw_of(box.quaternion) + math.atan2(-normal[1], -normal[0])
    return (float(base[0]), float(base[1]), math.atan2(math.sin(yaw), math.cos(yaw))), (float(place[0]), float(place[1]))


def segment_clearance(boxes: Sequence[Box], start, end, step: float = 0.02):
    """Smallest 2D distance from the straight segment start -> end to any box, and that box's name."""
    start, end = np.asarray(start[:2], dtype=float), np.asarray(end[:2], dtype=float)
    steps = max(1, int(math.ceil(float(np.linalg.norm(end - start)) / step)))
    best = (math.inf, None)
    for k in range(steps + 1):
        point = start + (end - start) * k / steps
        for box in boxes:
            distance = box_distance(box, point)
            if distance < best[0]:
                best = (distance, box.name)
    return best


def synchronised(waypoints: List[Dict[str, float]], start: Dict[str, float], rate: float, period: float,
                 caps: Optional[Dict[str, float]] = None, ramp: float = 0.):
    """Densify a waypoint list so no joint moves faster than rate (rad/s) between period-spaced targets.

    ``caps`` (the contract's per-joint rate limits) slows a joint whose cap is
    below ``rate`` to 90 % of that cap: the Stretch 3 lift (0.1 m/s) otherwise
    fell 0.3 m behind its plan and swept the fingers into a table (2026-12-19).

    With ``ramp`` the speed rises and falls over that many seconds, at both
    ends and where the path turns a corner."""
    out, previous = [], dict(start)
    caps = caps or {}
    if ramp:
        return _ramped(waypoints, previous, rate, period, caps, ramp)
    for target in waypoints:
        delta = max(abs(target[n] - previous[n]) / min(rate, CAP_FRACTION * caps.get(n, math.inf)) for n in target)
        steps = max(1, int(math.ceil(delta / period)))
        for k in range(1, steps + 1):
            out.append({n: previous[n] + (target[n] - previous[n]) * k / steps for n in target})
        previous = dict(target)
    return out


def _ramped(waypoints, start, rate, period, caps, ramp):
    """``synchronised`` with a trapezoidal speed over each run of waypoints without a corner."""
    names = list(waypoints[0])
    limits = np.array([min(rate, CAP_FRACTION * caps.get(n, math.inf)) for n in names])
    previous, runs = np.array([start[n] for n in names]), []
    for target in waypoints:
        point = np.array([target[n] for n in names])
        step = (point - previous) / limits
        seconds = float(np.abs(step).max())
        if seconds < 1e-9:
            continue
        heading = step / np.linalg.norm(step)
        if not runs or heading @ runs[-1]['heading'] < .9:
            runs.append(dict(times=[0.], points=[previous]))
        runs[-1]['heading'] = heading
        runs[-1]['times'].append(runs[-1]['times'][-1] + seconds)
        runs[-1]['points'].append(point)
        previous = point
    out = []
    for run in runs:
        full = run['times'][-1]                  # seconds at full speed
        rise = min(ramp, math.sqrt(full * ramp))
        total = full * ramp / rise + rise
        steps = max(1, int(math.ceil(total / period)))
        for k in range(1, steps + 1):
            t = total * k / steps
            left = total - t
            if t < rise:
                done = t * t / (2 * ramp)
            elif left < rise:
                done = full - left * left / (2 * ramp)
            else:
                done = (t - rise / 2) * rise / ramp
            point = [float(np.interp(done, run['times'], column)) for column in zip(*run['points'])]
            out.append(dict(zip(names, point)))
    return out or [dict(waypoints[-1])]
