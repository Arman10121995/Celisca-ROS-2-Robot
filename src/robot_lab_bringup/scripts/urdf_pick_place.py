#!/usr/bin/env python3
"""Pick and place for a URDF arm on any backend (ROADMAP R5.7, R5.9).

The plan comes from robot_lab_mujoco.arm_pick_place: a private MuJoCo
kinematics and collision model of the robot URDF and the world's static
boxes. It executes through the shared articulation contract
(``/molar/articulation/{state,command,heartbeat,stop}``). Object poses come
from simulator truth on ``/simulation/free_bodies`` (MuJoCo, PyBullet),
or, for the grasp of a mobile fetch, from the robot's RGB-D camera
(``"pose_source": "rgbd"``, below).

**Interface**

- ``/pick_place/request`` (String JSON ``{object, support, lift, approach}``)
  starts one task. A task is only ever started by an explicit request.
  A fixed-base arm also takes ``place_offset`` ([dx, dy] m from the
  support's centre, in the support's frame) and ``place_turn`` (rad, about
  the vertical, relative to the heading the object is held at).
- ``/pick_place/stop`` (Trigger) stops the task and the articulation.
- ``/pick_place/state`` (String JSON, 2 Hz) reports the phase, stage,
  message, the objects and supports, and the last result.

**Execution**

- Arm and finger targets go out every ``PERIOD`` s, densified so that no
  joint is asked for more than ``RATE`` rad/s (below the contract's caps).
  Each stage then waits until the measured joints settle.

**Judged by truth**

- **Grasp:** after closing, the fingers stop on the object.
- **Lift:** the object rises with the tool and keeps its offset to it.
- **Release:** after the retreat, the object rests on the selected support:
  at its top, inside its footprint, not moving.
- **Return Home** (``"return_home": true``, fixed-base arms): the arm goes
  Home around the placed object, which must stay where it was released.

**Mobile manipulators** (profile ``pick_place.mobile``; R5.9)

- One request fetches the object: drive to a standoff at the object's
  table, pick, back off, carry to the support, place, back off.
- **Transit legs** go through Nav2 (``navigate_to_pose``, in the ``map``
  frame) when its action server is up, i.e. in Nav mode with localization.
  The run-up point is only a hand-off: once localization (``/amcl_pose``)
  puts the base within ``NAV2_HANDOFF`` of it, the goal is cancelled and
  docking starts (DWB circled the 7 cm goal tolerance for minutes).
  On heightmap maps Nav2's paths are checked for slope before the base moves.
  Otherwise they are straight segments on ``/cmd_vel``, steered by the
  ground-truth base pose (``/odom/ground_truth``), and must keep their
  clearance to every table, or the request is refused. A request can force
  the straight legs with ``"transit": "straight"``.
- **Docking legs** normally use the simulated base pose. F100 Navigation
  uses the map-to-base transform until the laser sees the whole table
  edge. The laser is required for the final 12 cm, the stopped-pose check
  and both reverse legs. With the overhead survey both arm plans use
  laser x/y/yaw. Height and independent safety checks use simulator data.
- While Nav2 carries the object, the costmap footprint is the convex hull
  of the base circle and a strip out to the held object, so the controller
  checks the arm and object too; afterwards it returns to the base circle. The receipt records, at each Nav2 arrival, the pose error
  to the goal and the localization error (``/amcl_pose`` against truth).
- Each arm phase is planned on arrival from the measured base pose.
- The base and the arm never move together. The node sends no base command
  while the articulation is active, and no arm target while the base moves.
  The articulation contract also enforces this (``base_inhibited``, and a
  hold when the base moves). The receipt records both directions.
- While carrying, the object must keep its pose relative to the base.

**Camera object pose** (``"pose_source": "rgbd"``, mobile profiles with a
``pick_place.look`` head pose)

- In F100 Navigation the overhead camera first locates the pickup for
  route planning, then measures it again after docking for the grasp.
- A ``look`` phase after the drive to the object points the head at the
  table (``look`` joint targets), waits ``LOOK_SETTLE`` s after the head
  settles, then fits the object in RGB-D frames with
  ``robot_lab_utils.rgbd_boxes.estimate_primitive``: a declared colour and size
  (``rgbd_targets.yaml`` or ``rgbd_boxes.yaml`` next to the world's ``worlds/`` folder), depth,
  calibration and the camera transform (TF from the base frame, the base
  pose from ``/odom/ground_truth`` as for the arm plan).
- ``LOOK_FRAMES`` consecutive estimates within ``LOOK_SPREAD`` of their
  median make the object pose. Its grasp is planned from that pose. The
  place is planned from the object's grasp-time offset to the tool, carried
  by the measured arm, not from truth.
- Simulator truth still chooses the table and standoff (the "go to that
  table" hint) and judges every stage. The receipt records the estimate's
  error against truth.
- The node subscribes to the RGB-D streams only during a look phase. The
  PyBullet and Isaac cameras render only for subscribers, and rendering
  halves PyBullet's speed for the rest of the task.
- With ``pick_place.held_look`` (a robot with a wrist camera, the Stretch 3
  gripper D405) a ``held_look`` phase after the carry fits the held object's
  top face in the wrist camera (``estimate_primitive(held=True)``) and
  replaces the grasp-time offset with that measurement before the place is
  planned. ``held_look.grasp_raise_m`` grips that much above the object's
  centre so the camera sees its whole top. An offset change above
  ``HELD_LOOK_MAX_CORRECTION`` stops the task.

**Stopping and receipts**

- Stop, a stale articulation state, a lost plant or a failed check ends the
  task with Stop.
- Each task writes a JSON receipt under ``$ROBOT_LAB_RUNTIME_ROOT/pick-place/``.
"""
from collections import deque
from dataclasses import replace
import json
import math
import os
import signal
import time
from pathlib import Path

import numpy as np
from robot_lab_utils.carried_payload import TRANSPORT_M as CARRY_DRIFT, covers_payload, encoder_center, payload_envelope
import rclpy
from action_msgs.msg import GoalStatus
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from geometry_msgs.msg import Point32, Polygon, PolygonStamped, PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.action import ActionClient
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

PERIOD = 0.1            # s between targets while moving
RATE = 0.3              # rad/s, below the arm channels' 0.35 cap
SETTLE_TOLERANCE = 0.01  # rad
STAGE_TIMEOUT = 30.0    # s per stage
STAGE_WALL_BACKSTOP = 120.0  # s when waypoints and their deadline use simulation time
FINGER_STILL_WINDOW = 0.5   # s: fingers count as stopped when they move
FINGER_STILL_SPAN = 0.0005  # m (or rad) less than this within the window
CALIBRATED_CLOSE_RATE = 0.10  # rad/s near a loose object
PAD_SETTLE_SAMPLES = 3
PAD_SETTLE_MAX_GAP = 0.25  # s between independent contact samples
PAD_SETTLE_DRIFT = 0.003  # m over the contact window
PAD_LOSS_TIMEOUT = 0.5  # s of continuous loss of bilateral contact
REAPPROACH_MIN_SHIFT_M = .005
REAPPROACH_MAX_SHIFT_M = .05
STATE_STALE = 1.0       # s
# Base driving (mobile profiles): below TIAGo's 0.2 m/s, 0.4 rad/s limits.
DRIVE_SPEED = 0.15      # m/s
TURN_SPEED = 0.3        # rad/s
POSITION_TOLERANCE = 0.03   # m
YAW_TOLERANCE = 0.03        # rad
DRIVE_TIMEOUT = 240.0   # s per drive phase (Nav2 transit legs took 65-75 s under load)
DRIVE_WALL_BACKSTOP = 4.0  # x DRIVE_TIMEOUT of wall time, when the phase is timed on the simulation clock
TRACE_PERIOD = 0.5      # s between stability samples in the receipt
STILL_SPEED = 0.01      # m/s and rad/s: the base counts as stopped
HOLONOMIC_DOCK_CAPTURE_M = .12
HOLONOMIC_DOCK_SPEED_MPS = .045
HOLONOMIC_DOCK_TURN_RPS = .12
PREGRASP_REPLAN_M = .002  # Account for millimetre-scale drift during approach.
PREGRASP_RECHECK_M = .004
PREGRASP_MAX_DRIFT_M = .03
PREGRASP_MAX_REPLANS = 2
GRASP_ALIGN_TOLERANCE_M = .002
GRASP_ALIGN_MAX_M = .008
GRASP_ALIGN_FEEDBACK_AGE_S = .8
GRASP_ALIGN_TIMEOUT_S = 4.
GRASP_ALIGN_MIN_IMPROVEMENT_M = .0005  # Isaac F100: a second correction improved 3.23 -> 2.34 mm (2026-11-22)
GRASP_ALIGN_MAX_CORRECTIONS = 3
GRASP_ALIGN_OPEN_TOLERANCE_RAD = .005
OPEN_JAW_APPROACH_STAGES = ('above_object', 'down_to_grasp', 'align_grasp')
GRASP_ALIGN_RISE_M = .025          # raised alignment: the F100 has no IK 60 mm above the grasp at full reach
GRASP_ALIGN_STOPPED_TOLERANCE = .02  # rad: a stopped arm this near its align target counts as settled
COMPOUND_MOTION_TOLERANCE_M = .005
NAV2_PATH_TIMEOUT = 20.0   # s for one path from Nav2's planner before the task starts
NAV2_MIN_LEG = 0.5      # m: shorter transit legs stay straight (DWB circles on tiny paths)
NAV2_HANDOFF = 0.15      # m: localization this close to the run-up point hands over to docking
NAV2_HANDOFF_TIMEOUT = 12.0  # s: await terminal action and measured base stop
NAV2_FOOTPRINT_TIMEOUT = 12.0  # s: allow both costmaps to acknowledge a loaded footprint
NAV_BASE_RADIUS = 0.3   # m, the Nav2 overlay's robot_radius (asset_pal_tiago.yaml)
POSE_SOURCES = ('truth', 'rgbd')
LOOK_TOLERANCE = 0.02   # rad: the head counts as on its look target
LOOK_SETTLE = 0.5       # s after the head settles before frames count
LOOK_FRAMES = 3         # consecutive RGB-D estimates for one object pose
LOOK_SPREAD = 0.01      # m: those estimates must lie this close to their median
LOOK_TIMEOUT = 30.0     # s for the look phase
HELD_LOOK_MAX_CORRECTION = 0.03  # m: a larger held-object offset change is a failed fit or a lost grip
LIMIT_OVERSHOOT = 0.01  # The articulation controller faults beyond this.
MOBILE_DEFAULTS = dict(reach=0.62, max_depth=0.3, back_off=0.6, approach_run=0.6, base_radius=0.35,
                       carry_radius=0.85, place_inset=0.15, nav_footprint_padding=0.01)


def _now():
    return time.monotonic()


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _plain(value):
    """JSON fallback for numpy scalars and arrays in check results."""
    return value.tolist() if hasattr(value, 'tolist') else str(value)


def _intersect_arm_limits(limits, source):
    """Keep IK inside both the collision model and the controller's envelope."""
    for name, (lower, upper) in source.items():
        # MjSpec.to_xml() rounds TIAGo's -2.094395102... to -2.0944.
        # Leave room for floating point error in the interpolated endpoint.
        lo, hi = limits[name]
        lo, hi = max(lo, lower), min(hi, upper)
        if not math.isfinite(lo) or not math.isfinite(hi) or lo >= hi:
            raise ValueError('No common planning and control range for ' + name)
        margin = min(1e-10, (hi - lo) / 4)
        limits[name] = (lo + margin, hi - margin)


def _within_limits(positions, limits):
    """Bring a joint that measures a hair past its stop back inside.

    PyBullet let a resting wrist read 6e-8 rad past its limit. The controller
    refuses every target of a message with one value out of range.
    """
    clipped = {}
    for name, value in positions.items():
        lower, upper = limits[name]
        clipped[name] = min(max(value, lower), upper)
        if abs(clipped[name] - value) > LIMIT_OVERSHOOT:
            raise ValueError(f'{name} measures {value:.4f}, outside its limits {lower:.4f} to {upper:.4f}')
    return clipped


def _primitive_collision_size(shape):
    kind, size = shape['type'], shape.get('size', [])
    if kind == 'sphere':
        return [2 * size[0]] * 3
    if kind == 'cylinder':
        return [2 * size[0], 2 * size[0], size[1]]
    return size


def _drive_footprint(obstacle):
    from robot_lab_mujoco.arm_pick_place import Box, yaw_of

    yaw = yaw_of(obstacle.quaternion)
    c, s = math.cos(yaw), math.sin(yaw)
    axes = np.array(((c, s, 0.), (-s, c, 0.)))
    footprint = [2 * max(obstacle.half_extent(axis), obstacle.half_extent(-axis)) for axis in axes]
    return Box(obstacle.name, obstacle.position, (math.cos(yaw/2), 0., 0., math.sin(yaw/2)),
               (*footprint, obstacle.size[2]))


def _place_on_support(scene, start, obj, support, xy, base, inset_search, seed_joint=None, **options):
    """Try nearby placements on the selected support, with every collision check active."""
    from robot_lab_mujoco.arm_pick_place import PlanningError, plan_place
    if not inset_search:
        return plan_place(scene, start, obj, support, place_xy=xy, **options), xy, []
    # The task specifies a support. Try a shorter reach first, then
    # small shifts along the edge.
    offsets = [(0., 0.), (-.025, 0.), (0., -.03), (0., .03), (-.045, 0.)]
    attachment = scene.attached
    depths = dict(scene.held_jaw_depths)
    c, s = math.cos(base[3]), math.sin(base[3])
    failures = []
    attempts = [(dx, dy, None) for dx, dy in offsets]
    if seed_joint:
        if seed_joint not in start or seed_joint not in scene.limits:
            raise PlanningError('Unknown placement seed joint')
        # A redundant arm can reach the same tool pose with a different
        # elbow swivel. Try the original point before shifting inwards.
        low, high = scene.limits[seed_joint]
        seeds = [dict(start, **{seed_joint: start[seed_joint] + delta})
                 for delta in (.35, -.35) if low <= start[seed_joint] + delta <= high]
        attempts.extend((dx, 0., seed) for dx in (0., -.025) for seed in seeds)
    for dx, dy, seed in attempts:
        point = [xy[0] + c*dx - s*dy, xy[1] + s*dx + c*dy]
        try:
            plan = plan_place(scene, start, obj, support, place_xy=point, over_seed=seed, **options)
            if seed is not None:
                plan['placement_ik_seed'] = {seed_joint: seed[seed_joint]}
            return plan, point, failures
        except PlanningError as exc:
            failures.append(dict(point=point, reason=str(exc), over_seed=seed))
            # The retreat planner can fail after detaching in the private
            # scene. Restore the original grasp for the next full plan.
            scene.attached = attachment
            scene.held_jaw_depths = depths.copy()
            scene.set_joints(dict(start, **options['measured_fingers']))
    raise PlanningError('No collision-free placement on support: ' + str(failures))


def partition_transit(boxes, start, end, clearance, footprint=None):
    """Align before the two-room opening and finish crossing before turning.

    Only the named opposing partition panels define this corridor. Both
    staging poses are full Nav2 goals with the loaded costmaps active.
    """
    sides = {b.name: b for b in boxes if b.name in ('partition_west', 'partition_east')}
    if len(sides) != 2:
        return []
    west, east = sides['partition_west'], sides['partition_east']
    if (abs(west.position[1] - east.position[1]) > .001
            or any(abs(panel.rotation()[0, 0]) < .99999 for panel in (west, east))):
        return []
    y = west.position[1]
    if (start[1] - y) * (end[1] - y) >= 0.:
        return []
    left, right = west.position[0] + west.size[0] / 2., east.position[0] - east.size[0] / 2.
    if left >= right:
        raise ValueError('The partition has no open passage')
    x = (left + right) / 2.
    gap = max(1., clearance + .15) + max(west.size[1], east.size[1]) / 2.
    sign = 1 if end[1] > start[1] else -1
    if min(abs(start[1] - y), abs(end[1] - y)) < gap:
        return []
    # Centre the actual loaded hull. A side-mounted arm can extend well
    # beyond the base on just one side (TIAGo reached +0.529 and -0.300 m).
    # At heading +/- pi/2 a point's world x is base_x - sign * local_y.
    entry_gap = gap
    if footprint is not None:
        lateral = [float(point[1]) for point in footprint]
        if len(lateral) < 3 or not all(math.isfinite(v) for v in lateral):
            raise ValueError('Invalid loaded footprint at the passage')
        if max(lateral) - min(lateral) >= right - left:
            raise ValueError('Loaded footprint is too wide for the passage')
        x += sign * (max(lateral) + min(lateral)) / 2.
        # Leave room to converge on the straight path before the leading
        # edge of a long load reaches the wall. Keep the exit and dock fixed.
        forward = [float(point[0]) for point in footprint]
        if not all(math.isfinite(v) for v in forward):
            raise ValueError('Invalid forward reach at the passage')
        lead = max(forward) + .60 + max(west.size[1], east.size[1]) / 2.
        entry_gap = max(gap, min(lead, abs(start[1] - y) - .15))
    return [dict(x=x, y=y + sign * offset, yaw=sign * math.pi / 2., nav2=True, passage=label)
            for offset, label in ((-entry_gap, 'entry'), (gap, 'exit'))]


class PickPlace(Node):
    steady_command_timer = False
    workcell_rgbd = False
    min_close_pad_force = 0.
    close_preloads = None
    close_max_deflection = None
    object_closure = None
    dock_base_z = None
    room_laser = False

    def __init__(self):
        super().__init__('urdf_pick_place')
        for name, default in (('model_path', ''), ('articulation_config', ''), ('pick_place_config', ''),
                              ('world_path', ''), ('rgbd_bindings', ''), ('base_x', 0.0), ('base_y', 0.0), ('base_z', 0.0),
                              ('base_yaw', 0.0), ('workcell_rgbd', False), ('rgbd_simulator', ''),
                              ('steady_command_timer', False)):
            self.declare_parameter(name, default)
        self.config = json.loads(self.get_parameter('pick_place_config').value)
        articulation = json.loads(self.get_parameter('articulation_config').value)
        from robot_lab_mujoco.arm_pick_place import ArmSpec
        self.spec = ArmSpec.from_config(self.config)
        self.arm_limits = {name: (float(joint['lower']), float(joint['upper']))
                           for name, joint in articulation['joints'].items() if name in self.spec.arm_joints}
        # Waypoints never outpace a joint's contract rate cap (the Stretch 3 lift).
        self.rate_caps = {name: float(spec['max_velocity']) for name, spec in articulation['joints'].items()}
        self.seeds = [{name: float(articulation['home'][name]) for name in self.spec.arm_joints}]
        for pose in self.config.get('arm_seeds', ()):
            seed = dict(zip(self.spec.arm_joints, map(float, pose), strict=True))
            if not all(articulation['joints'][name]['lower'] <= value <= articulation['joints'][name]['upper']
                       for name, value in seed.items()):
                raise ValueError('Arm seed exceeds the source joint bounds')
            self.seeds.append(seed)
        # Coupled followers (the second Panda finger) are measured, not commanded.
        self.finger_masters = [n for n in self.spec.finger_joints if n in articulation['joints']]
        if self.spec.pad_geoms:
            from robot_lab_utils.urdf_articulation import grip_aperture_samples
            if len(self.finger_masters) != 1 or set(self.spec.pad_geoms) != set(
                    articulation.get('grip_contact_geoms', {}).values()):
                raise ValueError('Calibrated grasp requires one shaft and its two measured pads')
            self.spec.aperture = grip_aperture_samples(articulation, self.finger_masters[0])
            if not self.spec.aperture:
                raise ValueError('Calibrated grasp requires a shaft aperture curve')
        elif self.config.get('grip_aperture_close'):
            # Close to the object's width less a small squeeze, not to the stop:
            # two saturated finger servos push equally anywhere, and on Isaac the
            # Stretch jaws drifted 18 mm off-centre with the block (2026-12-19).
            from robot_lab_utils.urdf_articulation import grip_aperture_samples
            if len(self.finger_masters) != 1:
                raise ValueError('An aperture-targeted close requires one finger shaft')
            self.spec.aperture = grip_aperture_samples(articulation, self.finger_masters[0])
            if not self.spec.aperture:
                raise ValueError('An aperture-targeted close requires a shaft aperture curve')
        self.min_pad_force = float(self.config.get('min_pad_force_n', .1))
        if not math.isfinite(self.min_pad_force) or self.min_pad_force <= 0.:
            raise ValueError('Grasp pad normal load threshold must be finite and positive')
        self.min_close_pad_force = float(self.config.get('min_close_pad_force_n', self.min_pad_force))
        if not math.isfinite(self.min_close_pad_force) or self.min_close_pad_force < self.min_pad_force:
            raise ValueError('Pre-lift pad load must be finite and at least the hold threshold')
        self.close_preloads = {name: float(value) for name, value in
                               self.config.get('min_close_pad_force_by_object_n', {}).items()}
        if any(not math.isfinite(v) or v < self.min_close_pad_force for v in self.close_preloads.values()):
            raise ValueError('Object preloads must be finite and at least the configured pre-lift pad load')
        self.close_pad_force = self.config.get('close_pad_force_n')
        if self.close_pad_force is not None:
            self.close_pad_force = float(self.close_pad_force)
            if (not self.spec.pad_geoms or not math.isfinite(self.close_pad_force)
                    or self.close_pad_force < self.min_close_pad_force):
                raise ValueError('Force-limited closure needs calibrated pads and a load at least as high as the hold threshold')
        self.close_max_deflection = limit = self.config.get('close_max_deflection_rad')
        if limit is not None and (self.close_pad_force is None or not 0. < limit <= .05):
            raise ValueError('Shaft deflection limiting requires force-limited closure and 0–0.05 rad')
        self.object_closure = self.config.get('bilateral_close_by_object', {})
        for name, settings in self.object_closure.items():
            target, lead = settings['force_n'], settings['max_deflection_rad']
            if (limit is None or not limit <= lead <= .05 or not math.isfinite(target)
                    or target < self.close_preloads.get(name, self.min_close_pad_force)):
                raise ValueError('Invalid bilateral closure force or shaft deflection for ' + name)
        if self.close_pad_force is not None and any(
                self.close_pad_force < value and name not in self.object_closure
                for name, value in self.close_preloads.items()):
            raise ValueError('Closure force must reach the configured pre-lift pad load')
        self.base = tuple(float(self.get_parameter(k).value) for k in ('base_x', 'base_y', 'base_z', 'base_yaw'))
        self.room_laser = os.environ.get('ROBOT_LAB_TIAGO_TABLE_LASER') == '1'
        self.object_shapes = {}
        self.object_collision_frames = {}
        self.supports, self.object_sizes = self._world_boxes()
        from robot_lab_adapter.legged_training import _package_map
        from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
        urdf = Path(self.get_parameter('model_path').value).read_text()
        self.robot_mjcf = _build_mjcf_from_urdf(urdf, _package_map(urdf), robot_name='pick_place_robot')
        self.truth, self.truth_at = {}, -math.inf
        self.state, self.state_at = {}, -math.inf
        self.task = None
        self.stopping_nav = None
        self.carried_footprint = None
        self.last_result = None
        self.message = 'Select an object and a support, then request a pick and place.'
        self.mobile = dict(MOBILE_DEFAULTS, **self.config['mobile']) if self.config.get('mobile') else None
        if self.mobile and Path(self.get_parameter('world_path').value or '').stem in self.mobile.get('fixed_base_maps', ()):
            # A map laid out for the arm alone (Stretch 3: stretch_side_reach) keeps the fixed-base pick.
            self.mobile = None
        if self.room_laser:
            if (not self.mobile or self.spec.tool_body != 'arm_7_link'
                    or Path(self.get_parameter('world_path').value).stem != 'mobile_fetch_lab_rooms'
                    or self.get_parameter('rgbd_simulator').value != 'mujoco'):
                raise ValueError('Experimental TIAGo laser docking requires the MuJoCo two-room lab')
            self.mobile.update(nav_table_laser='base_laser_link', dock_base_z_m={'pick': 0., 'place': 0.})
        self.dock_base_z = (self.mobile or {}).get('dock_base_z_m')
        if self.dock_base_z is not None and (
                not isinstance(self.dock_base_z, dict) or set(self.dock_base_z) != {'pick', 'place'}
                or any(type(z) not in (int, float) or not -.02 <= z <= .02 for z in self.dock_base_z.values())):
            raise ValueError('Flat-floor docking requires finite pick and place base heights within 20 mm of zero')
        self.dock_tolerance = float((self.mobile or {}).get('dock_position_tolerance', POSITION_TOLERANCE))
        # A side-reaching arm turns its heading error into lateral tool error:
        # 1.7 deg at the Stretch 3's 0.5 m reach is 15 mm, most of its wrist's range.
        self.dock_yaw_tolerance = float((self.mobile or {}).get('dock_yaw_tolerance', YAW_TOLERANCE))
        if not .005 <= self.dock_yaw_tolerance <= YAW_TOLERANCE:
            raise ValueError('Docking heading tolerance must be between 0.005 and %g rad' % YAW_TOLERANCE)
        if not .005 <= self.dock_tolerance <= POSITION_TOLERANCE:
            raise ValueError('Docking position tolerance must be between 5 and 30 mm')
        if self.mobile:
            alignment_tolerance = float(self.mobile.get('grasp_alignment_tolerance_m', GRASP_ALIGN_TOLERANCE_M))
            if not GRASP_ALIGN_MIN_IMPROVEMENT_M <= alignment_tolerance <= GRASP_ALIGN_TOLERANCE_M:
                raise ValueError('Live grasp alignment tolerance must be between 0.5 and 2 mm')
            speed_scale = float(self.mobile.get('carry_drive_speed_scale', 1.0))
            ramp_seconds = float(self.mobile.get('carry_drive_ramp_seconds', 0.0))
            caps = self.mobile.get('loaded_turn_cap_by_object', {})
            if not isinstance(caps, dict) or any(type(v) not in (int, float) or not 0. < v <= TURN_SPEED
                                                 for v in caps.values()):
                raise ValueError('Loaded turn limits must be positive and within the drive turn limit')
            dock_speed_floor = float(self.mobile.get('dock_linear_speed_floor_mps', 0.0))
            if not 0.0 < speed_scale <= 1.0 or not math.isfinite(ramp_seconds) or ramp_seconds < 0.0:
                raise ValueError('Loaded direct drive requires a speed scale in (0, 1] and a nonnegative ramp')
            if not 0.0 <= dock_speed_floor <= HOLONOMIC_DOCK_SPEED_MPS:
                raise ValueError('Precision docking speed floor must be within the holonomic docking speed cap')
            self.mobile.update(carry_drive_speed_scale=speed_scale, carry_drive_ramp_seconds=ramp_seconds,
                               dock_linear_speed_floor_mps=dock_speed_floor,
                               grasp_alignment_tolerance_m=alignment_tolerance)
        self.base_pose, self.base_twist, self.base_at = None, (0.0, 0.0), -math.inf
        if self.mobile:
            self.create_subscription(Odometry, '/odom/ground_truth', self._on_odom, 10)
            self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 1)
            from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
            self.follow_action = FollowPath
            self.follow_client = ActionClient(self, FollowPath, 'follow_path')
            self.nav_action = NavigateToPose
            self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
            self.path_action = ComputePathToPose
            self.path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
            self.nav_plan = None
            self.create_subscription(NavPath, '/plan', self._on_nav_plan, 1)
            self.nav_active_client = self.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
            self.nav_active, self.nav_active_call = False, None
            self.footprint_pubs = [self.create_publisher(Polygon, topic, 1) for topic in
                                   ('/local_costmap/footprint', '/global_costmap/footprint')]
            from rclpy.qos import qos_profile_sensor_data
            from robot_lab_utils.footprint_receipts import FootprintReceipts
            self.footprint_receipts = FootprintReceipts(padding=float(self.mobile['nav_footprint_padding']))
            for consumer in ('local', 'global'):
                self.create_subscription(PolygonStamped, f'/{consumer}_costmap/published_footprint',
                    lambda msg, source=consumer: self._on_footprint(source, msg), qos_profile_sensor_data)
            self.amcl_pose, self.amcl_at = None, -math.inf
            self.amcl_stamp = None
            self.odom_history = deque(maxlen=512)
            self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)
            if self.mobile.get('nav_table_laser'):
                from sensor_msgs.msg import LaserScan
                from robot_lab_utils.sim_frames import offset_from_root
                self.dock_mount = offset_from_root(urdf, self.mobile['nav_table_laser'])
                if self.dock_mount is None:
                    raise ValueError('Table docking requires a mounted laser')
                self.dock_scan = None
                self.create_subscription(LaserScan, '/scan', self._on_dock_scan, qos_profile_sensor_data)
        self.base_frame = None
        self.look = dict(self.config.get('look') or {})
        self.held_look = dict(self.config.get('held_look') or {})
        if set(self.held_look) - {'grasp_raise_m'} or not 0. <= float(self.held_look.get('grasp_raise_m', 0.)) <= .1:
            raise ValueError('held_look takes grasp_raise_m within 0-0.1 m')
        self.rgbd_bindings = self._rgbd_bindings()
        self.workcell_rgbd = self.get_parameter('workcell_rgbd').value
        if self.workcell_rgbd and self.mobile and (not self.config.get('overhead_pickup') or self.look or self.held_look):
            raise ValueError('Mobile overhead pickup requires a dedicated profile without head or wrist moves')
        self.rgbd_enabled = bool(self.rgbd_bindings and (self.workcell_rgbd or (self.mobile and self.look)))
        self.camera = {}
        if self.rgbd_enabled or (self.mobile and self.mobile.get('nav_table_laser')):
            from tf2_ros import Buffer, TransformListener
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
        if self.rgbd_enabled:
            from rclpy.qos import qos_profile_sensor_data
            from robot_lab_utils.camera_model import OAKD, PICKUP_RGBD, WRIST_RGBD
            from sensor_msgs.msg import CameraInfo, Image
            self.camera_qos, self.camera_subs, self.camera_kind = qos_profile_sensor_data, [], None
            self.camera_topics = {kind: (('rgb', topics['rgb_topic'], Image), ('depth', topics['depth_topic'], Image),
                                         ('info', topics['info_topic'], CameraInfo))
                                  for kind, topics in (('head', OAKD), ('wrist', WRIST_RGBD), ('pickup', PICKUP_RGBD))}
        self.create_subscription(String, '/simulation/free_bodies', self._on_truth, 10)
        # Optional truth for the tool and finger links (Isaac: trace_links).
        self.link_poses, self.link_poses_at = {}, -math.inf
        self.create_subscription(String, '/simulation/link_poses', self._on_link_poses, 10)
        self.create_subscription(String, '/molar/articulation/state', self._on_state, 10)
        self.create_subscription(String, '/pick_place/request', self._on_request, 1)
        self.command_pub = self.create_publisher(String, '/molar/articulation/command', 1)
        self.heartbeat_pub = self.create_publisher(Empty, '/molar/articulation/heartbeat', 1)
        self.state_pub = self.create_publisher(String, '/pick_place/state', 1)
        self.stop_client = self.create_client(Trigger, '/molar/articulation/stop')
        self.create_service(Trigger, '/pick_place/stop', self._on_stop)
        self.steady_command_timer = self.get_parameter('steady_command_timer').value
        timer_clock = Clock(clock_type=ClockType.STEADY_TIME) if self.steady_command_timer else self.get_clock()
        self.create_timer(PERIOD, self._tick, clock=timer_clock)
        self.create_timer(0.5, self._publish_state, clock=timer_clock)
        root = Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime')) / 'pick-place'
        root.mkdir(parents=True, exist_ok=True)
        self.receipts = root

    # --- inputs ---------------------------------------------------------------
    def _world_boxes(self):
        """Keep physical obstacles separate from selectable level supports."""
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
        from robot_lab_mujoco.arm_pick_place import Box, CompoundPayload, MeshObstacle
        from robot_lab_utils.sdf_world import extract_dynamic_bodies, extract_static_shapes, uri_resolver
        path = self.get_parameter('world_path').value
        self.authored_payloads = {}
        self.arm_obstacles = []
        self.drive_obstacles = []
        self.drive_terrain = []
        self.compound_shapes, self.compound_poses = {}, {}
        self.compound_payloads = {}
        self.scene_error = ''
        if not path or not os.path.isfile(path):
            return {}, {}
        sizes = {}
        config = getattr(self, 'config', {})
        payloads = {} if config.get('mobile') else config.get('compound_payloads', {})
        try:
            model_dirs = (str(Path(get_package_share_directory('robot_lab_maps')) / 'models'),)
        except PackageNotFoundError:
            model_dirs = ()
        resolve = uri_resolver(model_dirs=model_dirs, package_share=get_package_share_directory)
        for body in extract_dynamic_bodies(path, resolve_mesh=resolve):
            shape = body['shape']
            name = body['name']
            if shape is None or shape['type'] == 'mesh':
                parts = []
                try:
                    for part in body['shapes']:
                        part_name = part.get('collision_name', name)
                        if part['type'] == 'mesh':
                            parts.append(MeshObstacle.from_sdf(part_name, part))
                        else:
                            parts.append(Box(part_name, part['position'], part['orientation'],
                                             _primitive_collision_size(part), part['type']))
                except (OSError, ValueError, RuntimeError) as exc:
                    self.scene_error = f'Could not build collision hull for {name}: {str(exc).splitlines()[0]}'
                    continue
                self.compound_shapes[name] = parts
                if name in payloads:
                    matches = [index for index, part in enumerate(parts) if part.name == payloads[name]]
                    if len(matches) != 1 or parts[matches[0]].shape not in ('box', 'cylinder'):
                        raise ValueError(f'{name!r} needs a unique box or cylinder grasp collider')
                    payload = CompoundPayload(name, (0., 0., 0.), (1., 0., 0., 0.), (), 'compound',
                                              parts=tuple(parts), grasp_index=matches[0])
                    payload.size = [payload.half_extent(axis) + payload.half_extent(-axis) for axis in np.eye(3)]
                    self.compound_payloads[name] = payload
                    sizes[name] = payload.size
                    self.object_shapes[name] = 'compound'
                continue
            if shape['type'] == 'box':
                sizes[name] = list(shape['size'])
            elif shape['type'] == 'cylinder':
                # Cylinder bounds are expressed in the object's local frame.
                radius, length = (float(v) for v in shape['size'][:2])
                sizes[name] = [2 * radius, 2 * radius, length]
                self.object_shapes[name] = 'cylinder'
            else:
                continue
            self.object_collision_frames[name] = (shape['position'], shape['orientation'])
            if self.room_laser:
                from robot_lab_utils.sdf_world import compose
                xyz, quat = compose((body['position'], body['orientation']), self.object_collision_frames[name])
                self.authored_payloads[name] = [*xyz, *quat]
        shapes, skipped = extract_static_shapes(path, resolve, collision_only=True, exclude_dynamic=True,
                                                exclude_dynamic_meshes=True)
        collision_errors = ('unresolved mesh ', 'unresolved heightmap ') if config.get('mobile') else ('unresolved mesh ',)
        self.scene_error = self.scene_error or next((note for note in skipped if note.startswith(collision_errors)), '')
        boxes = {}
        for index, shape in enumerate(shapes):
            kind = shape['type']
            name = shape['model']
            if kind == 'heightmap' and config.get('mobile'):
                from robot_lab_utils.heightfield import TerrainClearance

                try:
                    slope = float(config['mobile'].get('max_direct_terrain_slope_deg', 0.))
                    self.drive_terrain.append(TerrainClearance(shape, slope))
                except (OSError, ValueError) as exc:
                    self.scene_error = f'Could not check direct-drive terrain {name}: {exc}'
                continue
            if kind not in ('box', 'sphere', 'cylinder', 'mesh'):
                continue
            size = _primitive_collision_size(shape)
            if kind == 'mesh':
                try:
                    obstacle = MeshObstacle.from_sdf(name, shape)
                except (OSError, ValueError, RuntimeError) as exc:
                    self.scene_error = 'Could not build collision hull for %s: %s' % (name, str(exc).splitlines()[0])
                    continue
                size = obstacle.size
            else:
                if not all(math.isfinite(value) and value > 0. for value in size):
                    continue
                obstacle = Box(name, shape['position'], shape['orientation'], size, kind)
            level = kind == 'box' and obstacle.rotation()[2, 2] >= math.cos(math.radians(.5))
            obstacle.floor = level and max(size[:2]) >= 2. and obstacle.top <= .03
            if not obstacle.floor:
                self.drive_obstacles.append(_drive_footprint(obstacle))
            if level and max(size[:2]) < 2. and size[2] < 1.2:
                previous = boxes.get(name)
                if previous is None or obstacle.top > previous.top:
                    boxes[name] = obstacle
            obstacle.name = f'collision/{index}/{name}'
            self.arm_obstacles.append(obstacle)
        for name, support in boxes.items():
            support.name = name
        return boxes, sizes

    def _rgbd_bindings(self):
        """Read the world's declared RGB-D targets, retaining legacy box files."""
        path = self.get_parameter('rgbd_bindings').value
        world = self.get_parameter('world_path').value
        if not path and world:
            directory = Path(world).resolve().parent.parent
            target_path = directory / 'rgbd_targets.yaml'
            path = str(target_path if target_path.is_file() else directory / 'rgbd_boxes.yaml')
        if not path or not os.path.isfile(path):
            return {}
        import yaml
        from robot_lab_utils.rgbd_boxes import bindings, mesh_top_outline
        targets = bindings(yaml.safe_load(Path(path).read_text()), allow_primitives=True,
                           simulator=self.get_parameter('rgbd_simulator').value)
        for name, target in list(targets.items()):
            if 'foot_collision' in target:
                payload = self.compound_payloads.get(name)
                if payload is None and name in self.compound_shapes:
                    # This arm can only use the compound as an obstacle.
                    del targets[name]
                    continue
                if payload is None or len(payload.parts) != 2:
                    raise ValueError('Missing two-part RGB-D payload for '+name)
                post = payload.parts[payload.grasp_index]
                foot = payload.parts[1 - payload.grasp_index]
                if (foot.name != target['foot_collision'] or foot.shape not in ('box', 'mesh')
                        or post.shape != 'cylinder'
                        or not np.allclose(target['size_m'], post.size, rtol=0., atol=1e-6)
                        or any(not np.allclose(part.position[:2], 0., atol=1e-6)
                               or not np.allclose(part.rotation(), np.eye(3), atol=1e-6) for part in (foot, post))
                        or min(foot.size[:2]) <= post.size[0] or post.top <= foot.top):
                    raise ValueError('RGB-D binding does not match stepped world geometry for '+name)
                target.update(foot_size_m=list(foot.size), foot_top_z_m=foot.top, post_center_z_m=post.position[2])
                if foot.shape == 'mesh':
                    target['foot_outline_m'] = mesh_top_outline(foot.vertices, foot.size)
                continue
            if (name not in self.object_sizes or target.get('shape', 'box') != self.object_shapes.get(name, 'box')
                    or not np.allclose(target['size_m'], self.object_sizes[name], rtol=0., atol=1e-6)):
                raise ValueError('RGB-D binding does not match the declared world geometry for '+name)
        return targets

    def _on_truth(self, message):
        """Convert each measured model pose to the source collision frame."""
        from robot_lab_utils.sdf_world import compose

        try:
            poses = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(poses, dict):
            return
        truth, compounds = {}, {}
        for name in self.object_collision_frames.keys() | self.compound_shapes.keys():
            pose = poses.get(name)
            if not isinstance(pose, list) or len(pose) != 7:
                continue
            try:
                pose = np.asarray(pose, dtype=float)
            except (TypeError, ValueError):
                continue
            if pose.shape != (7,) or not np.isfinite(pose).all():
                continue
            norm = np.linalg.norm(pose[3:])
            if not .99 <= norm <= 1.01:
                continue
            pose[3:] /= norm
            if name in self.compound_shapes:
                compounds[name] = pose
                if name in self.compound_payloads:
                    truth[name] = pose.tolist()
            else:
                position, orientation = compose((pose[:3], pose[3:]), self.object_collision_frames[name])
                truth[name] = [*position, *orientation]
        self.truth = truth
        self.compound_poses = compounds
        self.truth_at = _now()
        if self.steady_command_timer:
            self.truth_sim_time = self._sim_seconds()

    def _snapshot_compounds(self, task):
        """Freeze measured collision geometry for planning this mission."""
        from robot_lab_utils.sdf_world import compose

        obstacles, reference = [], {}
        for name, parts in self.compound_shapes.items():
            if name == task.get('object'):
                continue
            pose = self.compound_poses[name]
            radius = 0.
            for index, part in enumerate(parts):
                position, quat = compose((pose[:3], pose[3:]), (part.position, part.quaternion))
                obstacles.append(replace(part, name=f'compound/{name}/{index}', position=position, quaternion=quat))
                radius = max(radius, np.linalg.norm(part.position) + .5 * np.linalg.norm(part.size))
            reference[name] = (pose, radius)
        task['compound_reference'] = reference
        task['arm_obstacles'] = [*self.arm_obstacles, *obstacles]
        task['drive_obstacles'] = [*self.drive_obstacles, *map(_drive_footprint, obstacles)]
        task['plan']['compound_obstacles'] = sorted(reference)

    def _moved_compound(self, task):
        for name, (reference, radius) in task.get('compound_reference', {}).items():
            pose = self.compound_poses.get(name)
            if pose is None:
                return name
            translation = math.dist(reference[:3], pose[:3])
            cos_half_angle = min(1., abs(float(reference[3:] @ pose[3:])))
            max_surface_motion = translation + 2. * radius * math.sqrt(1. - cos_half_angle**2)
            if max_surface_motion > COMPOUND_MOTION_TOLERANCE_M:
                return name
        return ''

    def _on_link_poses(self, message):
        self.link_poses = json.loads(message.data)
        self.link_poses_at = _now()

    def _tcp_truth(self):
        """World TCP from the tool link's true pose and the spec's tcp_offset, or None."""
        pose = self.link_poses.get(self.spec.tool_body) if _now() - self.link_poses_at < 1.0 else None
        if (not isinstance(pose, list) or len(pose) != 7
                or not all(type(v) in (float, int) and math.isfinite(v) for v in pose)
                or not .99 <= math.hypot(*pose[3:]) <= 1.01):
            return None
        w, x, y, z = pose[3:7]
        rotation = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                             [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                             [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        return np.asarray(pose[:3]) + rotation @ np.asarray(self.spec.tcp_offset, dtype=float)

    def _on_nav_plan(self, message):
        self.nav_plan = message

    def _on_odom(self, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.base_pose = (p.x, p.y, p.z, yaw)
        self.base_up = (2 * (q.x * q.z - q.w * q.y), 2 * (q.y * q.z + q.w * q.x), 1 - 2 * (q.x * q.x + q.y * q.y))
        self.base_frame = message.child_frame_id or self.base_frame
        t = message.twist.twist
        self.base_twist = (math.hypot(t.linear.x, t.linear.y), abs(t.angular.z))
        self.base_at = _now()
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if self.odom_history and stamp < self.odom_history[-1][0]:
            self.odom_history.clear()
            self.amcl_pose, self.amcl_at, self.amcl_stamp = None, -math.inf, None
        if stamp > 0. and (not self.odom_history or stamp > self.odom_history[-1][0]):
            self.odom_history.append((stamp, p.x, p.y, yaw))

    def _on_dock_scan(self, message):
        if message.header.frame_id != self.mobile['nav_table_laser']:
            return
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        self.dock_scan = (message, stamp, _now())

    def _approach_pose(self, phase):
        """Use the same localized frame as Nav2, including motion since the AMCL scan."""
        from tf2_ros import TransformException

        if not self.base_frame:
            raise ValueError('waiting for the base frame')
        try:
            sample = self.tf.lookup_transform('map', self.base_frame, rclpy.time.Time())
        except TransformException as exc:
            raise ValueError('waiting for map to %s' % self.base_frame) from exc
        stamp = sample.header.stamp.sec + sample.header.stamp.nanosec * 1e-9
        age = self._drive_clock() - stamp
        if stamp <= 0. or not -.05 <= age <= .45:
            raise ValueError('map to %s transform stale' % self.base_frame)
        p, q = sample.transform.translation, sample.transform.rotation
        if not (math.isfinite(p.x) and math.isfinite(p.y) and .99 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.01):
            raise ValueError('invalid localized base pose')
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if phase is not None:
            record = phase.setdefault('approach_tf', dict(frame=self.base_frame, samples=0, max_age_s=0.))
            if stamp != record.get('stamp'):
                record['samples'] += 1
            record.update(stamp=stamp, age_s=round(age, 4), max_age_s=max(record['max_age_s'], round(age, 4)))
        return p.x, p.y, yaw

    def _table_alignment(self, task, phase, target):
        from robot_lab_utils.table_docking import table_pose

        if self.dock_scan is None:
            raise ValueError('waiting for the table laser')
        scan, stamp, received = self.dock_scan
        if stamp <= 0 or not -.05 <= self._drive_clock() - stamp <= .45 or _now() - received > 2.:
            raise ValueError('table scan stale')
        if stamp <= phase.get('stop_scan_stamp', 0.):
            raise ValueError('waiting for a new scan at rest')
        retreat = phase.get('laser_retreat')
        key = 'reverse_alignment' if retreat else 'laser_alignment'
        previous = phase.get(key)
        if previous is None or stamp != previous['stamp']:
            support = (retreat['support'] if retreat else
                       task['table'] if phase['name'] == 'to_object' else task['support'])
            fit = table_pose(scan, self.dock_mount, self.supports[support], target,
                             radius=.18 if phase.get('precision_scan') else .85,
                             require_frontal=(previous is None and not retreat))
            first = (previous['start_distance_m'] if previous else
                     math.dist(fit['pose'][:2], (target['x'], target['y'])))
            phase[key] = dict(fit, stamp=stamp, support=support, start_distance_m=round(first, 4),
                              scans=1 if previous is None else previous['scans'] + 1)
        return phase[key]['pose']

    def _on_amcl(self, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        self.amcl_pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.amcl_at = _now()
        self.amcl_stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def _localization_at_sample(self):
        """Separate AMCL error at scan time from travel since that scan."""
        stamp = getattr(self, 'amcl_stamp', None)
        if not stamp or not self.odom_history or self.amcl_pose is None:
            return None
        # Never extrapolate, interpolate through a feedback gap or join
        # samples across a simulation restart.
        newer = None
        for sample in reversed(self.odom_history):
            t, x, y, yaw = sample
            if t > stamp:
                newer = sample
                continue
            gap = 0.
            if t < stamp:
                if newer is None or newer[0] - t > .15:
                    return None
                end, x1, y1, yaw1 = newer
                gap = end - t
                fraction = (stamp - t) / gap
                x += fraction * (x1 - x)
                y += fraction * (y1 - y)
                yaw = _wrap(yaw + fraction * _wrap(yaw1 - yaw))
            ax, ay, heading = self.amcl_pose
            latest, stop_x, stop_y, _ = self.odom_history[-1]
            if not all(map(math.isfinite, (x, y, yaw, ax, ay, heading, stop_x, stop_y))):
                return None
            return dict(stamp_s=stamp, truth_gap_s=round(gap, 6), age_at_stop_s=round(latest-stamp, 6),
                        amcl=[ax, ay, heading], truth=[x, y, yaw],
                        error_m=round(math.hypot(ax-x, ay-y), 4), yaw_error_rad=round(_wrap(heading-yaw), 4),
                        travel_to_stop_m=round(math.hypot(stop_x-x, stop_y-y), 4))
        return None

    def _on_footprint(self, consumer, message):
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        points = [(point.x, point.y) for point in message.polygon.points]
        self.footprint_receipts.observe(consumer, message.header.frame_id, stamp, points, self._sim_seconds())

    def _sim_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _drive_clock(self):
        """Simulated seconds, or 0 without a running clock (drive phases then use wall time)."""
        try:
            return self._sim_seconds()
        except AttributeError:
            return 0.

    def _on_state(self, message):
        self.state = json.loads(message.data)
        self.state_at = _now()

    def measured(self):
        return {c['name']: c['measured'] for c in self.state.get('channels', []) if c.get('measured') is not None}

    def _feedback_blocker(self, pose_source=None):
        now = _now()
        if self.scene_error:
            return self.scene_error
        if self.compound_shapes and (now-self.truth_at > STATE_STALE or
                                     self.compound_shapes.keys() - self.compound_poses.keys()):
            return 'Waiting for measured poses of loose compound obstacles'
        # Leave time for the GUI round trip before the one-second plan
        # deadline. Even a camera pickup needs fresh simulator checks.
        if pose_source is None and not self.task and (
                not self.truth or now - self.truth_at > STATE_STALE / 2):
            return 'Waiting for a fresh object pose on /simulation/free_bodies'
        if not self.state.get('initialized') or self.state.get('fault') or now-self.state_at > STATE_STALE:
            return 'Waiting for fresh articulation feedback'
        if self.spec.pad_geoms and 'grip_contacts' not in self.state:
            return 'Waiting for measured grasp pad contact feedback'
        if self.mobile and (self.base_pose is None or now-self.base_at > STATE_STALE):
            return 'Waiting for measured base pose on /odom/ground_truth'
        if (self.mobile and self.mobile.get('align_live_grasp') and self.spec.pad_geoms
                and (pose_source == 'truth' or (pose_source is None and not self.rgbd_enabled))
                and (now-self.link_poses_at > GRASP_ALIGN_FEEDBACK_AGE_S or self._tcp_truth() is None)):
            return f'Waiting for measured {self.spec.tool_body} pose on /simulation/link_poses'
        return ''

    def _publish_state(self):
        task = self.task or {}
        blocker = self._feedback_blocker()
        phases = task.get('phases') or []
        index = task.get('phase_index', 0)
        current = phases[index] if 0 <= index < len(phases) else {}
        last_completed = next((entry for entry in reversed(task.get('log', ())) if 'stage' in entry), None)
        pads = None
        envelope = task.get('plan', {}).get('payload_envelope') if current.get('carrying') and not blocker else None
        footprint = self.footprint_receipts if envelope else None
        if current.get('carrying') and self.spec.pad_geoms and not blocker:
            pads = self._carry_pads(task['object'])
        # Only report estimates bracketed by simulator odometry during the
        # active Nav2 leg. The robot can move substantially between scans.
        scan = None
        goal = current.get('nav_goal')
        if goal and not blocker and self.amcl_at >= goal['sent']:
            sample = self._localization_at_sample()
            if sample:
                scan = dict(stamp_s=sample['stamp_s'], age_s=sample['age_at_stop_s'],
                            error_m=sample['error_m'])
        table_scan = None
        if not blocker and not current.get('laser_wait'):
            if current.get('laser_retreat'):
                table_scan = current.get('reverse_alignment')
            elif current.get('laser_dock'):
                table_scan = current.get('laser_alignment')
        self.state_pub.publish(String(data=json.dumps(dict(
            schema='robot_lab.pick_place_state.v1',
            phase='stopping' if self.stopping_nav else task.get('phase', 'idle'), stage=task.get('stage'),
            message=self.message, objects=sorted(self.truth), supports=sorted(self.supports),
            mobile=bool(self.mobile), pose_sources=['truth'] + (['rgbd'] if self.rgbd_enabled else []),
            nav2_available=bool(self.mobile and self._nav2_ready() and self._approach_ready()),
            rgbd_objects=sorted(self.rgbd_bindings), pose_source=task.get('pose_source'),
            workcell_rgbd=self.workcell_rgbd,
            drive_phase=current.get('name'), max_carry_drift_m=current.get('max_drift'),
            carry_pads=pads, nav2_scan=scan, table_scan=table_scan,
            payload_envelope=envelope,
            encoder_motion=current.get('encoder_motion') if envelope else None,
            requested_xy_m=footprint.requested.tolist() if footprint and footprint.requested is not None else None,
            loaded_costmaps_ready=bool(footprint and footprint.payload == task['object']
                                       and footprint.ready(self._sim_seconds())),
            pad_motion=current.get('pad_motion') if pads and pads['bilateral'] else None,
            approach_tf=(current.get('approach_tf') if not blocker and not table_scan
                         and not goal and not current.get('approach_wait') else None),
            restart_required=not task and self.carried_footprint is not None,
            ready=not blocker, feedback_blocker=blocker,
            last_completed=last_completed,
            last_result=self.last_result, truth_age_s=round(_now() - self.truth_at, 2) if self.truth else None),
            default=_plain)))

    def _approach_ready(self):
        if self.mobile.get('nav_table_laser'):
            try:
                self._approach_pose(None)
            except ValueError:
                return False
        return True

    def _nav2_ready(self):
        """Nav2 accepts goals once its lifecycle manager reports every node active.

        The navigate_to_pose server appears while bt_navigator is still
        inactive, and an inactive navigator rejects goals.
        """
        if not self.nav_client.server_is_ready():
            return False
        client = getattr(self, 'nav_active_client', None)
        if client is None or self.nav_active:
            return True
        call = self.nav_active_call
        if call is not None and call.done():
            result = call.result()
            self.nav_active, self.nav_active_call = bool(result is not None and result.success), None
        elif call is None and client.service_is_ready():
            self.nav_active_call = client.call_async(Trigger.Request())
        return self.nav_active

    # --- requests ---------------------------------------------------------------
    def _on_stop(self, request, response):
        self._finish('stopped', 'Stopped by request')
        response.success, response.message = True, 'stopped'
        return response

    def _on_request(self, message):
        if self.stopping_nav:
            self.message = 'Waiting for the previous Nav2 action to finish stopping.'
            return
        if self.task is not None:
            self.message = 'A task is already running; Stop it first.'
            return
        if self.carried_footprint is not None:
            self.message = 'Payload footprint retained after Stop. Start a new simulation to reset custody.'
            return
        try:
            request = json.loads(message.data)
            task = self._plan(request)
            if self.mobile and self.mobile.get('hold_arm_on_fetch_start'):
                # Claim the settled arm at its measured pose before the
                # first drive. A manual Home target may retain static sag.
                if not self.stop_client.service_is_ready():
                    raise ValueError('Waiting for the measured arm hold service')
                task['initial_arm_hold'] = self.stop_client.call_async(Trigger.Request())
            self.task = task
        except Exception as exc:  # noqa: BLE001 - reported to the operator
            self.task = None
            self.message = 'Not started: %s' % exc
            self.last_result = dict(passed=False, error=str(exc), request=message.data)

    def _plan(self, request):
        """Validate a request and build its phases; arm phases on a mobile base are planned on arrival."""
        name, support_name = request.get('object'), request.get('support')
        if name not in self.truth or _now() - self.truth_at > STATE_STALE:
            raise ValueError('no fresh truth for object %r' % name)
        if support_name not in self.supports:
            raise ValueError('unknown support %r (have %s)' % (support_name, sorted(self.supports)))
        if blocker := self._feedback_blocker(request.get('pose_source', 'truth')):
            raise ValueError(blocker)
        measured = self.measured()
        missing = [n for n in self.spec.arm_joints + self.spec.finger_joints if n not in measured]
        if missing:
            raise ValueError('no measurement for %s' % missing)
        lift = float(request.get('lift', self.config.get('default_lift', .10)))
        approach = float(request.get('approach', self.config.get('default_approach', .10)))
        if not 0.03 <= lift <= 0.25 or not 0.03 <= approach <= 0.25:
            raise ValueError('lift and approach must be 0.03-0.25 m')
        offset, turn = request.get('place_offset'), float(request.get('place_turn', 0.))
        if self.mobile and (offset is not None or turn):
            raise ValueError('place_offset and place_turn need a fixed-base arm')
        offset = [float(v) for v in offset or (0., 0.)]
        if len(offset) != 2 or not np.isfinite(offset + [turn]).all():
            raise ValueError('place_offset must be two finite numbers and place_turn one')
        return_home = request.get('return_home', False)
        if not isinstance(return_home, bool) or (return_home and self.mobile):
            raise ValueError('return_home must be true or false, and needs a fixed-base arm')
        pose_source = request.get('pose_source', 'truth')
        if pose_source not in POSE_SOURCES:
            raise ValueError('pose_source must be one of %s' % (POSE_SOURCES,))
        if pose_source == 'rgbd':
            if not self.rgbd_enabled:
                raise ValueError('RGB-D object poses require a configured camera and fixture targets')
            if name not in self.rgbd_bindings:
                raise ValueError('object %r has no RGB-D binding in the world configuration' % name)
            missing = [n for n in self.look if self.mobile and n not in measured]
            if missing:
                raise ValueError('no measurement for look joints %s' % missing)
            if self.mobile and self.held_look and not self.count_publishers(self.camera_topics['wrist'][0][1]):
                raise ValueError('The held-object re-measure needs the wrist camera; nothing publishes %s'
                                 % self.camera_topics['wrist'][0][1])
        task = dict(phase='executing', request=request, object=name, support=support_name, lift=lift,
                    approach=approach, started=_now(), log=[], plan={}, phase_index=0, pose_source=pose_source,
                    object_start=list(self.truth[name][:3]), place_offset=offset, place_turn=turn,
                    return_home=return_home,
                    interlock=dict(max_base_speed_in_arm_phases=0.0, max_base_turn_in_arm_phases=0.0,
                                   drive_ticks_with_articulation_active=0, drive_ticks=0))
        if self.compound_shapes:
            self._snapshot_compounds(task)
        if not self.mobile:
            task['phases'] = [dict(kind='arm', name='pick_place')]
            if pose_source == 'rgbd':
                task['phases'].insert(0, dict(kind='look', name='look'))
                task['plan']['pose_sources'] = dict(grasp='rgbd: workcell camera estimate',
                    place='rgbd: planned grasp and declared support', judged_by='truth')
            self._start_phase(task)
            return task
        table = self._table_under(name)
        if table is None:
            raise ValueError('object %r is not resting on a known table' % name)
        task['table'] = table.name
        transit = request.get('transit', 'auto')
        if transit not in ('auto', 'nav2', 'straight'):
            raise ValueError('transit must be auto, nav2 or straight')
        nav2 = transit == 'nav2' or (transit == 'auto' and self._nav2_ready())
        if transit == 'nav2' and not self.nav_client.server_is_ready():
            raise ValueError('no Nav2 navigate_to_pose server (start the robot in Nav mode)')
        if transit == 'nav2' and not self._nav2_ready():
            raise ValueError('Nav2 is still starting; wait until its navigation nodes are active')
        task['transit'] = 'nav2' if nav2 else 'straight'
        task['plan']['transit'] = task['transit']
        if self.room_laser:
            if not nav2 or pose_source != 'rgbd' or self.workcell_rgbd or name not in self.authored_payloads:
                raise ValueError('TIAGo table laser requires Nav2 and the head camera on a mapped payload')
            expected = self._table_under(name, self.authored_payloads[name])
            if expected is None or expected.name != table.name:
                raise ValueError('Pickup support disagrees with the map')
            task['mapped_pickup'] = self.authored_payloads[name][:2]
        survey = nav2 and self.mobile.get('nav_table_laser') and pose_source == 'rgbd' and self.workcell_rgbd
        if not survey:
            self._plan_stops(task)
        task['phases'] = [dict(kind='drive', name='to_object'), dict(kind='arm', name='pick'),
                          dict(kind='drive', name='carry', carrying=True), dict(kind='arm', name='place'),
                          dict(kind='drive', name='clear')]
        if pose_source == 'rgbd':
            camera = 'pickup' if self.workcell_rgbd else 'head'
            task['phases'].insert(1, dict(kind='look', name='look', camera=camera))
            task['plan']['pose_sources'] = dict(
                navigation='truth: the object table and standoff',
                grasp='rgbd: overhead pickup camera estimate' if self.workcell_rgbd else 'rgbd: head camera estimate',
                place='rgbd: grasp-time object offset carried by the measured arm', judged_by='truth')
            if self.room_laser:
                task['plan']['pose_sources']['navigation'] = 'mapped pickup, map TF and measured table edges'
            if survey:
                task['phases'].insert(0, dict(kind='look', name='survey', camera='pickup'))
                task['plan']['pose_sources']['navigation'] = 'rgbd: overhead survey and localized base'
            if self.held_look:
                place = next(i for i, phase in enumerate(task['phases']) if phase['name'] == 'place')
                task['phases'].insert(place, dict(kind='look', name='held_look', camera='wrist'))
                task['plan']['pose_sources']['place'] = (
                    'rgbd: wrist camera measurement of the held object at the drop table, carried by the measured arm')
        if nav2 and getattr(self, 'drive_terrain', ()) and not survey:
            task['phases'].insert(0, dict(kind='ground', name='check_ground'))
        self._start_phase(task)
        return task

    def _plan_stops(self, task):
        """Check both stops before allowing any drive command."""
        if task['transit'] == 'nav2' and self.mobile.get('nav_table_laser'):
            x, y, yaw = self._approach_pose(None)
            task['approach_start'] = (x, y, self.base_pose[2], yaw)
        pick_stop = self._pick_standoff(task)
        place_stop, xy = self._place_standoff(task, pick_stop[:2])
        task['plan'].update(pick_base=[round(v, 3) for v in pick_stop], place_base=[round(v, 3) for v in place_stop],
                            place_xy=[round(v, 3) for v in xy])
        if getattr(self, 'drive_terrain', ()):
            # Ground the loaded base cannot cross must be refused before the pick, not with the object held.
            x, y, yaw = pick_stop
            self._route(task, place_stop, (x, y, self.base_pose[2], yaw), self._carry_back_off(task),
                        self.mobile['carry_radius'])

    def _carry_back_off(self, task):
        """A side-reach arm backs off along the table edge: Nav2 may need a longer leg before its loaded footprint can turn."""
        if task.get('transit') == 'nav2':
            return float(self.mobile.get('nav2_back_off', self.mobile['back_off']))
        return self.mobile['back_off']

    def _table_under(self, name, pose=None):
        from robot_lab_mujoco.arm_pick_place import Box
        if pose is None:
            pose = self.truth[name]
        obj = Box(name, pose[:3], pose[3:], self.object_sizes[name], self.object_shapes.get(name, 'box'))
        for box in self.supports.values():
            if obj.rests_on(box, height_tolerance=.02):
                return box
        return None

    def _pick_standoff(self, task):
        from robot_lab_mujoco.arm_pick_place import standoff
        table = self.supports[task['table']]
        reach = self.mobile['reach']
        if task.get('transit') == 'nav2' and 'nav_pick_reach' in self.mobile:
            reach = float(self.mobile['nav_pick_reach'])
            if not 0. < reach <= self.mobile['reach']:
                raise ValueError('Nav2 pickup distance must be positive and within the nominal reach')
        start = task.get('approach_start', self.base_pose)
        if 'mapped_pickup' in task:
            location = task['mapped_pickup']
        else:
            location = task['survey']['position'] if 'survey' in task else self.truth[task['object']]
        x, y, yaw, depth = standoff(table, location[:2], reach, start[:2])
        if depth > self.mobile['max_depth']:
            raise ValueError('object %.2f m inside the table edge; out of reach (%.2f m)' % (depth, self.mobile['max_depth']))
        return self._mounted((x, y, yaw))

    def _place_standoff(self, task, robot_xy):
        from robot_lab_mujoco.arm_pick_place import place_standoff
        reach = self.mobile.get('place_reach', self.mobile['reach'])
        base, place = place_standoff(self.supports[task['support']], robot_xy, self.mobile['place_inset'], reach)
        return self._mounted(base), place

    def _mounted(self, pose):
        """Base pose that puts the arm's reach frame at ``pose`` (x, y, facing the table).

        ``mobile.arm_mount`` is that frame in the base frame: [x, y, heading].
        The default faces the base at the table; the Stretch 3 reaches along
        -y from the plane x = -0.02 m, so it docks parallel to the edge.
        """
        mx, my, heading = (float(v) for v in self.mobile.get('arm_mount', (0., 0., 0.)))
        x, y, yaw = pose
        yaw = _wrap(yaw - heading)
        return (x - math.cos(yaw) * mx + math.sin(yaw) * my, y - math.sin(yaw) * mx - math.cos(yaw) * my, yaw)

    def _terrain_obstruction(self, start, end):
        for terrain in getattr(self, 'drive_terrain', ()):
            reason = terrain.obstruction(start, end, self.mobile['base_radius'])
            if reason:
                return reason
        return None

    def _path_obstruction(self, path):
        """Why the base cannot follow a Nav2 path over this ground, or None."""
        points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        for a, b in zip(points, points[1:] or points):
            reason = self._terrain_obstruction(a, b)
            if reason:
                return reason
        return None

    def _nav2_legs(self, task):
        """(start, target) of each leg Nav2 will drive, from the planned stops."""
        pick, place = self._pick_standoff(task), task['plan']['place_base']
        x, y, yaw = pick
        legs = []
        for name, goal, start, back_off, clearance in (
                ('to_object', pick, task.get('approach_start', self.base_pose), 0.0, self.mobile['base_radius']),
                ('carry', place, (x, y, self.base_pose[2], yaw), self._carry_back_off(task), self.mobile['carry_radius'])):
            at = start[0], start[1], start[3]
            for waypoint in self._route(task, goal, start, back_off, clearance):
                if waypoint.get('nav2'):
                    legs.append((at, dict(waypoint, name=name)))
                at = waypoint['x'], waypoint['y'], waypoint.get('yaw', at[2])
        return legs

    def _ask_path(self, start, target):
        goal = self.path_action.Goal(use_start=True)
        for pose, (x, y, yaw) in ((goal.start, start), (goal.goal, (target['x'], target['y'], target['yaw']))):
            pose.header.frame_id = 'map'
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
        return self.path_client.send_goal_async(goal)

    def _check_ground(self, task, phase):
        """Ask Nav2 for the path of every leg and check its ground before the base moves."""
        if not phase['legs']:
            return self._next_phase(task)
        start, target = phase['legs'][0]
        if phase.get('request') is None:
            phase['request'] = dict(sent=_now(), future=self._ask_path(start, target), result=None)
        request = phase['request']
        status = self._nav_status(request)
        if status is None:
            if _now() - request['sent'] > NAV2_PATH_TIMEOUT:
                self._finish('failed', 'Not started: Nav2 did not plan the %s path in time' % target['name'])
            return
        path = None if status == 'rejected' else request['result'].result().result.path
        if status != GoalStatus.STATUS_SUCCEEDED or not path.poses:
            return self._finish('failed', 'Not started: Nav2 found no path for %s' % target['name'])
        reason = self._path_obstruction(path)
        if reason:
            return self._finish('failed', 'Not started: the Nav2 path of %s crosses %s' % (target['name'], reason))
        phase['legs'].pop(0)
        phase['request'] = None

    def _route(self, task, goal, start, back_off, clearance):
        """Waypoints start -> (back off) -> run-up point -> goal; checked against every table.

        With Nav2 transit the leg to the run-up point is Nav2's: it plans
        around the tables itself, so only the docking legs and the turn at
        the run-up point are checked here. ``_check_ground`` and ``_nav2_leg``
        check the ground under Nav2's own path.
        """
        from robot_lab_mujoco.arm_pick_place import segment_clearance
        x, y, yaw = goal
        run = self.mobile['approach_run']
        pre = (x - run * math.cos(yaw), y - run * math.sin(yaw))
        points, waypoints = [tuple(start[:2])], []
        if back_off:
            out = (start[0] - back_off * math.cos(start[3]), start[1] - back_off * math.sin(start[3]))
            waypoints.append(dict(x=out[0], y=out[1], reverse=True))
            points.append(out)
        transit_from = points[-1]
        nav2 = task.get('transit') == 'nav2' and math.hypot(pre[0] - transit_from[0], pre[1] - transit_from[1]) >= NAV2_MIN_LEG
        boxes = task.get('drive_obstacles', self.drive_obstacles)
        if nav2 and back_off:
            # Preflight precedes grasp. Recompute the route after lift with
            # the same full polygon that was requested from both costmaps.
            footprint = None
            if getattr(self, 'carried_footprint', None) is not None:
                footprint = self.footprint_receipts.requested
            passage = partition_transit(boxes, transit_from, pre, clearance, footprint)
            if passage and self.mobile.get('optimize_side_turn') is True:
                # A stowed side arm still sweeps past the pickup table.
                # Search only along the checked reverse leg, stopping before
                # the opposite wall. Keep the shortest distance on ties.
                best, _ = segment_clearance(boxes, out, out)
                for i in range(1, 11):
                    candidate = (out[0] - .02 * i * math.cos(start[3]),
                                 out[1] - .02 * i * math.sin(start[3]))
                    room, _ = segment_clearance(boxes, candidate, candidate)
                    if room > best and segment_clearance(boxes, out, candidate)[0] >= self.mobile['base_radius']:
                        best = room
                        points[-1] = candidate
                        waypoints[-1].update(x=candidate[0], y=candidate[1])
            waypoints.extend(passage)
            points.extend((p['x'], p['y']) for p in passage)
        waypoints += [dict(x=pre[0], y=pre[1], yaw=yaw, nav2=True) if nav2 else dict(x=pre[0], y=pre[1]),
                      dict(x=x, y=y, yaw=yaw)]
        points.append(pre)
        points.append((x, y))
        # Legs between turns keep ``clearance`` (the carried arm's sweep). The
        # straight back-off and the last leg in run along the arm, which stays
        # over the table, so they keep the base's own clearance.
        legs = list(zip(points[:-1], points[1:]))
        for index, (a, b) in enumerate(legs):
            straight = index == len(legs) - 1 or (back_off and index == 0)
            if nav2 and not straight:
                continue
            terrain = self._terrain_obstruction(a, b)
            if terrain:
                raise ValueError(f'No direct route clear of {terrain}')
            needed = self.mobile['base_radius'] if straight else clearance
            distance, nearest = segment_clearance(boxes, a, b)
            if distance < needed:
                raise ValueError('no straight route clear of %s (%.2f m < %.2f m); move the robot or the tables'
                                 % (nearest, distance, needed))
        for point in points[1:-1]:     # turning in place: the carried arm sweeps a circle
            distance, nearest = segment_clearance(boxes, point, point)
            if distance < clearance:
                raise ValueError('cannot turn at (%.2f, %.2f): %s %.2f m away' % (point[0], point[1], nearest, distance))
        return waypoints

    def _start_phase(self, task):
        phase = task['phases'][task['phase_index']]
        phase['started'] = _now()
        phase['started_sim'] = self._drive_clock()
        task['stage'] = phase['name']
        if getattr(self, 'rgbd_enabled', False):
            self._camera_stream(phase.get('camera', 'head') if phase['kind'] == 'look' else None)
        self.message = 'Phase %s' % phase['name']
        if phase['kind'] == 'arm':
            self._plan_arm(task, phase)
            return
        if phase['kind'] == 'ground':
            self.message = 'Checking the ground under the Nav2 paths before driving.'
            phase['legs'] = self._nav2_legs(task)
            return
        if phase['kind'] == 'look':
            # The held look keeps the head where it is: the wrist camera moves with the object.
            targets = {n: float(v) for n, v in self.look.items()} if self.mobile and phase['name'] == 'look' else {}
            self._rejected_frame = None
            self.message = 'Waiting for the camera to settle and send aligned RGB-D frames.'
            if phase['name'] == 'survey':
                self.message = 'Locating the pickup with the overhead camera before driving.'
            phase.update(targets=targets, estimates=[], rejected=[],
                         settled=None, frames_used=0)
            if phase['name'] == 'look' and 'survey' in task:
                # Even a new arrival can be a buffered frame from the approach.
                stopped = task.get('last_table_dock', {}).get('stamp', 0.)
                phase['last_stamp_s'] = max(stopped, task['survey']['stamp_s'])
            return
        pose = self.base_pose
        if phase['name'] in ('carry', 'clear') and task.get('last_table_dock'):
            # Plan back-off from the previous laser stop. The live scan
            # below still has to reacquire the edge before any movement.
            dock = task['last_table_dock']
            phase['laser_retreat'] = dock
            pose = (*dock['pose'][:2], pose[2], dock['pose'][2])
        if phase['name'] == 'to_object':
            pose = task.get('approach_start', pose)
            phase['waypoints'] = self._route(task, self._pick_standoff(task), pose, 0.0, self.mobile['base_radius'])
        elif phase['name'] == 'carry':
            goal, xy = self._place_standoff(task, pose[:2])
            task['plan']['place_xy'] = [round(v, 3) for v in xy]
            # The steady timer keeps the base watchdog alive in Display too.
            # Ramp loaded motion over physics time even when Gazebo runs slowly.
            phase['sim_ramp'] = bool(self.steady_command_timer and phase['started_sim'] > 0.)
            cap = self.mobile.get('loaded_turn_cap_by_object', {}).get(task.get('object'))
            if cap and task.get('transit') == 'nav2':
                phase['loaded_turn_cap'] = cap
            task['plan']['carry_direct_drive'] = dict(
                turn_cap_rad_s=phase.get('loaded_turn_cap'),
                ramp_clock='simulation' if phase['sim_ramp'] else 'wall',
                speed_scale=self.mobile.get('carry_drive_speed_scale', 1.0),
                ramp_seconds=self.mobile.get('carry_drive_ramp_seconds', 0.0))
            phase['waypoints'] = self._route(task, goal, pose, self._carry_back_off(task), self.mobile['carry_radius'])
            phase['reference'] = self._in_tilted_base(self.truth[task['object']][:3]).tolist()
        else:
            from robot_lab_mujoco.arm_pick_place import segment_clearance

            out = (pose[0] - self.mobile['back_off'] * math.cos(pose[3]),
                   pose[1] - self.mobile['back_off'] * math.sin(pose[3]))
            terrain = self._terrain_obstruction(pose, out)
            if terrain:
                raise ValueError(f'Retreat blocked by {terrain}')
            distance, obstacle = segment_clearance(task.get('drive_obstacles', self.drive_obstacles), pose, out)
            if distance < self.mobile['base_radius']:
                raise ValueError('Retreat blocked by %s' % obstacle)
            phase['waypoints'] = [dict(x=out[0], y=out[1], reverse=True)]
        phase['waypoint'] = 0

    def _in_base(self, point):
        x, y, z, yaw = self.base_pose
        dx, dy = point[0] - x, point[1] - y
        return np.array([math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy, point[2] - z])

    def _in_tilted_base(self, point):
        """``point`` in the base's own axes, so a slope under the base is not read as object motion."""
        # Rows of the base rotation: world z in base axes, then Rz(yaw) Ry(pitch) Rx(roll).
        sx, sy, sz = getattr(self, 'base_up', (0., 0., 1.))
        roll, pitch = math.atan2(sy, sz), math.atan2(-sx, math.hypot(sy, sz))
        x, y, z = self._in_base(point)
        x, z = math.cos(pitch) * x - math.sin(pitch) * z, math.sin(pitch) * x + math.cos(pitch) * z
        return np.array([x, math.cos(roll) * y + math.sin(roll) * z, -math.sin(roll) * y + math.cos(roll) * z])

    def _look(self, task, phase):
        """Wait for a still camera and fit the object in consecutive RGB-D frames."""
        if _now() - phase['started'] > LOOK_TIMEOUT:
            reason = phase['rejected'][-1] if phase['rejected'] else 'no fresh RGB-D frames'
            self._save_look_frame(task)
            return self._finish('failed', 'no RGB-D pose for %s within %.0f s (%d frames; last: %s)'
                                % (task['object'], LOOK_TIMEOUT, phase['frames_used'], reason))
        measured = self.measured()
        if any(abs(measured.get(n, math.inf) - v) > LOOK_TOLERANCE for n, v in phase['targets'].items()):
            phase['settled'] = None
            phase['estimates'].clear()
            self.message = 'Aiming the head camera at the pickup table.'
            return self._send(dict(phase['targets']))
        if (phase.get('name') == 'held_look' or phase.get('camera') == 'pickup') and max(self.base_twist) >= STILL_SPEED:
            phase['settled'] = None
            phase['estimates'].clear()
            self.message = ('Waiting for the base to stop before measuring the pickup object.'
                            if phase.get('camera') == 'pickup' else
                            'Waiting for the base to stop before measuring the held object.')
            return
        phase['settled'] = phase['settled'] or _now()
        if _now() - phase['settled'] < LOOK_SETTLE or not all(k in self.camera for k in ('rgb', 'depth', 'info')):
            return
        received = [self.camera[k][1] for k in ('rgb', 'depth', 'info')]
        if min(received) < phase['settled'] + LOOK_SETTLE or min(received) <= phase.get('last_frame', -math.inf):
            return
        phase['last_frame'] = max(received)
        phase['frames_used'] += 1
        try:
            estimate = self._rgbd_estimate(task['object'], held=phase.get('name') == 'held_look')
            if not math.isfinite(estimate['stamp_s']) or estimate['stamp_s'] <= phase.get('last_stamp_s', -math.inf):
                raise ValueError('Waiting for a newer camera sample')
            phase['last_stamp_s'] = estimate['stamp_s']
        except Exception as exc:  # noqa: BLE001 - every rejection is reported
            phase['estimates'].clear()
            phase['rejected'] = (phase['rejected'] + ['%s: %s' % (type(exc).__name__, exc)])[-5:]
            self.message = f"RGB-D frame {phase['frames_used']} rejected. {exc}"
            return
        phase['estimates'] = (phase['estimates'] + [estimate])[-LOOK_FRAMES:]
        if len(phase['estimates']) < LOOK_FRAMES:
            self.message = f"RGB-D camera accepted {len(phase['estimates'])} of {LOOK_FRAMES} consecutive frames."
            return
        positions = np.array([e['position'] for e in phase['estimates']])
        centre = np.median(positions, axis=0)
        spread = float(np.max(np.linalg.norm(positions - centre, axis=1)))
        if spread > LOOK_SPREAD:
            self.message = f'RGB-D estimates vary by {1000 * spread:.1f} mm. Waiting for a stable pose.'
            phase['rejected'] = (phase['rejected'] + [self.message])[-5:]
            return
        last = phase['estimates'][-1]
        perceived = dict(position=centre.tolist(), orientation_wxyz=last['orientation_wxyz'], spread_m=spread,
                         position_std_bound_m=max(e['position_std_bound_m'] for e in phase['estimates']),
                         accepted_stamps_s=[e['stamp_s'] for e in phase['estimates']],
                         frames_used=phase['frames_used'], camera_frame=last['camera_frame'])
        if last.get('type') == 'compound':
            perceived.update(pose_reference=last['pose_reference'], yaw_symmetry_order=last['yaw_symmetry_order'])
        hidden = [e['hidden_top_edge_m'] for e in phase['estimates'] if 'hidden_top_edge_m' in e]
        if hidden:
            # A finger covered part of the held top face; the fit was anchored at its open edge.
            perceived['hidden_top_edge_m'] = max(hidden)
        truth = self.truth.get(task['object'])
        if truth is not None:
            # Receipt only: the estimate's error against simulator truth.
            perceived['truth'] = [round(v, 4) for v in truth[:3]]
            perceived['error_m'] = round(float(np.linalg.norm(centre - np.asarray(truth[:3]))), 4)
            perceived['error_xyz_m'] = [round(float(v), 4) for v in centre - np.asarray(truth[:3])]
        if phase.get('name') == 'survey':
            # Keep the second observation independent. Never substitute
            # simulator coordinates if the object is absent or off the table.
            support = self._table_under(task['object'], perceived['position'] + perceived['orientation_wxyz'])
            if support is None or support.name != task['table']:
                return self._finish('failed', 'Overhead survey did not locate the object on the pickup table')
            perceived['stamp_s'] = last['stamp_s']
            task['survey'] = perceived
            try:
                self._plan_stops(task)
            except ValueError as exc:
                return self._finish('failed', f'Cannot plan the camera-guided approach. {exc}')
        elif phase.get('name') == 'held_look':
            if (failure := self._remeasure_held(task, perceived)):
                return self._finish('failed', failure)
        else:
            if 'survey' in task:
                perceived['stamp_s'] = last['stamp_s']
                perceived['survey_delta_m'] = math.dist(task['survey']['position'], perceived['position'])
            task['perceived'] = perceived
        self._rejected_frame = None
        task['log'].append(dict(phase=phase.get('name', 'look'), seconds=round(_now() - phase['started'], 2),
                                head=dict(phase['targets']), rejected=phase['rejected'],
                                **{k: v for k, v in perceived.items()}))
        self._next_phase(task)

    def _remeasure_held(self, task, perceived):
        """Replace the grasp-time object offset with the wrist camera's fit; a reason on failure."""
        position, rotation = self._measured_tcp(task['object'])
        planned, relative = task['held_in_tool']
        measured = rotation.T @ (np.asarray(perceived['position']) - position)
        correction = float(np.linalg.norm(measured - planned))
        perceived.update(offset_in_tool_planned_m=[round(float(v), 4) for v in planned],
                         offset_in_tool_measured_m=[round(float(v), 4) for v in measured],
                         correction_m=round(correction, 4))
        truth = self.truth.get(task['object'])
        if truth is not None:
            # Receipt only: where the object really sits on the measured tool.
            perceived['offset_in_tool_truth_m'] = [
                round(float(v), 4) for v in rotation.T @ (np.asarray(truth[:3]) - position)]
        task['held_perceived'] = perceived
        if correction > HELD_LOOK_MAX_CORRECTION:
            return ('The wrist camera puts the held object %.1f mm from its grasp offset (limit %.0f mm). '
                    'Placement canceled.' % (correction * 1000, HELD_LOOK_MAX_CORRECTION * 1000))
        task['held_in_tool'] = (measured, relative)
        return ''

    def _camera_stream(self, kind):
        """Subscribe to one camera's RGB-D streams for a look phase and drop them after it."""
        if kind and self.camera_kind not in (None, kind):
            self._camera_stream(None)
        if kind and not self.camera_subs:
            self.camera.clear()
            self.camera_kind = kind
            self.camera_subs = [self.create_subscription(
                msg_type, topic, lambda m, key=key: self.camera.__setitem__(key, (m, _now())), self.camera_qos)
                for key, topic, msg_type in self.camera_topics[kind]]
        elif not kind:
            for sub in self.camera_subs:
                self.destroy_subscription(sub)
            self.camera_subs, self.camera_kind = [], None

    def _save_look_frame(self, task):
        """Keep the last RGB frame of a failed look next to the receipts, for the operator."""
        if 'rgb' not in self.camera:
            return
        try:
            import cv2
            from robot_lab_utils.rgbd_object_pose import pixels
            path = self.receipts / ('%s_%s_look.png' % (time.strftime('%Y%m%dT%H%M%S'), task['object']))
            sample = self._rejected_frame
            if sample:
                # Save the synchronized inputs actually rejected by the fit.
                # A newer RGB frame alone cannot reproduce a depth rejection.
                np.savez_compressed(path.with_suffix('.npz'), **sample)
                task['plan']['look_sample'] = str(path.with_suffix('.npz'))
            rgb = sample['rgb'] if sample else pixels(self.camera['rgb'][0])
            if cv2.imwrite(str(path), rgb[:, :, ::-1]):
                task['plan']['look_frame'] = str(path)
            self._rejected_frame = None
        except Exception as exc:  # noqa: BLE001 - the frame is a diagnostic only
            self.get_logger().warn('could not save the look frame: %r' % exc)

    def _rgbd_estimate(self, name, held=False):
        """One estimate of the object's pose (world) from the latest RGB-D frames."""
        from robot_lab_utils.camera_model import WORKCELL_RGBD_FRAME
        from robot_lab_utils.rgbd_boxes import estimate_primitive, workcell_intrinsics
        from robot_lab_utils.rgbd_object_pose import pixels, stamp
        from scipy.spatial.transform import Rotation
        rgb, depth, info = (self.camera[k][0] for k in ('rgb', 'depth', 'info'))
        if max(stamp(rgb), stamp(depth), stamp(info)) - min(stamp(rgb), stamp(depth), stamp(info)) > 0.02:
            raise ValueError('RGB, depth and calibration are not from one sample')
        if not rgb.header.frame_id or len({rgb.header.frame_id, depth.header.frame_id, info.header.frame_id}) != 1:
            raise ValueError('RGB and depth must share one optical frame')
        world_from_base = np.eye(4)
        if self.workcell_rgbd:
            if rgb.header.frame_id != WORKCELL_RGBD_FRAME:
                raise ValueError('RGB-D frame does not match the workcell camera')
            base_frame = 'world'
        else:
            if not self.base_frame or self.base_pose is None or _now() - self.base_at > STATE_STALE:
                raise ValueError('no fresh base pose')
            base_frame = self.base_frame
            x, y, z, yaw = self._room_dock_base(self.task, 'pick') if self.room_laser else self.base_pose
            world_from_base[:3, :3] = Rotation.from_euler('z', yaw).as_matrix()
            world_from_base[:3, 3] = [x, y, z]
        # The camera and its carrier are still here, so the latest transform is the image's.
        t = self.tf.lookup_transform(base_frame, rgb.header.frame_id, rclpy.time.Time()).transform
        base_from_camera = np.eye(4)
        base_from_camera[:3, :3] = Rotation.from_quat([t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w]).as_matrix()
        base_from_camera[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
        inputs = dict(rgb=pixels(rgb), depth=pixels(depth, True), k=np.asarray(info.k).reshape(3, 3),
                      distortion=np.asarray(info.d), world_from_camera=world_from_base @ base_from_camera)
        if self.workcell_rgbd:
            inputs['k'] = workcell_intrinsics(info.k, rgb.width, rgb.height,
                                              self.get_parameter('rgbd_simulator').value)
        try:
            result = estimate_primitive(**inputs, binding=self.rgbd_bindings[name], held=held)
        except ValueError:
            self._rejected_frame = dict(**inputs, binding=json.dumps(self.rgbd_bindings[name], default=_plain))
            raise
        result['stamp_s'] = stamp(rgb)
        result['camera_frame'] = rgb.header.frame_id
        return result

    def _object_pose(self, task, phase, *, arm_base=None):
        """[x, y, z, qw, qx, qy, qz] the arm phase plans with: truth, or the camera's estimate."""
        name = task['object']
        if task['pose_source'] != 'rgbd':
            if _now() - self.truth_at > STATE_STALE:
                raise ValueError('object truth stale')
            return list(self.truth[name])
        if phase['name'] in ('pick', 'pick_place'):
            return list(task['perceived']['position']) + list(task['perceived']['orientation_wxyz'])
        # Place: where the grasp-time offset puts the object on the measured tool.
        from scipy.spatial.transform import Rotation
        offset, relative = task['held_in_tool']
        position, rotation = self._measured_tcp(name, base=arm_base)
        w_x_y_z = Rotation.from_matrix(rotation @ np.asarray(relative)).as_quat()[[3, 0, 1, 2]]
        return list(position + rotation @ np.asarray(offset)) + w_x_y_z.tolist()

    def _planning_mount(self, name):
        if getattr(self, 'mobile', None) and name in self.mobile.get('tilt_compensated_objects', ()):
            if not hasattr(self, 'base_up'):
                raise ValueError('Base orientation unavailable for the mounted arm')
            return dict(base_up=self.base_up)
        return {}

    def _measured_tcp(self, name, *, base=None):
        """World TCP position and rotation at the measured joints and base pose."""
        from robot_lab_mujoco.arm_pick_place import ArmScene, Box
        measured = self.measured()
        planned = set(self.spec.arm_joints + self.spec.finger_joints)
        held = {c['name']: c['measured'] for c in self.state.get('channels', [])
                if c.get('mode') == 'position' and c.get('measured') is not None and c['name'] not in planned}
        # Any object pose will do: only the arm is evaluated.
        scene = ArmScene(self.robot_mjcf, self.spec, [], Box(name, [0, 0, -5], [1, 0, 0, 0], self.object_sizes[name],
                                                             self.object_shapes.get(name, 'box')),
                         base=self.base_pose if base is None else base, held=held, **self._planning_mount(name))
        scene.set_joints({n: measured[n] for n in planned})
        return scene.tcp()

    def _pickup_base(self, task):
        """Reacquire both table faces after docking, including on an arm replan."""
        from robot_lab_utils.table_docking import pickup_pose

        dock = task.get('last_table_dock') or {}
        if (dock.get('support') != task['table'] or self.dock_scan is None
                or max(self.base_twist) >= STILL_SPEED):
            raise ValueError('Need a stopped pickup laser scan')
        scan, stamp, received = self.dock_scan
        if (not stamp > max(dock['stamp'], task['perceived']['accepted_stamps_s'][0])
                or not -.05 <= self._drive_clock() - stamp <= .45 or _now() - received > 2.):
            raise ValueError('Missing or stale pickup laser scan after docking')
        fit = pickup_pose(scan, self.dock_mount, self.supports[task['table']], dock,
                          self.supports[task['support']])
        base = self._laser_arm_base(task, 'pick', fit['pose'], stamp)
        task['plan'].setdefault('pickup_scans', []).append(dict(
            fit, support=task['table'], stamp=stamp))
        return base

    def _room_dock_base(self, task, phase):
        # The partition hides the other table. Refit the entire near edge
        # while stationary instead of using the F100 two-table estimator.
        from robot_lab_utils.table_docking import table_pose
        dock = task.get('last_table_dock') or {}
        support = task['table'] if phase == 'pick' else task['support']
        if (dock.get('support') != support or self.dock_scan is None
                or max(self.base_twist) >= STILL_SPEED):
            raise ValueError('Need a stopped scan at the selected table')
        scan, stamp, received = self.dock_scan
        if (not stamp >= dock['stamp'] or not -.05 <= self._drive_clock() - stamp <= .45
                or not 0. <= _now() - received <= 2.):
            raise ValueError('Missing or stale stopped table scan')
        fit = table_pose(scan, self.dock_mount, self.supports[support], dock, require_frontal=True)
        base = self._laser_arm_base(task, phase, fit['pose'], stamp)
        task['plan'][phase + '_edge_fit'] = dict(fit, support=support, stamp=stamp)
        return base

    def _placement_base(self, task):
        """Use the stopped delivery scan for both held-object FK and arm planning."""
        dock = task.get('last_table_dock') or {}
        pose, stamp = dock.get('pose'), dock.get('stamp')
        if (dock.get('support') != task['support'] or not isinstance(pose, (list, tuple))
                or len(pose) != 3 or not all(math.isfinite(v) for v in pose)
                or not stamp or not -.05 <= self._drive_clock() - stamp <= .45):
            raise ValueError('Missing or stale stopped laser fit for the delivery table')
        return self._laser_arm_base(task, 'place', pose, stamp)

    def _laser_arm_base(self, task, phase, pose, stamp):
        x, y, yaw = pose
        # On the flat F100 floor the two load states have calibrated ride
        # heights. Simulator feedback can veto the fit but cannot correct it.
        bx, by, height, heading = self.base_pose
        if (not all(math.isfinite(v) for v in (*pose, *self.base_pose))
                or math.hypot(x-bx, y-by) > self.dock_tolerance
                or abs(_wrap(yaw-heading)) > self.dock_yaw_tolerance):
            raise ValueError(f'{phase} laser pose disagrees with the base beyond docking tolerance')
        source = 'simulator height'
        if self.dock_base_z is not None:
            calibrated = self.dock_base_z[phase]
            if abs(height - calibrated) > .001:
                raise ValueError(f'{phase} base height outside the flat-floor calibration by more than 1 mm')
            task['plan'].setdefault('dock_heights', {})[phase] = dict(
                calibrated_m=calibrated, observed_m=height)
            height, source = calibrated, 'flat-floor calibration'
        task['plan'][phase + '_base_laser_stamp_s'] = stamp
        task['plan']['pose_sources'][phase + '_base'] = 'table laser x/y/yaw, ' + source
        return x, y, height, yaw

    def _stage_rate(self, task, stage):
        if stage != 'lift' or not self.mobile:
            return RATE
        cap = self.mobile.get('lift_rate_by_object', {}).get(task['object'], RATE)
        if type(cap) not in (float, int) or not 0. < cap <= RATE:
            raise ValueError('Lift rate must be positive and within the arm rate limit')
        return cap

    def _stage_ramp(self, stage):
        """Gentle starts and stops (``carry_ramp_s``) while the hand holds the object."""
        if stage in ('lift', 'over_support', 'lower') and self.config.get('carry_ramp_s'):
            return dict(ramp=self.spec.carry_ramp_s)
        return {}

    def _plan_arm(self, task, phase, *, reapproach=False):
        """Plan an arm phase from the measured arm, base and object."""
        from robot_lab_mujoco.arm_pick_place import (
            ArmScene, Box, from_box_frame, plan_grasp_retraction, plan_pick, plan_pick_place, synchronised)
        measured = self.measured()
        name = task['object']
        base = self.base if not self.mobile else self.base_pose
        if self.room_laser:
            base = self._room_dock_base(task, phase['name'])
        elif 'survey' in task:
            if phase['name'] == 'pick':
                base = self._pickup_base(task)
            elif phase['name'] == 'place':
                base = self._placement_base(task)
        pose = self._object_pose(task, phase, arm_base=base)
        compound = self.compound_payloads.get(name)
        obj = (compound.at_pose(pose[:3], pose[3:]) if compound else
               Box(name, pose[:3], pose[3:], self.object_sizes[name], self.object_shapes.get(name, 'box')))
        planned_joints = set(self.spec.arm_joints + self.spec.finger_joints)
        held = {c['name']: c['measured'] for c in self.state.get('channels', [])
                if c.get('mode') == 'position' and c.get('measured') is not None and c['name'] not in planned_joints}
        obstacles = task.get('arm_obstacles', self.arm_obstacles)
        mount = self._planning_mount(name)
        scene = ArmScene(self.robot_mjcf, self.spec, obstacles, obj, base=base, held=held, **mount)
        if mount:
            task['plan'][phase['name'] + '_base_up'] = list(mount['base_up'])
        _intersect_arm_limits(scene.limits, self.arm_limits)
        start = _within_limits({n: float(measured[n]) for n in self.spec.arm_joints}, self.arm_limits)
        previous = dict(start)
        options = dict(approach=task['approach'], lift=task['lift'], seeds=self.seeds)
        support = self.supports[task['support']]
        if reapproach:
            planned = dict(stages=plan_grasp_retraction(scene, start,
                {n: measured[n] for n in self.spec.finger_joints}, obj.position[2] + task['approach']))
        elif phase['name'] == 'pick_place':
            if task.get('return_home'):
                options['home'] = self.seeds[0]
            planned = plan_pick_place(scene, start, obj, support, place_xy=from_box_frame(support, task['place_offset']),
                                      turn=task['place_turn'], **options)
            task['plan'].update(grasp_width_m=planned['grasp_width_m'], place_centre=planned['place_centre'],
                                place_orientation=planned['place_orientation'])
        elif phase['name'] == 'pick':
            if obj.shape == 'cylinder' and 'cylinder_wrist_yaw_rad' in self.mobile:
                options['preferred_tool_yaw'] = base[3] + float(self.mobile['cylinder_wrist_yaw_rad'])
            if obj.shape == 'cylinder' and self.mobile.get('cylinder_approach_m'):
                # The wrist turns as the arm extends. On Isaac the open TIAGo
                # fingers swept through the lid before the vertical descent.
                backend = self.get_parameter('rgbd_simulator').value
                minimum = float(self.mobile['cylinder_approach_m'].get(backend, 0.))
                if not 0. <= minimum <= .25:
                    raise ValueError('Cylinder approach must be within 0–0.25 m')
                options['approach'] = max(options['approach'], minimum)
                task['plan']['pick_approach_m'] = options['approach']
            if task['pose_source'] == 'rgbd' and self.held_look.get('grasp_raise_m'):
                # Grip higher so the wrist camera sees the held object's whole top face.
                options['grasp_raise'] = float(self.held_look['grasp_raise_m'])
                task['plan']['grasp_raise_m'] = options['grasp_raise']
            planned = plan_pick(scene, start, obj, **options)
            if 'preferred_tool_yaw' in options:
                task['plan']['pick_tool_yaw_rad'] = float(planned['tool_yaw'])
            if self.mobile.get('carry_posture'):
                # Fold the held object in before the carry (Stretch 3: the telescope retracts),
                # so the carried arm stays inside mobile.carry_radius.
                lifted = planned['stages'][-1]
                posture = dict(lifted['waypoints'][-1], **{n: float(v) for n, v in self.mobile['carry_posture'].items()})
                fold = scene.joint_segment(lifted['waypoints'][-1], posture, lifted['fingers'], allow_fingers=True)
                planned['stages'].append(dict(stage='stow_for_carry', waypoints=fold, fingers=lifted['fingers']))
            task['plan'].update(grasp_width_m=planned['grasp_width_m'], pick_base_measured=[round(v, 4) for v in base])
            # The lift is judged against truth, whatever the plan used.
            task['object_start'] = list(self.truth[name][:3])
            # The object's planned pose relative to the tool at the grasp.
            task['held_in_tool'] = tuple(np.array(a, dtype=float) for a in scene.attached)
        else:
            fingers = {n: float(measured[n]) for n in self.spec.finger_joints}
            task['plan']['place_base_measured'] = [round(v, 4) for v in base]
            if self.spec.pad_geoms and not self._pad_check(name)['passed']:
                raise ValueError('Both pads must retain the object before planning placement')
            scene.set_joints(dict(start, **fingers))
            scene.attach(measured_grasp=bool(self.spec.pad_geoms))
            # The open fingertips must clear the top before the base backs up.
            retreat = float(self.mobile.get('release_retreat_m', 0.))
            if not 0. <= retreat <= .25:
                raise ValueError('Release retreat must be within 0–0.25 m')
            options['approach'] = max(options['approach'], retreat)
            task['plan']['release_retreat_m'] = options['approach']
            if self.mobile.get('arm_mount'):
                # Along the edge the place point is free: put it in the arm's
                # measured plane, which the docked heading error has swung.
                mx, my, heading = (float(v) for v in self.mobile['arm_mount'])
                bx, by, _bz, yaw = base
                origin = np.array([bx + math.cos(yaw)*mx - math.sin(yaw)*my, by + math.sin(yaw)*mx + math.cos(yaw)*my])
                direction = np.array([math.cos(yaw + heading), math.sin(yaw + heading)])
                planned_xy = np.asarray(task['plan']['place_xy'], dtype=float)
                projected = origin + direction * float((planned_xy - origin) @ direction)
                task['plan']['place_xy_planned'] = task['plan']['place_xy']
                task['plan']['place_xy'] = [round(float(v), 4) for v in projected]
            planned, point, rejected = _place_on_support(
                scene, start, obj, support, task['plan']['place_xy'], base,
                self.mobile.get('search_place_inset') is True,
                seed_joint=self.mobile.get('placement_seed_joint'),
                grasp_width=task['plan']['grasp_width_m'], measured_fingers=fingers, **options)
            if rejected:
                task['plan'].update(place_xy=point, rejected_placements=rejected)
            if 'placement_ik_seed' in planned:
                task['plan']['placement_ik_seed'] = planned['placement_ik_seed']
            task['plan'].update(place_centre=planned['place_centre'], place_orientation=planned['place_orientation'])
        stages = []
        for stage in planned['stages']:
            targets = synchronised(stage['waypoints'], previous, self._stage_rate(task, stage['stage']),
                                   PERIOD, self.rate_caps, **self._stage_ramp(stage['stage']))
            previous = dict(stage['waypoints'][-1])
            stages.append(dict(name=stage['stage'], targets=targets,
                               fingers={n: v for n, v in stage['fingers'].items() if n in self.finger_masters},
                               finger_goal=stage['fingers']))
        task.update(stages=stages, index=0, step=0, scene=scene, obj=obj, stage=stages[0]['name'],
                    stage_started=_now(), stage_started_sim=self._drive_clock())
        self._require_feedback_after_planning(task)
        task.pop('wait_until', None)
        self.message = 'Planned %d %s stages; executing.' % (len(stages), phase['name'])

    def _require_feedback_after_planning(self, task):
        if self.mobile and not self.steady_command_timer and not self.workcell_rgbd:
            return
        # Planning blocks this node's executor, for up to a second on a fixed
        # arm: the last state then looks stale until the queued one is read.
        # Require new feedback before sending any of the route built from the
        # earlier pose. Compare motion across the planning interval in one
        # frame, independent of the difference between the scan and simulator.
        task['arm_plan_feedback'] = (task['stage_started'], self.base_pose if self.mobile else self.base,
                                     tuple(self.truth[task['object']][:3]))

    # --- execution ----------------------------------------------------------------
    def _send(self, targets):
        self.command_pub.publish(String(data=json.dumps(dict(plant_id=self.state.get('plant_id'), targets=targets))))

    def _maintain_lift_grip(self, stage):
        """Take up small shaft drift during lift, only with fresh bilateral contact."""
        name = self.task['object']
        settings = (self.object_closure or {}).get(name)
        planned = self.task.get('planned_close')
        if not settings or not planned:
            return
        contact = self.state.get('grip_contacts') or {}
        stamp = contact.get('sim_time_s')
        if not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
            return
        previous = stage.get('grip_stamp')
        if previous is not None and stamp <= previous:
            return
        stage['grip_stamp'] = stamp
        if previous is None or not 0. <= self._sim_seconds() - stamp <= .15:
            return
        reading = self._pad_check(name)
        if not reading['passed'] or max(reading['pad_normal_force_n'].values()) >= settings['force_n']:
            return
        shaft, = planned
        current = self.task['loaded_grip'][shaft]
        measured = self.measured()[shaft]
        if not math.isfinite(measured):
            return
        # The controller closes towards smaller angles. Never exceed the
        # planned closure, original compliance bound or 12 mrad of take-up.
        start = stage.setdefault('initial_grip_rad', current)
        target = max(planned[shaft], measured - settings['max_deflection_rad'],
                     start - .012, current - .01 * min(stamp - previous, .1))
        if target < current:
            self.task['loaded_grip'] = {shaft: target}

    def _stage_fingers(self, stage):
        if stage['name'] == 'lift' and 'loaded_grip' in self.task:
            self._maintain_lift_grip(stage)
        if stage['name'] in ('lift', 'over_support', 'lower') and 'loaded_grip' in self.task:
            stage['fingers'] = self.task['loaded_grip']
        goals = stage['fingers']
        if not self.spec.aperture or stage['name'] != 'close':
            return goals
        if 'metered_close' not in stage:
            low, high = sorted((self.spec.aperture[0][0], self.spec.aperture[-1][0]))
            measured = self.measured()
            stage['metered_close'] = {name: min(high, max(low, measured[name])) for name in goals}
        reference = stage['metered_close']
        name, = goals
        limit = self.close_max_deflection
        step = CALIBRATED_CLOSE_RATE * PERIOD
        if self.close_pad_force is not None:
            # A mesh contact margin can stop the jaws well before the nominal
            # aperture. Hold the last command as soon as both named pads load.
            # The normal independent sample, alignment and coupling gates
            # still have to pass before this reference can be used for lift.
            reading = self._pad_check(self.task['object'])
            target_force = self.close_pad_force
            settings = (self.object_closure or {}).get(self.task['object'])
            if settings:
                # Only allow extra shaft travel against a two-sided load.
                # Resume metering if a transient peak fades during settling.
                goals = stage['fingers'] = stage.setdefault('planned_close', dict(goals))
                target_force = settings['force_n']
                if reading['passed']:
                    # Only use the wider compliance range on a new contact
                    # frame. As the pinch builds, meter the remaining load
                    # in small increments instead of jumping 10 mrad.
                    stamp = self.state['grip_contacts'].get('sim_time_s')
                    if (type(stamp) not in (int, float) or not math.isfinite(stamp)
                            or not 0. <= self._sim_seconds() - stamp <= .15
                            or stamp <= stage.get('close_stamp', -math.inf)):
                        return reference
                    stage['close_stamp'] = stamp
                    limit = settings['max_deflection_rad']
                    deficit = target_force - min(reading['pad_normal_force_n'].values())
                    step = min(step, max(.001, .004 * deficit / target_force))
            if reading['passed'] and min(reading['pad_normal_force_n'].values()) >= target_force:
                stage['fingers'] = dict(reference)
                return reference
        error = goals[name]-reference[name]
        if limit is not None:
            # Harmonic's F100 makes first contact near 0.52 rad. Take up
            # free travel at most at the native shaft rate, then meter.
            if reference[name] > .62 and not any(reading['pad_normal_force_n'].values()):
                step = min(.20, self.rate_caps[name]) * PERIOD
        target = goals[name] if abs(error) <= step else reference[name]+math.copysign(step, error)
        if limit is not None:
            # A unilateral contact can stall the shaft well before the
            # nominal aperture. Do not wind up the servo against one pad.
            target = max(target, self.measured()[name] - limit)
        reference[name] = target
        return reference

    def _tcp(self, task):
        scene = task['scene']
        measured = self.measured()
        scene.detach()
        scene.set_joints({n: measured[n] for n in self.spec.arm_joints + self.spec.finger_joints})
        return scene.tcp()

    def _sample_open_tool(self, task, samples, actual_tcp, now, required):
        """Keep a rolling window of independent, fresh target and tool observations."""
        stamps = (self.link_poses_at, self.truth_at)
        if (actual_tcp is not None and now-min(*stamps, self.base_at) <= GRASP_ALIGN_FEEDBACK_AGE_S
                and max(self.base_twist) < STILL_SPEED):
            if not samples or all(new > previous for new, previous in zip(stamps, samples[-1][0])):
                # The support check uses simulator feedback. Keep the
                # target at the observed centre in overhead-camera mode.
                target = self._object_pose(task, {'name': 'pick'})
                offset = np.asarray(target[:2]) - actual_tcp[:2]
                if np.isfinite(offset).all():
                    samples.append((stamps, offset))
                    del samples[:-required]
        else:
            samples.clear()

    def _observe_open_hold(self, task, phase):
        """Observe fresh pairs between slow Gazebo waypoints without advancing the arm."""
        if (self.close_max_deflection is None or phase['kind'] != 'arm' or phase['name'] != 'pick'
                or not self.mobile or self.mobile.get('align_live_grasp') is not True
                or not self.spec.pad_geoms or (task['pose_source'] != 'truth' and not self.workcell_rgbd)):
            return
        stage = task['stages'][task['index']]
        if stage['name'] in ('down_to_grasp', 'align_grasp') and task['step'] == len(stage['targets']):
            self._sample_open_tool(task, task.setdefault('grasp_alignment_samples', []),
                                   self._tcp_truth(), _now(), 5)

    def _check_grasp_alignment(self, task, stage, tcp):
        """Measure tool/payload alignment with the jaws open and the base held."""
        if (not self.mobile or self.mobile.get('align_live_grasp') is not True
                or not self.spec.pad_geoms or (task['pose_source'] != 'truth' and not self.workcell_rgbd)
                or stage not in ('down_to_grasp', 'align_grasp')):
            return dict(passed=True)
        now = _now()
        actual_tcp = self._tcp_truth()
        name = task['object']
        support = self._table_under(name)
        if support is None or support.name != task['table']:
            return dict(passed=False, reason='payload has left the pickup support')
        samples = task.setdefault('grasp_alignment_samples', [])
        # The compliant Harmonic mount can cross the target several times
        # after a raised correction. Observe a full settling interval before
        # planning another correction or closing on a transient crossing.
        harmonic = self.steady_command_timer and self.close_max_deflection is not None
        required = 5 if harmonic else PAD_SETTLE_SAMPLES
        self._sample_open_tool(task, samples, actual_tcp, now, required)
        elapsed = now-task.setdefault('grasp_alignment_started', now)
        timeout = elapsed > GRASP_ALIGN_TIMEOUT_S
        settling = False
        if self.steady_command_timer:
            # A loaded Harmonic simulation can run at 0.2x. Give a moving
            # wrist the full settling interval, but never wait indefinitely
            # on a paused clock or extend the deadline for missing feedback.
            sim = self._sim_seconds()
            started = task.setdefault('grasp_alignment_sim_start', sim)
            if sim < started:
                return dict(passed=False, reason='simulation clock reset during grasp alignment')
            settling = harmonic and sim-started < 1.
            # Motion invalidates the sample window, but is still live
            # feedback. A single moving frame must not switch a slow
            # Harmonic run back to the four-second wall deadline.
            live = (harmonic and actual_tcp is not None
                    and now - min(self.link_poses_at, self.truth_at, self.base_at)
                    <= GRASP_ALIGN_FEEDBACK_AGE_S)
            if samples or live:
                timeout = sim-started > GRASP_ALIGN_TIMEOUT_S or elapsed > 10 * GRASP_ALIGN_TIMEOUT_S
        oldest_age = now-min(samples[0][0]) if samples else None
        timing = {}
        if harmonic:
            # Keep the actual age of each paired observation for slow-clock diagnostics.
            timing['alignment_pair_ages_s'] = [
                [round(now-tool, 4), round(now-payload, 4)] for (tool, payload), _ in samples]
        spread = max((float(np.linalg.norm(offset-samples[-1][1])) for _, offset in samples), default=None)
        if (len(samples) < required or settling
                or oldest_age > required * GRASP_ALIGN_FEEDBACK_AGE_S or spread > .001):
            return (dict(passed=False, reason='no stable measured tool alignment', alignment_samples=len(samples),
                         alignment_oldest_age_s=oldest_age, alignment_spread_m=spread, settling=settling, **timing,
                         tool_feedback_age_s=(round(now-self.link_poses_at, 3)
                                              if math.isfinite(self.link_poses_at) else None),
                         base_twist=list(self.base_twist))
                    if timeout else None)
        shift = np.median([offset for _, offset in samples], axis=0)
        error = float(np.linalg.norm(shift))
        tolerance = self.mobile.get('grasp_alignment_tolerance_m', GRASP_ALIGN_TOLERANCE_M)
        checks = dict(live_grasp_error_m=round(error, 5), alignment_target_source=task['pose_source'],
                      measured_tool_xyz_m=actual_tcp.tolist(),
                      correction_xy_m=shift.tolist(), grasp_alignment_tolerance_m=tolerance, **timing)
        if error <= tolerance:
            return dict(passed=True, **checks)
        corrections = task.get('grasp_alignment_corrections', 0)
        previous_error = task.get('grasp_alignment_previous_error', math.inf)
        # A compliant mount can cross the camera centre on the first move.
        # If the residual reversed and shrank by at least 10%, permit one
        # half-step, then require fresh measurements before closing as usual.
        previous_shift = task.get('grasp_alignment_previous_shift')
        damped = (harmonic and corrections == 1 and previous_shift is not None
                  and error <= .9 * previous_error and np.dot(previous_shift, shift) < 0.)
        if (error > GRASP_ALIGN_MAX_M or corrections >= GRASP_ALIGN_MAX_CORRECTIONS
                or (not damped and error + GRASP_ALIGN_MIN_IMPROVEMENT_M >= previous_error)):
            return dict(passed=False, reason='measured TCP is outside the grasp alignment tolerance', **checks)
        from robot_lab_mujoco.arm_pick_place import PlanningError

        try:
            correction = .5 * shift if damped else shift
            checks['planned_shift_xy_m'] = correction.tolist()
            self._plan_grasp_alignment(task, tcp, actual_tcp, correction)
        except (PlanningError, ValueError) as exc:
            return dict(passed=False, reason=str(exc), **checks)
        task.update(grasp_alignment_corrections=corrections + 1, grasp_alignment_previous_error=error,
                    grasp_alignment_previous_shift=shift.tolist())
        task.pop('grasp_alignment_started')
        task.pop('grasp_alignment_sim_start', None)
        samples.clear()
        return dict(passed=True, align=True, alignment_correction=corrections + 1,
                    alignment_path=task.get('grasp_alignment_path'), **checks)

    def _plan_grasp_alignment(self, task, tcp, actual_tcp, shift):
        """Replace closure and lift with a collision-checked aligned continuation."""
        from robot_lab_mujoco.arm_pick_place import ArmScene, Box, plan_pick_lift, synchronised

        measured = self.measured()
        current = _within_limits({name: measured[name] for name in self.spec.arm_joints}, self.arm_limits)
        opened = dict.fromkeys(self.spec.finger_joints, self.spec.finger_open)
        obj = task['obj']
        pose = self._object_pose(task, {'name': 'pick'})
        obj = Box(obj.name, pose[:3], pose[3:], obj.size, obj.shape)
        # The live TCP can be displaced from the frozen kinematic scene by
        # base compliance. Shift only the private planning root so collision
        # checks near the payload use the observed lateral tool position.
        bias = np.asarray(actual_tcp[:2]) - np.asarray(tcp[:2])
        if not np.isfinite(bias).all() or np.linalg.norm(bias) > GRASP_ALIGN_MAX_M:
            raise ValueError('Measured tool bias exceeds the grasp alignment limit')
        bx, by, bz, yaw = task['scene'].base
        # The correction is relative to the original kinematic scene. Keep
        # its frozen orientation so the bias is applied exactly once.
        up = getattr(task['scene'], 'base_up', None)
        mount = {} if up is None else dict(base_up=up)
        held = {c['name']: c['measured'] for c in self.state.get('channels', [])
                if c.get('mode') == 'position' and c.get('measured') is not None
                and c['name'] not in current and c['name'] not in opened}
        scene = ArmScene(self.robot_mjcf, self.spec, task.get('arm_obstacles', self.arm_obstacles), obj,
                         base=(bx + bias[0], by + bias[1], bz, yaw), held=held, **mount)
        _intersect_arm_limits(scene.limits, self.arm_limits)
        scene.set_joints(dict(current, **opened))
        position, rotation = scene.tcp()
        target = position + [*shift, 0.]
        goal = scene.solve(target, rotation, current, opened, position_tolerance=.0005)
        if goal is None or max(abs(goal[name]-current[name]) for name in current) > .20:
            raise ValueError('No IK for the measured grasp alignment')
        # The lateral correction happens clear of the payload: a sideways move
        # at grasp height let an unsensed jaw part push the block 2.5 mm and
        # hold joint 4 1.3 mrad off its target (Isaac F100, 2026-11-22).
        # Rise by the approach height, shift, then descend straight down.
        # Without IK for the raised path (the F100 reach is tight), the
        # lateral move at grasp height is kept and recorded.
        from robot_lab_mujoco.arm_pick_place import PlanningError
        clear = np.array([0., 0., min(float(task['approach']), GRASP_ALIGN_RISE_M)])
        try:
            legs = []
            for leg, start, end, allow in (('rise', current, position + clear, True),
                                           ('shift', None, target + clear, False),
                                           ('descend', None, target, True)):
                try:
                    legs.append(scene.straight_line(start or legs[-1][-1], end, rotation, opened,
                                                    **({'allow_fingers': True} if allow else {})))
                except PlanningError as exc:
                    raise PlanningError('raised alignment %s: %s' % (leg, exc)) from exc
            scene.set_joints(dict(legs[-1][-1], **opened))
            if np.linalg.norm(scene.tcp()[0] - target) > .001:
                raise PlanningError('raised alignment does not end on the aligned target')
            goal, align = legs[-1][-1], [waypoint for path in legs for waypoint in path]
            task['grasp_alignment_path'] = 'raised'
        except PlanningError as exc:
            task['grasp_alignment_path'] = 'lateral (%s)' % exc
            scene.set_joints(dict(current, **opened))
            align = scene.joint_segment(current, goal, opened, allow_fingers=True)
        lift, closed = plan_pick_lift(scene, goal, obj, target, rotation, task['plan']['grasp_width_m'], task['lift'])
        continuation = []
        for stage, waypoints, fingers in (('align_grasp', align, opened), ('close', [goal], closed), ('lift', lift, closed)):
            targets = synchronised(waypoints, current, self._stage_rate(task, stage), PERIOD, self.rate_caps,
                                   **self._stage_ramp(stage))
            continuation.append(dict(name=stage, targets=targets,
                                     fingers={n: fingers[n] for n in self.finger_masters}, finger_goal=fingers))
            current = waypoints[-1]
        task['stages'][task['index'] + 1:] = continuation
        task['scene'] = scene
        task['held_in_tool'] = tuple(np.array(value, dtype=float) for value in scene.attached)

    def _tick(self):
        try:
            self._advance()
        except Exception as exc:  # noqa: BLE001 - a task error must stop the arm, not the node
            self.get_logger().error('pick and place error: %r' % exc)
            self._finish('failed', 'internal error: %s' % exc)

    def _retry_after_close_timeout(self, task, phase):
        """Reopen and reapproach one shifted, still-supported object."""
        if (self.config.get('retry_shifted_grasp') is not True or not self.spec.pad_geoms
                or task.get('grasp_reapproached') or task['pose_source'] != 'truth'
                or phase['name'] not in ('pick', 'pick_place') or self.carried_footprint is not None):
            return False
        name = task['object']
        pose = self.truth[name]
        displacement = math.dist(task['object_start'], pose[:3])
        if not REAPPROACH_MIN_SHIFT_M <= displacement <= REAPPROACH_MAX_SHIFT_M:
            return False
        support = self._table_under(name)
        if support is None or (task.get('table') and support.name != task['table']):
            return False
        task['grasp_reapproached'] = True
        task['reapproach_support'] = support.name
        coupling = self.state.get('coupling_error') or {}
        task['log'].append(dict(phase='grasp_reapproach', object_position=list(pose[:3]),
                                previous_object_position=list(task['object_start']),
                                displacement_m=round(displacement, 4), support=support.name,
                                max_follower_error_rad=max(map(abs, coupling.values()), default=0.),
                                pad_normal_force_n=self._pad_check(name)['pad_normal_force_n']))
        self._plan_arm(task, phase, reapproach=True)
        return True

    def _check_pregrasp_anchor(self, task, tcp):
        """Check the held tool and supported object against the plan's base pose."""
        now = _now()
        if (max(self.base_twist) >= STILL_SPEED or now-self.base_at > PAD_SETTLE_MAX_GAP
                or now-self.truth_at > PAD_SETTLE_MAX_GAP):
            task.pop('pregrasp_still_since', None)
            return None
        # With a slow Nav2 graph two consecutive waypoints can already
        # span half a wall second. Allow the wheels and arm to settle for
        # half a simulated second before spending a limited replan.
        settle_time = self._sim_seconds() if self.steady_command_timer and task.get('transit') == 'nav2' else now
        if settle_time-task.setdefault('pregrasp_still_since', settle_time) < .5:
            return None
        planned = task['scene'].base
        actual = self.base_pose
        offset = np.asarray(tcp) - np.asarray(planned[:3])
        yaw = actual[3]-planned[3]
        c, s = math.cos(yaw), math.sin(yaw)
        transformed = np.asarray(actual[:3])+[c*offset[0]-s*offset[1], s*offset[0]+c*offset[1], offset[2]]
        planned_up = getattr(task['scene'], 'base_up', None)
        if planned_up is not None:
            from robot_lab_mujoco.arm_pick_place import mounted_rotation
            local = mounted_rotation(planned[3], planned_up).inv().apply(offset)
            transformed = np.asarray(actual[:3]) + mounted_rotation(actual[3], self.base_up).apply(local)
        tool_drift = float(np.linalg.norm(transformed-tcp))
        # A camera's fitting error is not displacement. Keep its pose for
        # planning and use simulator samples only to reject a disturbed target.
        reference = task['object_start'] if task.get('pose_source') == 'rgbd' else task['obj'].position
        payload_drift = math.dist(self.truth[task['object']][:3], reference)
        drift = max(tool_drift, payload_drift)
        diagnostics = dict(pregrasp_base=list(actual), projected_tool_drift_m=round(tool_drift, 5),
                           payload_drift_m=round(payload_drift, 5))
        support = self._table_under(task['object'])
        if support is None or support.name != task['table']:
            return dict(passed=False, reason='payload has left the pickup support', **diagnostics)
        replans = task.get('pregrasp_replans', 0)
        previous_drift = task.get('pregrasp_previous_drift', math.inf)
        can_replan = replans < PREGRASP_MAX_REPLANS and drift + PREGRASP_REPLAN_M < previous_drift
        limit = PREGRASP_MAX_DRIFT_M if can_replan else PREGRASP_RECHECK_M
        if drift > limit:
            return dict(passed=False, reason='base or payload drifted beyond the pregrasp tolerance', **diagnostics)
        return dict(passed=True, replan=can_replan and drift > PREGRASP_REPLAN_M,
                    **diagnostics)

    def _advance(self):
        if self.stopping_nav:
            self._twist(0.0, 0.0)
            if self._nav_status(self.stopping_nav, cancel=True) is not None:
                self.stopping_nav = None
            return
        task = self.task
        if task is None:
            return
        self.heartbeat_pub.publish(Empty())
        plan_feedback = task.get('arm_plan_feedback')
        if plan_feedback is not None:
            planned_at, base, obj = plan_feedback
            stamps = (self.state_at, self.truth_at, self.base_at) if self.mobile else (self.state_at, self.truth_at)
            if min(stamps) <= planned_at:
                if _now() - planned_at > STATE_STALE:
                    return self._finish('failed', 'Fresh feedback did not return after arm planning')
                self.message = 'Waiting for fresh feedback after arm planning.'
                if self.mobile:
                    self._twist(0., 0.)
                return
            updated = self.truth.get(task['object'])
            if (updated is None or math.dist(updated[:3], obj) > .005 or
                    (self.mobile and (math.dist(self.base_pose[:3], base[:3]) > .005 or
                                      abs(_wrap(self.base_pose[3] - base[3])) > math.radians(2.)))):
                return self._finish('failed', 'The base or payload moved while planning the arm route')
            task.pop('arm_plan_feedback')
        if _now() - self.state_at > STATE_STALE or self.state.get('fault'):
            # A latched fault rejects every later command, so the status no longer names it.
            return self._finish('failed', 'articulation state stale or faulted: %s' % (
                self.state.get('fault') or self.state.get('status')))
        if _now() - self.truth_at > STATE_STALE or task['object'] not in self.truth:
            # When the workcell cameras subscribe, Gazebo can briefly lag
            # publishing model poses. Stay parked with no arm command and
            # discard buffered images until a new pose arrives.
            phase = task['phases'][task['phase_index']]
            if (self.mobile and self.workcell_rgbd and phase['kind'] == 'look'
                    and _now() - phase['started'] < 3. and max(self.base_twist) < STILL_SPEED
                    and _now() - self.base_at <= STATE_STALE):
                self.camera.clear()
                phase['estimates'] = []
                phase['settled'] = None
                self.message = 'Parked while waiting for fresh object feedback.'
                return self._twist(0., 0.)
            return self._finish('failed', 'Selected object pose is unavailable or stale')
        if obstacle := self._moved_compound(task):
            return self._finish('failed', f'Loose compound obstacle {obstacle} moved or lost feedback')
        phase = task['phases'][task['phase_index']]
        if _now() - task.get('traced', -math.inf) >= TRACE_PERIOD:
            self._trace(task)
        if phase['kind'] == 'ground':
            return self._check_ground(task, phase)
        if phase['kind'] == 'drive':
            return self._drive(task, phase)
        if self.steady_command_timer:
            # Keep drive commands and ownership alive in wall time. Arm
            # waypoints must still advance at the planned simulation rate.
            sim = self._sim_seconds()
            previous = phase.get('last_executor_sim_time', -math.inf)
            if sim < previous:
                return self._finish('failed', 'Simulation clock reset during manipulation')
            # At 0.1x, a 100 ms arm waypoint takes a wall second. Read
            # independent tool/object updates on the steady timer. Only a
            # settled simulation tick may start the dwell or close the jaws.
            self._observe_open_hold(task, phase)
            if (sim - previous < PERIOD - 1e-6 and
                    (phase['kind'] != 'arm' or not self._stage_expired(task))):
                return
            phase['last_executor_sim_time'] = sim
        if phase['kind'] == 'look':
            return self._look(task, phase)
        if self.mobile:
            if _now() - self.base_at > STATE_STALE:
                return self._finish('failed', 'base pose stale')
            interlock = task['interlock']
            interlock['max_base_speed_in_arm_phases'] = max(interlock['max_base_speed_in_arm_phases'], self.base_twist[0])
            interlock['max_base_turn_in_arm_phases'] = max(interlock['max_base_turn_in_arm_phases'], self.base_twist[1])
        stage = task['stages'][task['index']]
        if (self.spec.pad_geoms and stage['name'] in ('lift', 'over_support', 'lower')
                and self._pads_lost(stage, task['object'])):
            return self._finish('failed', '%s: lost bilateral contact with the payload' % stage['name'])
        if self._stage_expired(task):
            if stage['name'] == 'close' and self._retry_after_close_timeout(task, phase):
                return
            details = self._timeout_details(task, stage)
            if stage['name'] == 'close' and self.spec.pad_geoms:
                loads = self._pad_check(task['object'])['pad_normal_force_n']
                coupling = self.state.get('coupling_error') or {}
                skew = max((abs(value) for value in coupling.values()), default=0.)
                details += ' (pad loads left %.3f N, right %.3f N; maximum follower error %.4f rad)' % (
                    loads['left'], loads['right'], skew)
            return self._finish('failed', 'stage %s timed out%s' % (stage['name'], details))
        if (stage['name'] == 'lift' and 'pads_lost_at' in stage
                and task['object'] in (self.object_closure or {})):
            # Hold the last waypoint and preload during contact dropout.
            # Do not keep lifting or squeeze against one pad. The normal
            # contact-loss and stage deadlines above still run.
            if task['step']:
                self._send(dict(stage['targets'][task['step'] - 1], **task['loaded_grip']))
            return
        if stage['name'] == 'close':
            # Before the first closing command: a metered close only reaches
            # _settled with the fingers already on the part.
            measured = self.measured()
            stage.setdefault('fingers_at_start', [measured[n] for n in self.spec.finger_joints])
        fingers = self._stage_fingers(stage)
        if task['step'] < len(stage['targets']):
            self._send(dict(stage['targets'][task['step']], **fingers))
            task['step'] += 1
            return
        if fingers != stage['fingers']:
            self._send(dict(stage['targets'][-1], **fingers))
            return
        if not self._settled(stage):
            self._send(dict(stage['targets'][-1], **stage['fingers']))
            return
        check = self._check(task, stage['name'])
        if check is None:
            return                              # still waiting on a timed observation
        tcp, rotation = self._tcp(task)
        if (check.get('passed') and self.mobile and stage['name'] == 'above_object' and phase['name'] == 'pick'
                and self.mobile.get('reanchor_before_descent') is True
                and (task['pose_source'] == 'truth' or self.workcell_rgbd)):
            anchor = self._check_pregrasp_anchor(task, tcp)
            if anchor is None:
                return
            check.update(anchor)
        elif check.get('passed') and phase['name'] == 'pick' and stage['name'] in ('down_to_grasp', 'align_grasp'):
            check = self._check_grasp_alignment(task, stage['name'], tcp)
            if check is None:
                return
        task['log'].append(dict(stage=stage['name'], seconds=round(_now() - task['stage_started'], 2),
                                object_truth=[round(v, 4) for v in self.truth[task['object']][:3]],
                                tcp_estimate=[round(float(v), 4) for v in tcp], **check))
        if not check.get('passed', True):
            return self._finish('failed', '%s: %s' % (stage['name'], check.get('reason')))
        if stage['name'] == 'close' and 'survey' in task:
            # Capture the actual encoders at bilateral closure, before lift.
            task['camera_close_tcp'] = (tcp.tolist(), rotation.tolist())
        if stage['name'] == 'close' and self.close_pad_force is not None:
            task['loaded_grip'] = dict(stage['fingers'])
            task['log'][-1]['loaded_grip'] = dict(task['loaded_grip'])
            task['planned_close'] = stage.get('planned_close')
        if check.get('replan'):
            task['pregrasp_replans'] = task.get('pregrasp_replans', 0) + 1
            task['pregrasp_previous_drift'] = max(check['projected_tool_drift_m'], check['payload_drift_m'])
            task.pop('pregrasp_still_since', None)
            task.pop('finger_history', None)
            return self._plan_arm(task, phase)
        # A telescoping arm can retract by tens of centimetres after lift.
        # Keep the extended hull until the measured stow and grip checks pass,
        # then require both costmaps to acknowledge the new occupied shape.
        if self.mobile and stage['name'] in ('lift', 'stow_for_carry'):
            try:
                self.carried_footprint = self._carry_outline(task)
            except ValueError as exc:
                # The load is already off the table. Preserve a stopped,
                # occupied footprint even when its estimate is rejected.
                self.carried_footprint = self._observed_outline(task)
                self._set_footprint(self.carried_footprint, task['object'])
                return self._finish('failed', f'Loaded footprint rejected. {exc}')
            self._set_footprint(self.carried_footprint, task['object'])
        elif self.mobile and phase['name'] == 'place' and stage['name'] == 'retreat':
            task['released_pose'] = list(self.truth[task['object']])
            self.carried_footprint = None
            self._set_footprint(None)
        task['index'] += 1
        task['step'] = 0
        task['stage_started'] = _now()
        task['stage_started_sim'] = self._drive_clock()
        task.pop('wait_until', None)
        task.pop('finger_history', None)
        if task['index'] >= len(task['stages']):
            if stage['name'] == 'retract_grasp':
                task['object_start'] = list(self.truth[task['object']][:3])
                return self._plan_arm(task, phase)
            return self._next_phase(task)
        task['stage'] = task['stages'][task['index']]['name']
        self.message = 'Stage %s' % task['stage']

    def _timeout_details(self, task, stage):
        """Distinguish a rejected command from a joint that could not track it."""
        final = dict(stage['targets'][-1], **stage.get('fingers', {}))
        channels = {c['name']: c for c in self.state.get('channels', [])}
        observations = {}
        for name, goal in final.items():
            channel = channels.get(name, {})
            observations[name] = dict(planned=goal, target=channel.get('target'),
                                      reference=channel.get('reference'), measured=channel.get('measured'),
                                      units=channel.get('units'))
        status = self.state.get('status') or ''
        task['log'].append(dict(stage=stage['name'], passed=False, reason='timeout',
                                controller_status=status, joints=observations))
        errors = {name: abs(obs['measured'] - obs['planned']) for name, obs in observations.items()
                  if name in stage['targets'][-1] and obs['measured'] is not None}
        details = ''
        if errors:
            worst = max(errors, key=errors.get)
            unit = observations[worst]['units'] or ''
            details = ' (%s is %.4f %s from target, %d joints outside tolerance)' % (
                worst, errors[worst], unit, sum(e > SETTLE_TOLERANCE for e in errors.values()))
        return details + (' · ' + status if status else '')

    def _stage_expired(self, task):
        wall_elapsed = _now() - task['stage_started']
        if self.steady_command_timer or task.get('stage_started_sim', 0.) > 0.:
            sim_elapsed = self._sim_seconds() - task['stage_started_sim']
            return sim_elapsed < 0. or sim_elapsed > STAGE_TIMEOUT or wall_elapsed > STAGE_WALL_BACKSTOP
        return wall_elapsed > STAGE_TIMEOUT

    def _next_phase(self, task):
        phase = task['phases'][task['phase_index']]
        task['log'].append(dict(phase=phase['name'], seconds=round(_now() - phase.get('started', task['started']), 2)))
        if self.mobile and phase['kind'] == 'arm' and self.stop_client.service_is_ready():
            # Hold the settled arm so that its residual target error does not
            # keep the base inhibited; the grip keeps its bounded squeeze.
            self.stop_client.call_async(Trigger.Request())
        task['phase_index'] += 1
        if task['phase_index'] >= len(task['phases']):
            return self._finish('succeeded', 'Placed %s on %s' % (task['object'], task['support']))
        try:
            self._start_phase(task)
        except Exception as exc:  # noqa: BLE001 - reported in the receipt
            return self._finish('failed', '%s not planned: %s' % (task['phases'][task['phase_index']]['name'], exc))

    def _check_clearance(self, task, phase):
        """Track the released object until the chassis has stopped clear."""
        pose = self.truth[task['object']]
        reference = task['released_pose']
        shift = math.dist(pose[:3], reference[:3])
        rotation = 2. * math.acos(min(1., abs(float(np.dot(pose[3:], reference[3:])))))
        phase['max_shift'] = max(phase.get('max_shift', 0.), shift)
        phase['max_rotation'] = max(phase.get('max_rotation', 0.), rotation)
        return dict(passed=bool(phase['max_shift'] < .005 and phase['max_rotation'] <= math.radians(3.)),
                    object_final_pose=[round(v, 5) for v in pose],
                    max_release_shift_m=round(phase['max_shift'], 5),
                    max_release_rotation_rad=round(phase['max_rotation'], 5))

    def _track_encoder_load(self, task, phase):
        """Guard the camera footprint throughout loaded driving, including docking."""
        envelope = task['plan']['payload_envelope']
        stamp = self.state['state_monotonic']
        if type(stamp) not in (int, float) or not -.05 <= _now() - stamp <= STATE_STALE:
            raise ValueError('stale arm encoder sample')
        record = phase.get('encoder_motion')
        if record:
            if stamp < record['last_stamp_s']:
                raise ValueError('arm encoder clock moved backwards')
            if stamp == record['last_stamp_s']:
                return
        position, rotation = self._tcp(task)
        center = encoder_center(task['perceived']['position'], envelope['close_tcp'],
                                (position, rotation), envelope['pickup_base'])
        shift = math.dist(center, envelope['center_base_m'])
        if not math.isfinite(shift):
            raise ValueError('nonfinite encoder shift')
        if not record:
            record = phase['encoder_motion'] = dict(first_stamp_s=stamp, samples=0)
        record.update(last_stamp_s=stamp, center_base_m=center.tolist(), samples=record['samples'] + 1)
        if shift > record.get('peak_m', -1.):
            record.update(peak_m=shift, peak_stamp_s=stamp, peak_center_base_m=center.tolist(),
                          peak_tcp=[position.tolist(), rotation.tolist()])
        if shift > CARRY_DRIFT:
            raise ValueError(f'encoder movement {shift * 1000:.1f} mm exceeded the transport allowance')

    def _drive(self, task, phase):
        """Follow the phase's waypoints on /cmd_vel; never while the articulation is active."""
        if self.base_pose is None or _now() - self.base_at > STATE_STALE:
            return self._finish('failed', 'base pose stale')
        release = None
        if phase['name'] == 'clear':
            release = self._check_clearance(task, phase)
            if not release['passed']:
                task['log'].append(dict(phase='clear_failed', **release))
                return self._finish('failed', 'Released object moved while the base was backing away')
        # Simulated seconds when the clock runs: Isaac drove the loaded F100 at
        # 4 % of real time, so a wall-clock budget timed out a carry that was
        # progressing (2026-11-22). A wall backstop catches a stalled clock.
        sim_elapsed = self._drive_clock() - phase.get('started_sim', 0.)
        if (phase.get('started_sim', 0.) > 0. and sim_elapsed > DRIVE_TIMEOUT) or \
                _now() - phase['started'] > DRIVE_WALL_BACKSTOP * DRIVE_TIMEOUT or \
                (phase.get('started_sim', 0.) <= 0. and _now() - phase['started'] > DRIVE_TIMEOUT):
            return self._finish('failed', 'drive %s timed out' % phase['name'])
        hold = task.get('initial_arm_hold')
        if hold is not None:
            if not hold.done():
                self.message = 'Waiting for the measured arm hold before driving.'
                return self._twist(0., 0.)
            if hold.exception() or not hold.result().success:
                return self._finish('failed', 'Arm hold was rejected before driving')
            if not self.state.get('holding'):
                self.message = 'Waiting for articulation feedback to confirm the hold.'
                return self._twist(0., 0.)
            task.pop('initial_arm_hold')
        interlock = task['interlock']
        interlock['drive_ticks'] += 1
        phase_label = phase['name'].replace('_', ' ').capitalize()
        if phase.get('carrying'):
            if 'payload_envelope' in task.get('plan', {}):
                try:
                    self._track_encoder_load(task, phase)
                except (KeyError, TypeError, ValueError, IndexError, OverflowError) as exc:
                    return self._finish('failed', f'Loaded arm check failed. {exc}')
            drift = float(np.linalg.norm(self._in_tilted_base(self.truth[task['object']][:3]) - np.asarray(phase['reference'])))
            phase['max_drift'] = max(phase.get('max_drift', 0.0), drift)
            if _now() - self.truth_at > STATE_STALE or drift > CARRY_DRIFT:
                offset = self._in_tilted_base(self.truth[task['object']][:3]) - np.asarray(phase['reference'])
                return self._finish('failed', 'object moved %.3f m relative to the base while carrying (%s)'
                                    % (drift, ', '.join('%+.3f' % v for v in offset)))
            if self.spec.pad_geoms and self._pads_lost(phase, task['object']):
                return self._finish('failed', 'Both pads must keep contact with the carried object')
            if (self.mobile.get('carry_drive_ramp_seconds', 0.) > 0. and 'pads_lost_at' in phase
                    and phase.get('nav_goal') is None):
                self.message = 'Pausing loaded drive while both pads regain contact.'
                phase.pop('carry_drive_command', None)
                return self._twist(0., 0.)
        if self.state.get('base_inhibited', self.state.get('active')):
            # The plant inhibits every drive command while the held arm moves.
            # An already-owned Nav2 goal can wait through that pause. Direct
            # driving and new goals need the interlock to clear first.
            interlock['drive_ticks_with_articulation_active'] += 1
            if phase.get('nav_goal') is None:
                self.message = f'{phase_label} paused while the arm settles.'
                phase.pop('carry_drive_command', None)
                return self._twist(0.0, 0.0)
            if self.state.get('holding') is not True or self.state.get('coupling_inhibited'):
                return self._finish('failed', 'Articulation interlock during a Nav2 leg')
        x, y, _z, yaw = self.base_pose
        if phase['waypoint'] < len(phase['waypoints']) and phase['waypoints'][phase['waypoint']].get('nav2'):
            self.message = f'{phase_label} using the owned Nav2 goal.'
            phase.pop('carry_drive_command', None)
            return self._nav2_leg(task, phase, phase['waypoints'][phase['waypoint']])
        # A Nav2 handoff can leave the laser looking at a side face.
        # Acquire the front edge once fully visible, mandatorily by
        # 12 cm. Never switch back to map steering after locking.
        last = phase['waypoints'][-1] if phase['waypoints'] else {}
        retreat = phase.get('laser_retreat')
        localized = self.mobile.get('nav_table_laser') and task.get('transit') == 'nav2'
        seek = localized and phase['waypoint'] == len(phase['waypoints']) - 1 and 'yaw' in last
        if (localized and not retreat and not phase.get('laser_dock')
                and phase['waypoint'] < len(phase['waypoints'])):
            try:
                x, y, yaw = self._approach_pose(phase)
            except ValueError as exc:
                phase.pop('carry_drive_command', None)
                self.message = f'Approach stopped. {exc}'
                if _now() - phase.setdefault('approach_wait', _now()) > 12.:
                    return self._finish('failed', self.message)
                return self._twist(0., 0.)
            phase.pop('approach_wait', None)
        if seek and math.hypot(last['x'] - x, last['y'] - y) <= HOLONOMIC_DOCK_CAPTURE_M:
            phase['laser_dock'] = True
        if retreat or seek or phase.get('laser_dock'):
            try:
                x, y, yaw = self._table_alignment(task, phase, retreat or last)
            except ValueError as exc:
                if retreat or phase.get('laser_dock'):
                    phase.pop('carry_drive_command', None)
                    phase.pop('still', None)
                    self.message = f'Table docking stopped. {exc}'
                    if _now() - phase.setdefault('laser_wait', _now()) > 12.:
                        return self._finish('failed', self.message)
                    return self._twist(0., 0.)
            else:
                phase.pop('laser_wait', None)
                if not retreat:
                    phase['laser_dock'] = True
                    if math.hypot(last['x'] - x, last['y'] - y) <= HOLONOMIC_DOCK_CAPTURE_M:
                        phase['precision_scan'] = True
        if phase['waypoint'] >= len(phase['waypoints']):
            phase.pop('carry_drive_command', None)
            self._twist(0.0, 0.0)
            self.message = f'{phase_label} destination reached. Waiting for the measured base to stop.'
            if max(self.base_twist) < STILL_SPEED:
                phase['still'] = phase.get('still') or _now()
                if _now() - phase['still'] > 0.5:
                    dock = phase.get('precision_dock')
                    if dock and (math.hypot(dock['x']-x, dock['y']-y) > self.dock_tolerance
                                 or abs(_wrap(dock['yaw']-yaw)) > getattr(self, 'dock_yaw_tolerance', YAW_TOLERANCE)):
                        phase.update(waypoint=len(phase['waypoints'])-1, rolling=False, at_point=False)
                        phase.pop('still', None)
                        phase['dock_recaptures'] = phase.get('dock_recaptures', 0) + 1
                        return
                    entry = dict(final_pose=[round(v, 4) for v in self.base_pose])
                    if phase.get('approach_tf'):
                        entry['approach_tf'] = phase['approach_tf']
                    if phase.get('laser_dock'):
                        entry['laser_alignment'] = phase['laser_alignment']
                        task['last_table_dock'] = dict(last, support=phase['laser_alignment']['support'],
                                                       stamp=phase['laser_alignment']['stamp'],
                                                       pose=phase['laser_alignment']['pose'])
                        entry['laser_error_m'] = round(math.hypot(self.base_pose[0]-x, self.base_pose[1]-y), 5)
                    if release is not None:
                        entry.update(release)
                    if dock:
                        entry['dock_recaptures'] = phase.get('dock_recaptures', 0)
                    if phase.get('carrying'):
                        entry['max_carry_drift_m'] = round(phase.get('max_drift', 0.0), 4)
                        if phase.get('encoder_motion'):
                            entry['encoder_motion'] = phase['encoder_motion']
                        if phase.get('pad_motion'):
                            entry['pad_motion'] = phase['pad_motion']
                    task['log'].append(dict(phase=phase['name'] + '_arrived', **entry))
                    return self._next_phase(task)
            else:
                phase['still'] = None
            return
        target = phase['waypoints'][phase['waypoint']]
        terrain = self._terrain_obstruction((x, y), (target['x'], target['y']))
        if terrain:
            return self._finish('failed', f'Direct drive blocked by {terrain}')
        dx, dy = target['x'] - x, target['y'] - y
        distance = math.hypot(dx, dy)
        self.message = (f'{phase_label} at waypoint {phase["waypoint"] + 1} of {len(phase["waypoints"])}. '
                        f'{distance:.2f} m remaining to this waypoint.')
        reverse = target.get('reverse', False)
        position_tolerance = self.dock_tolerance if 'yaw' in target else POSITION_TOLERANCE
        precision = ((phase.get('laser_dock') or self.mobile.get('holonomic_docking') is True) and 'yaw' in target
                     and phase['waypoint'] == len(phase['waypoints'])-1)
        if precision:
            phase['precision_dock'] = target
        # TIAGo has no lateral wheel authority. Keep the final scan
        # recheck but approach by steering and driving along the heading.
        if precision and not self.room_laser and (phase.get('precision_scan') or distance <= HOLONOMIC_DOCK_CAPTURE_M):
            from robot_lab_mujoco.arm_pick_place import segment_clearance

            boxes = task.get('drive_obstacles', self.drive_obstacles)
            clearance, obstacle = segment_clearance(boxes, (x, y), (target['x'], target['y']))
            if clearance < self.mobile['base_radius'] and not self._can_recover_dock(boxes, target, (x, y, yaw)):
                return self._finish('failed', f'Precision docking blocked by {obstacle}')
            yaw_error = _wrap(target['yaw'] - yaw)
            yaw_tolerance = getattr(self, 'dock_yaw_tolerance', YAW_TOLERANCE)
            if distance > position_tolerance or abs(yaw_error) > yaw_tolerance:
                source = 'Laser docking' if phase.get('laser_dock') else 'Docking'
                self.message = '%s for %s. Position error %.1f mm, heading error %.1f°.' % (
                    source, phase['name'].replace('_', ' '), 1000.0 * distance, math.degrees(yaw_error))
                speed_floor = self.mobile.get('dock_linear_speed_floor_mps', 0.)
                if phase.get('carrying') and task.get('transit') == 'nav2':
                    # The floor describes the chassis speed needed to move
                    # after handoff. Compensate for _drive_twist scaling
                    # before applying the cap and the loaded slew limiter.
                    speed_floor /= self.mobile.get('carry_drive_speed_scale', 1.)
                scale = (min(HOLONOMIC_DOCK_SPEED_MPS, max(speed_floor, .8 * distance)) / distance
                         if distance > position_tolerance else 0.)
                c, s = math.cos(yaw), math.sin(yaw)
                if speed_floor and abs(yaw_error) <= yaw_tolerance:
                    yaw_error = 0.0
                wz = max(-HOLONOMIC_DOCK_TURN_RPS, min(HOLONOMIC_DOCK_TURN_RPS, 1.5*yaw_error))
                return self._drive_twist(phase, scale*(c*dx+s*dy), wz, vy=scale*(-s*dx+c*dy))
        if distance > position_tolerance and not phase.get('at_point'):
            heading = math.atan2(dy, dx) + (math.pi if reverse else 0.0)
            error = _wrap(heading - yaw)
            # Passed it (overshoot along the travel direction): count as reached.
            along = (math.cos(yaw) * dx + math.sin(yaw) * dy) * (-1 if reverse else 1)
            if phase.get('rolling') and along < 0:
                phase['at_point'] = True
                return self._drive_twist(phase, 0.0, 0.0)
            if abs(error) > (0.5 if phase.get('rolling') else 0.1):
                phase['rolling'] = False
                return self._drive_twist(phase, 0.0, max(-TURN_SPEED, min(TURN_SPEED, 1.5 * error)))
            phase['rolling'] = True
            speed = min(DRIVE_SPEED, 0.6 * distance + 0.02)
            return self._drive_twist(phase, -speed if reverse else speed, max(-TURN_SPEED, min(TURN_SPEED, 1.5 * error)))
        phase['at_point'] = True
        if 'yaw' in target:
            error = _wrap(target['yaw'] - yaw)
            if abs(error) > (getattr(self, 'dock_yaw_tolerance', YAW_TOLERANCE)
                             if phase['waypoint'] == len(phase['waypoints']) - 1 else YAW_TOLERANCE):
                angular = max(-TURN_SPEED, min(TURN_SPEED, max(0.08, 1.5 * abs(error)) * math.copysign(1, error)))
                return self._drive_twist(phase, 0.0, angular)
        if retreat:
            task['log'].append(dict(phase=phase['name'] + '_laser_backoff',
                                    reverse_alignment=phase['reverse_alignment'],
                                    remaining_m=round(distance, 4)))
            phase.pop('laser_retreat')
        if phase.get('laser_dock'):
            phase['stop_scan_stamp'] = phase['laser_alignment']['stamp']
        phase['waypoint'] += 1
        phase['rolling'] = phase['at_point'] = False
        self._drive_twist(phase, 0.0, 0.0)

    def _can_recover_dock(self, boxes, target, measured=None):
        """Permit a short retreat after an overshoot using the oriented base outline."""
        from robot_lab_mujoco.arm_pick_place import segment_clearance, yaw_of
        from shapely.geometry import MultiPoint, Polygon

        outline = self.mobile.get('nav_base_footprint')
        x, y, yaw = measured or (self.base_pose[0], self.base_pose[1], self.base_pose[3])
        end = (target['x'], target['y'])
        if not outline or abs(_wrap(target['yaw'] - yaw)) > YAW_TOLERANCE:
            return False
        # The corrected dock must still satisfy the ordinary circular check.
        if segment_clearance(boxes, end, end)[0] < self.mobile['base_radius']:
            return False

        def corners(points, center, heading):
            c, s = math.cos(heading), math.sin(heading)
            return [(center[0] + c*px - s*py, center[1] + s*px + c*py) for px, py in points]

        # A convex hull encloses translation at the measured heading. Pad
        # for any corner motion within the permitted heading change.
        swept = MultiPoint(corners(outline, (x, y), yaw) + corners(outline, end, yaw)).convex_hull
        radius = max(math.hypot(*point) for point in outline)
        padding = self.mobile['nav_footprint_padding'] + 2 * radius * math.sin(YAW_TOLERANCE / 2)
        swept = swept.buffer(padding)
        for box in boxes:
            hx, hy = .5*box.size[0], .5*box.size[1]
            obstacle = Polygon(corners([(hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy)],
                                       box.position, yaw_of(box.quaternion)))
            if swept.intersects(obstacle):
                return False
        return True

    def _drive_twist(self, phase, linear, angular, *, vy=0.):
        """Apply a profile's loaded speed and slew limits to direct drive only."""
        if not phase.get('carrying'):
            return self._twist(linear, angular, vy=vy)
        if linear == angular == vy == 0.0:
            phase.pop('carry_drive_command', None)
            return self._twist(0.0, 0.0)
        scale = self.mobile.get('carry_drive_speed_scale', 1.0)
        ramp = self.mobile.get('carry_drive_ramp_seconds', 0.0)
        # Limit only the loaded turn during the post-Nav2 approach. Keep
        # translation, minimum docking speed and immediate Stop independent.
        if 'loaded_turn_cap' in phase:
            limit = phase['loaded_turn_cap'] / scale
            angular = max(-limit, min(limit, angular))
        if ramp == 0.:
            return self._twist(scale * linear, scale * angular, vy=scale * vy)
        # Renew commands on the steady timer but bound acceleration by
        # physics time. Paused physics must not build up a velocity jump.
        use_sim = phase.get('sim_ramp', False)
        now = self._drive_clock() if use_sim else _now()
        start = now if use_sim else now - PERIOD
        previous_time, previous = phase.get('carry_drive_command', (start, (0., 0., 0.)))
        if now < previous_time:
            phase.pop('carry_drive_command', None)
            return self._twist(0., 0.)
        fraction = min(PERIOD, now - previous_time) / ramp
        dx, dy, dw = (target * scale - current for target, current in zip((linear, vy, angular), previous))
        # Limit the vector change so a diagonal move has the same acceleration.
        change = max(math.hypot(dx, dy) / DRIVE_SPEED, abs(dw) / TURN_SPEED)
        step = min(1., scale * fraction / change) if change else 1.
        command = (previous[0] + step * dx, previous[1] + step * dy, previous[2] + step * dw)
        phase['carry_drive_command'] = (now, command)
        self._twist(command[0], command[2], vy=command[1])

    def _crossing_goal(self, entry, target):
        """Keep Nav2 on the loaded centreline instead of replanning to the base centre."""
        if (entry.get('passage') != 'entry' or target.get('passage') != 'exit'
                or abs(entry['x'] - target['x']) > 1e-6
                or abs(entry['yaw'] - target['yaw']) > 1e-6
                or (target['y'] - entry['y']) * math.sin(target['yaw']) <= 0.):
            raise ValueError('Missing aligned doorway entry')
        goal = self.follow_action.Goal()
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        goal.path.header.frame_id = 'map'
        goal.path.header.stamp = self.get_clock().now().to_msg()
        count = max(1, math.ceil(abs(target['y'] - entry['y']) / .025))
        for y in np.linspace(entry['y'], target['y'], count + 1):
            pose = PoseStamped()
            pose.header = goal.path.header
            pose.pose.position.x = float(target['x'])
            pose.pose.position.y = float(y)
            pose.pose.orientation.z = math.sin(target['yaw'] / 2.)
            pose.pose.orientation.w = math.cos(target['yaw'] / 2.)
            goal.path.poses.append(pose)
        return goal

    def _nav2_leg(self, task, phase, target):
        """Send one NavigateToPose goal and wait for its result; Nav2 owns /cmd_vel meanwhile."""
        if phase.get('carrying'):
            if self.carried_footprint is None:
                return self._finish('failed', 'Loaded transit requires a retained payload footprint')
            if not self.footprint_receipts.ready(self._sim_seconds()):
                if phase.get('nav_goal') is not None:
                    return self._finish('failed', 'Loaded footprint acknowledgement was lost during Nav2 transit')
                if _now()-phase.setdefault('footprint_wait_at', _now()) > NAV2_FOOTPRINT_TIMEOUT:
                    return self._finish('failed', 'Both costmaps must confirm the loaded footprint before Nav2 transit')
                self.message = 'Waiting for local and global costmap acknowledgement of the loaded footprint.'
                self._twist(0.0, 0.0)
                return self._set_footprint(self.carried_footprint, task['object'])
        envelope = task.get('plan', {}).get('payload_envelope') if phase.get('carrying') else None
        if envelope:
            shape = self.footprint_receipts.requested
            if (self.footprint_receipts.payload != task['object'] or shape is None
                    or not covers_payload(shape, envelope['center_base_m'][:2], envelope['radius_m'])):
                return self._finish('failed', 'Loaded costmap footprint does not cover the camera estimate')
        if phase.get('nav_goal') is None:
            if not self.nav_client.server_is_ready():
                return self._finish('failed', 'Nav2 navigate_to_pose server lost')
            if not phase.get('carrying'):
                self._set_footprint(None)
            if phase.get('carrying') and target.get('passage') == 'exit':
                client = self.follow_client
                if not client.server_is_ready() or phase['waypoint'] < 1:
                    return self._finish('failed', 'Loaded doorway requires an active Nav2 path controller')
                try:
                    goal = self._crossing_goal(phase['waypoints'][phase['waypoint'] - 1], target)
                except ValueError as exc:
                    return self._finish('failed', str(exc))
                obstruction = self._path_obstruction(goal.path)
                if obstruction:
                    return self._finish('failed', 'Doorway path crosses ' + obstruction)
            else:
                client = self.nav_client
                goal = self.nav_action.Goal()
                if phase.get('carrying') and (target.get('passage') or
                                              (getattr(self, 'mobile', None) or {}).get('loaded_wait_and_replan')):
                    from ament_index_python.packages import get_package_share_directory
                    tree = (Path(get_package_share_directory('robot_lab_navigation')) /
                            'behavior_tree' / 'loaded_navigation_wait_and_replan.xml')
                    if not tree.is_file():
                        return self._finish('failed', 'Loaded Nav2 behavior tree is missing. Rebuild robot_lab_navigation.')
                    goal.behavior_tree = str(tree)
                    task['plan']['loaded_behavior_tree'] = tree.name
                goal.pose.header.frame_id = 'map'
                goal.pose.header.stamp = self.get_clock().now().to_msg()
                goal.pose.pose.position.x, goal.pose.pose.position.y = float(target['x']), float(target['y'])
                goal.pose.pose.orientation.z = math.sin(target['yaw'] / 2.0)
                goal.pose.pose.orientation.w = math.cos(target['yaw'] / 2.0)
            self.nav_plan = None
            phase['nav_goal'] = dict(sent=_now(), future=client.send_goal_async(goal), result=None,
                                     action='NavigateToPose' if client is self.nav_client else 'FollowPath')
            if phase.get('carrying'):
                leg = target.get('passage')
                ready = dict(phase=('passage_' + leg if leg else phase['name']) + '_footprint_ready',
                             consumers=sorted(self.footprint_receipts.received), sim_s=self._sim_seconds())
                if envelope or leg:
                    ready.update(payload=self.footprint_receipts.payload,
                                 requested_xy_m=self.footprint_receipts.requested.tolist(),
                                 padding_m=self.footprint_receipts.padding,
                                 generation_s=self.footprint_receipts.generation,
                                 observed=dict(self.footprint_receipts.observed))
                task['log'].append(ready)
            self.message = 'Nav2 transit to the %s standoff' % ('place' if phase.get('carrying') else 'pick')
            return
        nav = phase['nav_goal']
        plan, self.nav_plan = getattr(self, 'nav_plan', None), None
        reason = self._path_obstruction(plan) if plan and getattr(self, 'drive_terrain', ()) else None
        if reason:
            return self._finish('failed', '%s: the Nav2 path crosses %s' % (phase['name'], reason))
        now = _now()
        located = self.amcl_pose is not None and now-self.amcl_at < 2.0
        near_standoff = located and math.hypot(self.amcl_pose[0]-target['x'], self.amcl_pose[1]-target['y']) < NAV2_HANDOFF
        if near_standoff and not target.get('passage') and nav.get('handle') and not nav['result'].done():
            nav.setdefault('handoff_requested', now)
        handed_over = 'handoff_requested' in nav
        status = self._nav_status(nav, cancel=handed_over)
        # Leave Nav2 in sole control until the exact action has terminated.
        if status is None:
            if handed_over:
                self.message = 'Near the table. Waiting for Nav2 to release control before docking.'
            if handed_over and now-nav['handoff_requested'] > NAV2_HANDOFF_TIMEOUT:
                self._finish('failed', 'Nav2 did not acknowledge the docking handoff')
            return
        accepted = status == GoalStatus.STATUS_SUCCEEDED or (handed_over and status == GoalStatus.STATUS_CANCELED)
        if accepted:
            self._twist(0.0, 0.0)
            if max(self.base_twist) >= STILL_SPEED:
                self.message = 'Nav2 released control. Waiting for the base to stop before docking.'
                if now-nav.setdefault('settle_started', now) > NAV2_HANDOFF_TIMEOUT:
                    self._finish('failed', 'Base did not settle after Nav2 released the action')
                return
        x, y, _z, yaw = self.base_pose
        label = 'passage_' + target['passage'] if target.get('passage') else phase['name']
        entry = dict(phase=label + '_nav2', status=status, handed_over=handed_over,
                     action=nav.get('action', 'NavigateToPose'),
                     seconds=round(_now() - nav['sent'], 2),
                     goal=[round(target['x'], 3), round(target['y'], 3), round(target['yaw'], 3)],
                     truth=[round(x, 4), round(y, 4), round(yaw, 4)],
                     goal_error_m=round(math.hypot(target['x'] - x, target['y'] - y), 4),
                     goal_yaw_error_rad=round(_wrap(target['yaw'] - yaw), 4))
        if self.amcl_pose is not None:
            entry['localization_error_m'] = round(math.hypot(self.amcl_pose[0] - x, self.amcl_pose[1] - y), 4)
            entry['localization_yaw_error_rad'] = round(_wrap(self.amcl_pose[2] - yaw), 4)
            entry['localization_age_s'] = round(_now() - self.amcl_at, 2)
            aligned = self._localization_at_sample()
            if aligned is not None:
                entry['localization_at_sample'] = aligned
        task['log'].append(entry)
        if not accepted:
            reason = 'Nav2 rejected the goal' if status == 'rejected' else 'Nav2 ended with status %d' % status
            return self._finish('failed', '%s: %s' % (phase['name'], reason))
        phase['nav_goal'] = None
        phase['waypoint'] += 1
        phase['rolling'] = phase['at_point'] = False

    @staticmethod
    def _nav_status(nav, cancel=False):
        if nav['result'] is None:
            if not nav['future'].done():
                return None
            handle = nav['future'].result()
            if not handle.accepted:
                return 'rejected'
            nav['handle'], nav['result'] = handle, handle.get_result_async()
        if nav['result'].done():
            return nav['result'].result().status
        if cancel and not nav.get('cancel_requested'):
            nav['handle'].cancel_goal_async()
            nav['cancel_requested'] = True
        return None

    def _carry_outline(self, task):
        """Use the stopped camera and joint observations for two-table fetches."""
        if 'survey' not in task:
            return self._observed_outline(task)
        from shapely.geometry import MultiPoint

        scene, name = task['scene'], task['object']
        if not task.get('camera_close_tcp') or not task['plan'].get('pickup_scans'):
            raise ValueError('Missing measured close pose or pickup scan')
        position, rotation = scene.tcp()
        lifted = (position.tolist(), rotation.tolist())
        perceived = task['perceived']
        envelope = payload_envelope(perceived['position'], perceived['position_std_bound_m'],
                                    task['camera_close_tcp'], lifted, scene.base, self.object_sizes[name])
        # Only the camera and measured kinematics set the centre. Independent
        # simulator feedback can stop a run, never reposition the outline.
        measured = self._in_base(self.truth[name][:3])
        error = math.dist(measured[:2], envelope['center_base_m'][:2])
        envelope.update(close_tcp=task['camera_close_tcp'], lift_tcp=lifted, pickup_base=list(scene.base),
                        size_m=list(self.object_sizes[name]), check_base_m=measured.tolist(),
                        check_error_m=error, requested_lift_m=task['lift'])
        task['plan']['payload_envelope'] = envelope
        task['plan']['pose_sources']['footprint'] = 'RGB-D pickup, close and lift encoders, table laser'
        if not math.isfinite(error) or error > envelope['margin_m']:
            raise ValueError('Camera and encoder load estimate disagrees with the simulator')
        if envelope['rise_m'] <= .8 * task['lift']:
            raise ValueError('Encoder lift is short of the required height')
        if max(math.hypot(*p) for p in envelope['bounds_xy_m']) > self.mobile['carry_radius']:
            raise ValueError('Estimated load extends past the planned carry clearance')
        robot = MultiPoint(scene.robot_collision_points()).convex_hull.buffer(CARRY_DRIFT, 2)
        return list(robot.union(MultiPoint(envelope['bounds_xy_m'])).convex_hull.exterior.coords)[:-1]

    def _observed_outline(self, task):
        """Project source robot collision bounds and measured payload pose into base XY."""
        from scipy.spatial.transform import Rotation
        from shapely.geometry import MultiPoint
        from robot_lab_utils.native_footprint import CORNERS

        # _tcp above has already loaded measured positions into the private
        # source scene. Neither the live robot nor any object is changed here.
        robot = task['scene'].robot_collision_points()
        name = task['object']
        pose = np.asarray(self.truth[name][:7], dtype=float)
        rotation = Rotation.from_quat(pose[[4, 5, 6, 3]]).as_matrix()
        world = (CORNERS * (np.asarray(self.object_sizes[name], dtype=float) / 2.)) @ rotation.T + pose[:3]
        payload = np.array([self._in_base(point)[:2] for point in world])
        points = np.vstack((robot, payload))
        if not np.all(np.isfinite(points)):
            raise ValueError('Expected finite measured robot and payload bounds')
        hull = MultiPoint(points).convex_hull.buffer(CARRY_DRIFT, 2)
        return list(hull.exterior.coords)[:-1]

    def _set_footprint(self, extra, payload=None):
        """Publish the hull of the configured base and any measured payload bounds."""
        base = self.mobile.get('nav_base_footprint')
        if base is None:
            base = [(NAV_BASE_RADIUS * math.cos(a), NAV_BASE_RADIUS * math.sin(a))
                    for a in np.linspace(0.0, 2 * math.pi, 16, endpoint=False)]
        points = [tuple(point) for point in base] + list(extra or [])
        points = sorted(set(points))

        def turn(o, a, b):
            return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
        hull = []
        for sequence in (points, points[::-1]):     # monotone chain: lower, then upper hull
            chain = []
            for point in sequence:
                while len(chain) >= 2 and turn(chain[-2], chain[-1], point) <= 0:
                    chain.pop()
                chain.append(point)
            hull += chain[:-1]
        polygon = Polygon(points=[Point32(x=float(x), y=float(y), z=0.0) for x, y in hull])
        self.footprint_receipts.expect([(point.x, point.y) for point in polygon.points], self._sim_seconds(), payload)
        for publisher in self.footprint_pubs:
            publisher.publish(polygon)

    def _trace(self, task):
        """One stability sample with base pose, object truth and measured joints."""
        task['traced'] = _now()
        measured = self.measured()
        sample = dict(t=round(_now() - task['started'], 2), stage=task.get('stage'),
                      object=[round(v, 4) for v in self.truth.get(task['object'], [])[:7]],
                      fingers=[round(measured[n], 4) for n in self.spec.finger_joints if n in measured],
                      finger_references=[round(c['reference'], 4) for c in self.state.get('channels', [])
                                         if c['name'] in self.spec.finger_joints and c.get('reference') is not None])
        if self.spec.pad_geoms:
            sample['pad_normal_force_n'] = self._pad_check(task['object'])['pad_normal_force_n']
            contacts = self.state.get('grip_contacts', {})
            if 'sim_time_s' in contacts:
                sample['pad_sim_time_s'] = contacts['sim_time_s']
            if task['object'] in contacts.get('pad_center_m', {}):
                sample['pad_center_m'] = contacts['pad_center_m'][task['object']]
                sample['pad_center_stamp_s'] = contacts.get('pad_center_stamp_s', contacts.get('sim_time_s'))
            non_pad = contacts.get('non_pad_jaw_normal_force_n', {}).get(task['object'])
            if non_pad is not None:
                sample['non_pad_jaw_normal_force_n'] = non_pad
            sample['arm_joints'] = {n: round(measured[n], 5) for n in self.spec.arm_joints if n in measured}
        truth = self._tcp_truth()
        if truth is not None:
            sample['tcp_truth'] = [round(float(v), 4) for v in truth]
            sample['finger_links'] = {name: [round(v, 4) for v in pose[:3]] for name, pose in self.link_poses.items()
                                      if name != self.spec.tool_body}
            if task.get('scene') is not None and task['phases'][task['phase_index']]['kind'] == 'arm':
                estimate, _ = self._tcp(task)
                sample['tcp_estimate'] = [round(float(v), 4) for v in estimate]
        if self.mobile and self.base_pose is not None:
            sample['base'] = [round(v, 4) for v in self.base_pose]
            if task['object'] in self.truth:
                sample['object_in_base'] = [round(float(v), 4) for v in self._in_tilted_base(self.truth[task['object']][:3])]
            sample['base_tilt_deg'] = round(math.degrees(math.acos(min(1., getattr(self, 'base_up', (0., 0., 1.))[2]))), 2)
        task.setdefault('trace', []).append(sample)

    def _twist(self, linear, angular, *, vy=0.):
        message = Twist()
        message.linear.x, message.linear.y = float(linear), float(vy)
        message.angular.z = float(angular)
        self.cmd_pub.publish(message)

    def _settle_clock(self):
        # The clock of the ticks and the stage deadline: in wall time a slow
        # simulator (Gazebo at 0.4 of real time) fits fewer ticks into the still window.
        if self.steady_command_timer or self.task.get('stage_started_sim', 0.) > 0.:
            return self._sim_seconds(), self.task['stage_started_sim']
        return _now(), self.task['stage_started']

    def _settled(self, stage):
        measured = self.measured()
        final = stage['targets'][-1]
        if any(abs(measured[n] - final[n]) > SETTLE_TOLERANCE for n in final):
            stage.pop('pad_settle', None)
            if not (self.spec.pad_geoms and stage['name'] in OPEN_JAW_APPROACH_STAGES and self._arm_stopped(final)):
                return False
        if self.spec.pad_geoms and stage['name'] in ('close', 'lift', 'over_support', 'lower'):
            return self._pads_settled(stage)
        if stage['name'] == 'align_grasp' or (self.spec.pad_geoms and stage['name'] in OPEN_JAW_APPROACH_STAGES):
            # Six calibrated open joints can settle slightly short of the
            # endpoint, and their jitter keeps them from reading still (Isaac
            # F100 down_to_grasp, 2026-11-22). Closure still uses its measured
            # bilateral-load gate.
            return not self.state.get('coupling_inhibited') and all(
                abs(measured[name] - goal) <= GRASP_ALIGN_OPEN_TOLERANCE_RAD
                for name, goal in stage['finger_goal'].items())
        # Fingers settle on target, or once stopped (held by the object) after
        # they had time to start moving. Stopped is judged from positions:
        # Bullet's reported finger velocities jitter while squeezing.
        on_target = all(abs(measured[n] - stage['finger_goal'][n]) < 0.002 for n in self.spec.finger_joints)
        history = self.task.setdefault('finger_history', [])
        now, started = self._settle_clock()
        history.append((now, [measured[n] for n in self.spec.finger_joints]))
        while history and history[0][0] < now - FINGER_STILL_WINDOW:
            history.pop(0)
        spans = [max(v[k] for _t, v in history) - min(v[k] for _t, v in history) for k in range(len(self.spec.finger_joints))]
        still = self._finger_still_span()
        stopped = len(history) >= 3 and max(spans) < still
        # Fingers that never left their open position have not closed on anything
        # (Gazebo, 2026-12-24: 1.2 s of closing commands before the first motion).
        opened = stage.setdefault('fingers_at_start', history[-1][1])
        moved = stage['name'] != 'close' or any(
            abs(value - start) > still for value, start in zip(history[-1][1], opened))
        return on_target or (stopped and moved and now - started > 1.0)

    def _finger_still_span(self):
        """FINGER_STILL_SPAN is a finger travel in metres. On a linkage it becomes
        the shaft angle that changes the pad gap by as much at the steepest part
        of the measured curve (Robotiq 2F-85: 4.4 mrad)."""
        if not self.spec.pad_reach:
            return FINGER_STILL_SPAN
        curve = self.spec.aperture
        return FINGER_STILL_SPAN / max(abs((b[1] - a[1]) / (b[0] - a[0])) for a, b in zip(curve, curve[1:]))

    def _arm_stopped(self, final):
        """The arm has held still within GRASP_ALIGN_STOPPED_TOLERANCE of its align
        target for FINGER_STILL_WINDOW, in the open-jaw approach stages. The lateral
        alignment can rest against the payload, and Isaac's F100 joint 4 settles
        at the 0.01 rad edge in down_to_grasp (2026-11-22); the live alignment
        measures the tool afterwards and closure needs bilateral pad load."""
        measured = self.measured()
        if any(abs(measured[n] - final[n]) > GRASP_ALIGN_STOPPED_TOLERANCE for n in final):
            self.task.pop('align_arm_history', None)
            return False
        history = self.task.setdefault('align_arm_history', [])
        now, started = self._settle_clock()
        history.append((now, [measured[n] for n in final]))
        while history and history[0][0] < now - FINGER_STILL_WINDOW:
            history.pop(0)
        spans = [max(v[k] for _t, v in history) - min(v[k] for _t, v in history) for k in range(len(final))]
        return len(history) >= 3 and max(spans) < FINGER_STILL_SPAN and now - started > 1.0

    def _pads_settled(self, stage):
        """Require measured bilateral load on a stable, named payload."""
        name = self.task['object']
        pose = self.truth.get(name)
        stamp = self.state.get('grip_contacts', {}).get('sim_time_s')
        samples = stage.setdefault('pad_settle', [])
        # A weak one-sided pinch can slip during lift. Require both jaws
        # to reach the profile's preload for the whole settling window.
        reading = self._pad_check(name)
        preload = (self.close_preloads or {}).get(name, self.min_close_pad_force)
        if (pose is None or _now()-self.truth_at > PAD_SETTLE_MAX_GAP or self.state.get('coupling_inhibited')
                or not isinstance(stamp, (int, float)) or not math.isfinite(stamp)
                or not reading['passed'] or (stage.get('name') == 'close'
                    and min(reading['pad_normal_force_n'].values()) < preload)):
            samples.clear()
            return False
        if not samples or stamp != samples[-1][0]:
            if samples and not 0. < stamp-samples[-1][0] <= PAD_SETTLE_MAX_GAP:
                samples.clear()
            samples.append((stamp, np.asarray(pose[:3], dtype=float)))
            del samples[:-PAD_SETTLE_SAMPLES]
        return len(samples) == PAD_SETTLE_SAMPLES and all(
            np.linalg.norm(position-samples[0][1]) <= PAD_SETTLE_DRIFT for _stamp, position in samples)

    def _pad_check(self, name):
        reading = self.state.get('grip_contacts', {}).get('normal_force_n', {}).get(name, {})
        forces = {side: float(reading.get(side, 0.)) for side in ('left', 'right')}
        passed = all(math.isfinite(load) and load >= self.min_pad_force for load in forces.values())
        return dict(passed=passed, pad_normal_force_n=forces,
                    reason='' if passed else 'both pads did not press the selected object')

    def _carry_pads(self, name):
        """Only show a zero load when the plant actually reported zero."""
        contacts = self.state.get('grip_contacts') or {}
        forces = contacts.get('normal_force_n', {}).get(name, {})
        if not all(type(forces.get(side)) in (int, float) and math.isfinite(forces[side]) and forces[side] >= 0.
                   for side in ('left', 'right')):
            return None
        reading = self._pad_check(name)
        return dict(normal_force_n=reading['pad_normal_force_n'], bilateral=reading['passed'])

    def _track_pad_motion(self, motion, name):
        """Track contact redistribution in each moving pad's frame, without object truth."""
        contacts = self.state.get('grip_contacts') or {}
        stamp = contacts.get('pad_center_stamp_s', contacts.get('sim_time_s'))
        points = contacts.get('pad_center_m', {}).get(name, {})
        if type(stamp) not in (int, float) or not math.isfinite(stamp) or stamp < 0:
            return
        for side in ('left', 'right'):
            point = points.get(side)
            if (not isinstance(point, list) or len(point) != 3 or
                    not all(type(v) in (float, int) and math.isfinite(v) for v in point)):
                return
        record = motion.get('pad_motion')
        if not record or stamp < record['last_stamp_s']:
            motion['pad_motion'] = dict(first_stamp_s=stamp, last_stamp_s=stamp, samples=1,
                                        reference_m=points, peak_shift_m=dict(left=0., right=0.))
            return
        if stamp == record['last_stamp_s']:
            return
        record['samples'] += 1
        record['last_stamp_s'] = stamp
        for side in ('left', 'right'):
            distance = math.dist(points[side], record['reference_m'][side])
            record['peak_shift_m'][side] = max(distance, record['peak_shift_m'][side])

    def _pads_lost(self, motion, name):
        reading = self._pad_check(name)
        if reading['passed']:
            motion.pop('pads_lost_at', None)
            motion.pop('pad_pause_stamp', None)
            if motion.get('carrying'):
                self._track_pad_motion(motion, name)
            return False
        now = _now()
        wall_loss = now - motion.setdefault('pads_lost_at', now)
        if motion.get('name') == 'lift' and name in (self.object_closure or {}):
            # Harmonic can take 0.6 wall seconds for just 60 ms of contact
            # time. Only while the lift is held and one pad still carries
            # force, let the contact sensor report again. Never wait beyond
            # the hard wall deadline, even if the simulator clock stalls.
            forces = reading.get('pad_normal_force_n', {})
            stamp = (self.state.get('grip_contacts') or {}).get('sim_time_s')
            if (isinstance(stamp, (int, float)) and math.isfinite(stamp)
                    and any(math.isfinite(v) and v >= self.min_pad_force for v in forces.values())):
                elapsed = stamp - motion.setdefault('pad_pause_stamp', stamp)
                if 0. <= elapsed < .15 and wall_loss < 1.5:
                    return False
        return wall_loss >= PAD_LOSS_TIMEOUT

    def _check(self, task, stage):
        """Truth checks after a stage; None while a timed observation is still running."""
        name = task['object']
        if _now() - self.truth_at > STATE_STALE:
            return dict(passed=False, reason='object truth stale')
        pose = np.asarray(self.truth[name][:3])
        if stage == 'above_object' and task.get('pose_source') == 'rgbd' and self.mobile:
            # A disturbed target invalidates the stationary camera fit. Use
            # simulator feedback only to reject it, never to retarget the grasp.
            shift = math.dist(task['object_start'], pose)
            reason = '' if shift < LOOK_SPREAD else (
                'Object moved %.1f mm during approach (limit %.1f mm). Descent canceled.'
                % (shift * 1000, LOOK_SPREAD * 1000))
            return dict(passed=shift < LOOK_SPREAD, pregrasp_shift_m=round(shift, 5), reason=reason)
        if stage == 'retract_grasp':
            samples = task.setdefault('reapproach_observations', [])
            if (_now() - self.truth_at > PAD_SETTLE_MAX_GAP
                    or (self.mobile and max(self.base_twist) >= STILL_SPEED)):
                samples.clear()
                return None
            # Keep the wall-clock freshness check above. The interval
            # between physical observations follows the simulator clock.
            stamp = self.truth_sim_time if self.steady_command_timer else self.truth_at
            if not samples or stamp != samples[-1][0]:
                if samples and not 0. < stamp - samples[-1][0] <= PAD_SETTLE_MAX_GAP:
                    samples.clear()
                samples.append((stamp, pose))
                del samples[:-PAD_SETTLE_SAMPLES]
            if len(samples) < PAD_SETTLE_SAMPLES or any(
                    np.linalg.norm(sample-samples[0][1]) > PAD_SETTLE_DRIFT for _, sample in samples):
                return None
            support = self._table_under(name)
            passed = (support is not None and support.name == task['reapproach_support']
                      and math.dist(task['object_start'], pose) <= REAPPROACH_MAX_SHIFT_M)
            return dict(passed=passed, samples=len(samples),
                        reason='' if passed else 'object moved outside the retry bounds or left its original support')
        if stage == 'close':
            measured = self.measured()
            gaps = [measured[n] for n in self.spec.finger_joints]
            if self.spec.pad_geoms:
                return dict(finger_positions=gaps, **self._pad_check(name))
            width = task['plan']['grasp_width_m']
            # Each finger stopped against the object, not at its closed limit.
            gripping = all(g > 0.25 * width / 2 for g in gaps)
            if self.spec.aperture:
                # A width-targeted close stops at its target only when nothing is held.
                target = self.spec.closing_targets(width)
                opening = 1. if self.spec.aperture[-1][0] > self.spec.aperture[0][0] else -1.
                # On a linkage only the motor's shaft tells: its unloaded links
                # reach their own targets while the pads hold the object.
                fingers = self.finger_masters if self.spec.pad_reach else self.spec.finger_joints
                gripping = all((measured[n] - target[n]) * opening > .003 for n in fingers)
            return dict(passed=gripping, finger_positions=[round(g, 4) for g in gaps],
                        reason='fingers closed past the object' if not gripping else '')
        if stage in ('lift', 'stow_for_carry'):
            if 'wait_until' not in task:
                task['wait_until'] = _now() + 1.0       # hold one second unsupported
                if stage == 'lift':                     # the stowed object keeps the lift's offset
                    position, rotation = self._tcp(task)
                    task['held_offset'] = (rotation.T @ (pose - position)).tolist()
                return None
            if _now() < task['wait_until']:
                return None
            force_check = self._pad_check(name) if self.spec.pad_geoms else {}
            if force_check and not force_check['passed']:
                return force_check
            position, rotation = self._tcp(task)
            offset = rotation.T @ (pose - position)
            drift = float(np.linalg.norm(offset - np.asarray(task['held_offset'])))
            rise = float(pose[2] - task['object_start'][2])
            lift = task['lift']
            passed = rise > 0.8 * lift and drift < 0.01
            if stage == 'stow_for_carry':
                passed, rise = drift < 0.01, None
            reason = ''
            if not passed:
                if rise is not None and rise <= 0.8 * lift:
                    reason = 'object rose %.1f mm, needs more than %.1f mm' % (1000 * rise, 800 * lift)
                else:
                    reason = 'object moved %.1f mm relative to the tool, limit is under 10 mm' % (1000 * drift)
            return dict(passed=passed, rise_m=rise if rise is None else round(rise, 4), hold_drift_m=round(drift, 4),
                        reason=reason,
                        **({'pad_normal_force_n': force_check['pad_normal_force_n']} if force_check else {}))
        if stage == 'retreat':
            if 'wait_until' not in task:
                task['wait_until'] = _now() + 1.0
                task['rest_sample'] = pose.tolist()
                task['rest_orientation'] = self.truth[name][3:]
                return None
            if _now() < task['wait_until']:
                return None
            support = self.supports[task['support']]
            original = task['obj']
            actual = original.at_pose(pose, self.truth[name][3:])
            half = actual.half_extent((0., 0., -1.))
            speed = float(np.linalg.norm(pose - np.asarray(task['rest_sample'])))
            on_top = abs(pose[2] - (support.top + half)) < 0.01
            inside = support.supports(actual, tolerance=.001)
            aligned = True
            rotation_settled = True
            orientation_receipt = {}
            if actual.shape == 'cylinder':
                placed = actual.at_pose(pose, task['plan']['place_orientation'])
                aligned = abs(float(placed.rotation()[:, 2] @ actual.rotation()[:, 2])) >= math.cos(math.radians(10.))
            elif actual.shape in ('box', 'compound'):
                placed = actual.at_pose(pose, task['plan']['place_orientation'])
                # The tested action places the whole part on the support.
                # The cylindrical pinch provides no commanded heading.
                aligned = float(placed.rotation()[:, 2] @ actual.rotation()[:, 2]) >= math.cos(math.radians(10.))
                dot = abs(float(np.dot(task['rest_orientation'], actual.quaternion)))
                rotation_change = 2. * math.acos(min(1., dot))
                rotation_settled = rotation_change <= math.radians(3.)
                orientation_receipt['rotation_moved_last_s_rad'] = round(rotation_change, 4)
            passed = bool(on_top and inside and aligned and rotation_settled and speed < 0.005)
            return dict(passed=passed, final_pose=[round(v, 4) for v in pose],
                        final_orientation=[round(v, 4) for v in actual.quaternion], height_error_m=round(pose[2] - support.top - half, 4),
                        inside_support=inside, orientation_aligned=aligned, moved_last_s_m=round(speed, 4),
                        reason='' if passed else 'object not resting on %s' % support.name,
                        **orientation_receipt)
        if stage == 'return_home':
            released = next(s for s in reversed(task['log']) if s.get('stage') == 'retreat')
            shift = math.dist(released['final_pose'], pose)
            passed = shift < 0.005
            return dict(passed=passed, object_shift_m=round(shift, 4),
                        reason='' if passed else 'the arm moved the placed object %.1f mm' % (1000 * shift))
        return dict(passed=True)

    def _interrupted_carry(self, phase, name):
        """Keep failed custody measurements separate from arrival evidence."""
        age = _now() - self.state_at
        fresh = 0. <= age <= STATE_STALE
        return dict(max_carry_drift_m=phase.get('max_drift'), pad_motion=phase.get('pad_motion'),
                    encoder_motion=phase.get('encoder_motion'),
                    final_pad_load=self._carry_pads(name) if fresh else None,
                    contact_stamp_s=(self.state.get('grip_contacts') or {}).get('sim_time_s') if fresh else None,
                    state_age_s=age if math.isfinite(age) else None)

    def _finish(self, outcome, message):
        task, self.task = self.task, None
        if getattr(self, 'rgbd_enabled', False):
            self._camera_stream(None)
        if self.mobile:
            phase = task['phases'][min(task['phase_index'], len(task['phases']) - 1)] if task else {}
            nav = phase.get('nav_goal')
            if nav is not None:
                self.stopping_nav = nav
            if task and task.get('transit') == 'nav2' and self.carried_footprint is None:
                self._set_footprint(None)
            if task and self.carried_footprint is not None:
                message += '. Loaded footprint retained. Restart the simulation before another fetch.'
            self._twist(0.0, 0.0)
        if outcome != 'succeeded' and self.stop_client.service_is_ready():
            self.stop_client.call_async(Trigger.Request())
        self.message = message
        if task is None:
            return
        result = dict(schema='robot_lab.pick_place_result.v1', outcome=outcome, passed=outcome == 'succeeded',
                      object_pose_reference=('compound_model_origin' if task['object'] in self.compound_payloads
                                             else 'source_collision_center'),
                      message=message, request=task['request'], object=task['object'], support=task['support'],
                      object_start=task['object_start'], plan=task['plan'], stages=task['log'],
                      mobile=bool(self.mobile), interlock=task.get('interlock') if self.mobile else None,
                      transit=task.get('transit'), pose_source=task.get('pose_source', 'truth'),
                      perceived=task.get('perceived'),
                      trace=task.get('trace', []),
                      phase=task['phases'][min(task['phase_index'], len(task['phases']) - 1)]['name'],
                      seconds=round(_now() - task['started'], 2), plant_id=self.state.get('plant_id'),
                      model_sha256=self.state.get('model_sha256'), finished=time.strftime('%Y-%m-%dT%H:%M:%S'))
        if self.mobile and outcome != 'succeeded' and phase.get('carrying'):
            result['interrupted_carry'] = self._interrupted_carry(phase, task['object'])
        path = self.receipts / ('%s_%s.json' % (time.strftime('%Y%m%dT%H%M%S'), task['object']))
        path.write_text(json.dumps(result, indent=1, default=_plain) + '\n')
        result['receipt'] = str(path)
        self.last_result = result
        self.get_logger().info('pick and place %s: %s (%s)' % (outcome, message, path))


def main():
    from rclpy.signals import SignalHandlerOptions

    # A launch shutdown used to invalidate the DDS context inside
    # take_message(). Request exit first, then tear down between callbacks.
    stopping = False

    def request_exit(_signum, _frame):
        nonlocal stopping
        stopping = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, request_exit)
    signal.signal(signal.SIGTERM, request_exit)
    node = PickPlace()
    executor = rclpy.get_global_executor()
    executor.add_node(node)
    try:
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=.1)
        if node.task is not None and rclpy.ok():
            node._finish('stopped', 'Launch stopped during execution')
        if node.stopping_nav and rclpy.ok():
            node._nav_status(node.stopping_nav, cancel=True)
    finally:
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
