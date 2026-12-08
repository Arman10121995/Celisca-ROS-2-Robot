#!/usr/bin/env python3
"""Actual shared-world instance/group command ownership and Nav2 dispatch.

Wheel feedback/AMCL provide estimates; Gazebo truth is reported separately.
Stop/loss closes the motor-command gate immediately and cancels owned Nav2
actions asynchronously. Late goal acknowledgements cannot reopen that gate.
"""
from __future__ import annotations

import copy
from collections import deque
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import time
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import Odometry, Path as NavPath
from lifecycle_msgs.srv import GetState
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.srv import SetEntityPose
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformException, TransformListener

from robot_lab_utils.fleet_lift_recovery import recovery_passengers
from robot_lab_utils.fleet_cargo import DECK_FRAME, retention
from robot_lab_utils.fleet_building_graph import approach_boarding_heading, cabin_exit_heading, lift_graph_poses
from robot_lab_utils.fleet_landing_gate import DEFAULT_CAR_AREA, landing_wait
from robot_lab_utils.fleet_motion import (Neighbor, angle, scan_guard, separation_guard, swarm_velocities,
                                          turn_away_from_nearest)
from robot_lab_utils.fleet_session import finite, ID_PATTERN, MEMBER_MODELS, SpawnGrid
from robot_lab_utils.fleet_missions import MissionHistory, coverage_plan, enqueue, mission, settled, traffic_yield_goal
from robot_lab_utils.fleet_zones import PLAN_FRESH_S, ZoneArbiter, declared_zones, narrow_passages
from robot_lab_utils.swarm_behaviours import BEHAVIOURS, LocalBehaviour
from robot_lab_utils.swarm_coverage import SensedCoverage, reachable_from, redistribute

LIFT_TURN_FIELDS = ('cabin_turn_floor', 'approach_turn_floor')


class FloorUnavailable(ValueError):
    """The member has no matching observed floor and acknowledged map."""


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def pose_frame(position, rotation):
    return (position.x, position.y, position.z), (rotation.w, rotation.x, rotation.y, rotation.z)


def stamp_seconds(header):
    return header.stamp.sec + header.stamp.nanosec*1e-9


def scan_yaw(member):
    """Scan angles are in the lidar frame; add its mounting yaw to get base-frame bearings."""
    return float(member.config.get('laser_yaw', 0.))


def loss_policy(data):
    """'stop' (default): any member loss stops everything. 'replan': the group
    continues without the lost member, which stays an obstacle at its last pose."""
    policy = data.get('loss_policy', 'stop')
    if policy not in ('stop', 'replan'):
        raise ValueError('Loss policy must be stop or replan')
    return policy


def contact_state(member, now):
    observed = math.isfinite(member.contact_at)
    return dict(peer=member.contact_peer, at=member.contact_at if observed else None,
                margin_m=member.contact_margin,
                active=observed and now - member.contact_at < 2.)


@dataclass
class Member:
    config: dict
    publisher: object = None
    action: object = None
    spin: object = None
    initial_pub: object = None
    mode: str = 'idle'
    reason: str = 'Waiting for measured feedback'
    manual: tuple = (0., 0.)
    nav: tuple = (0., 0.)
    manual_at: float = -math.inf
    nav_at: float = -math.inf
    odom: object = None
    odom_at: float = -math.inf
    truth: object = None
    truth_at: float = -math.inf
    truth_velocity: tuple = None
    truth_yaw_rate: float = None
    cargo_odometry: object = None
    cargo_at: float = -math.inf
    cargo_seen: bool = False
    cargo_status: dict = field(default_factory=dict)
    scan: object = None
    scan_at: float = -math.inf
    estimate: tuple = None
    estimate_at: float = -math.inf
    localization_at: float = -math.inf
    generation: int = 0
    handle: object = None
    sending: bool = False
    cancel_pending: bool = False
    goal: dict = None
    task: str = ''
    deadline: float = 0.
    reset_at: float = 0.
    settled_at: float = 0.
    reset_future: object = None
    spawn_pose: object = None
    anchor: tuple = None
    reset_anchor_pending: tuple = None
    output: tuple = (0., 0.)
    included: bool = True
    queue: list = field(default_factory=list)
    active_item: dict = None
    queue_paused: bool = False
    arrival_at: float = 0.
    arrival_deadline: float = 0.
    lifecycle_client: object = None
    lifecycle_future: object = None
    lifecycle_active: bool = False
    lifecycle_at: float = -math.inf
    lifecycle_probe_at: float = -math.inf
    blocked_at: float = 0.
    recovery_checked_at: float = -math.inf
    contact_at: float = -math.inf
    contact_peer: str = ''
    contact_margin: float = 0.
    plan: list = None
    plan_at: float = -math.inf
    lost_pose: object = None
    lost_at: float = -math.inf
    swarm_info: dict = None
    sample_stamps: dict = field(default_factory=dict)
    message_counts: dict = field(default_factory=lambda: dict(odom=0, truth=0, scan=0, amcl=0))

    @property
    def name(self):
        return self.config['id']


class FleetController(Node):
    def __init__(self):
        super().__init__('fleet_controller')
        self.declare_parameter('session_file', '')
        self.session = json.loads(Path(self.get_parameter('session_file').value).read_text())
        self.session_id = Path(self.session['directory']).name
        self.members = {}
        self.operator = ''
        self.heartbeat_at = -math.inf
        self.clock_at = -math.inf
        self.last_clock = None
        self.swarm = None
        self.last_status = 0.
        self.history = MissionHistory()
        self._contact_events = deque(maxlen=64)
        self.serial_traffic = True
        self.lost_members = set()     # excluded after feedback loss under a replan policy
        self.sensed = None            # active sensed-coverage mission
        self.coverage_group = None    # active lane coverage group and its loss policy
        self._state_pub = self.create_publisher(String, '/fleet/state', 10)
        self._stop_pub = self.create_publisher(String, '/fleet/command', 10)
        self._set_pose = self.create_client(SetEntityPose, '/world/' + self.session['world_name'] + '/set_pose')
        self._anchors = StaticTransformBroadcaster(self)
        self._tf = Buffer(node=self)
        self._listener = TransformListener(self._tf, self)
        self.last_rejection = ''
        self.cargo_fault = ''
        self.lift_poses = self.lift_transport = self.lift_door = self.open_lift_floor = None
        self.lift_area = DEFAULT_CAR_AREA
        self.landing_doors = {}
        if self.session.get('floor_maps') and self.session.get('infrastructure_file'):
            import yaml
            infrastructure = yaml.safe_load(Path(self.session['infrastructure_file']).read_text())
            self.lift_transport = infrastructure.get('transport')
            self.lift_door = (infrastructure.get('lift') or {}).get('door')
            self.lift_area = tuple((infrastructure.get('lift') or {}).get('area', DEFAULT_CAR_AREA))
            self.landing_doors = {door['landing_floor']: name for name, door in infrastructure['doors'].items()
                                  if 'landing_floor' in door}
        self._journal = (Path(self.session['directory']) / 'events.jsonl').open('a', buffering=1)
        self._journal_size = 0
        for config in self.session['members']:
            name = config['id']
            if not ID_PATTERN.fullmatch(name) or name in self.members or config['model'] not in MEMBER_MODELS:
                raise ValueError('Invalid resolved fleet member')
            pose = config['spawn']
            member = Member(config=config, anchor=(float(pose['x']), float(pose['y']), float(pose['yaw'])))
            self.members[name] = member
            member.publisher = self.create_publisher(Twist, '/' + name + '/robot_lab_controller/cmd_vel_unstamped', 10)
            member.initial_pub = self.create_publisher(PoseWithCovarianceStamped, '/' + name + '/initialpose', 10)
            member.action = ActionClient(self, NavigateToPose, '/' + name + '/navigate_to_pose')
            if self.session.get('floor_maps'):
                member.spin = ActionClient(self, Spin, '/' + name + '/spin')
            member.lifecycle_client = self.create_client(GetState, '/' + name + '/bt_navigator/get_state')
            def subscribe(kind, topic, callback, qos=10):
                self.create_subscription(kind, '/' + name + topic, lambda msg, m=member: callback(m, msg), qos)
            subscribe(Twist, '/key_vel', self._manual)
            subscribe(Twist, '/cmd_vel', self._nav)
            subscribe(Odometry, '/robot_lab_controller/odom', self._odom)
            subscribe(Odometry, '/odom/ground_truth', self._truth)
            if config.get('cargo_config'):
                subscribe(Odometry, '/cargo/ground_truth', self._cargo)
            subscribe(LaserScan, '/scan', self._scan, qos_profile_sensor_data)
            subscribe(PoseWithCovarianceStamped, '/amcl_pose', self._amcl)
            if self.session['navigation']:
                subscribe(NavPath, '/plan', self._plan)
            self.create_service(Trigger, '/' + name + '/reset', lambda _q, response, m=member: self._reset_service(m, response))
        self.create_subscription(String, '/fleet/command', self._command, 10)
        self.create_subscription(String, '/fleet/operator_heartbeat', self._heartbeat, 10)
        self.infrastructure_holds=set();self.infrastructure_at=-math.inf
        self.infrastructure_reservations = {}
        self.infrastructure_floors = {}
        self.infrastructure_maps = {}
        self._goal_grids = {}
        if self.session.get('infrastructure_file'):
            self.create_subscription(String,'/fleet/infrastructure/state',self._infrastructure,10)
        self.create_subscription(ClockMessage, '/clock', self._observe_clock, qos_profile_sensor_data)
        self.zones = ZoneArbiter(self._shared_zones()) if self.session['navigation'] else None
        self.zone_state = dict(grants={}, occupants={}, waits={}, shared=[])
        self.create_service(Trigger, '/fleet/stop', self._stop_service)
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.05, self._tick, clock=self._steady)
        if not self.session['navigation']:
            self._publish_anchors()
        self._event('session_started', session_id=self.session_id, source=self.session)
        self.get_logger().info('One physical world; members=' + ', '.join(self.members) + '; session=' + self.session_id)

    def _shared_zones(self):
        """Declared facility zones plus single-lane passages of every floor map."""
        import yaml
        from robot_lab_utils.fleet_session import SpawnGrid
        config = {}
        for key in ('infrastructure_file', 'zones_file'):
            if self.session.get(key):
                data = yaml.safe_load(Path(self.session[key]).read_text()) or {}
                for part in ('shared_zones', 'doors', 'docks'):
                    config.setdefault(part, {}).update(data.get(part) or {})
        zones = declared_zones(config)
        radius = max(m.config['radius'] for m in self.members.values())
        floors = self.session.get('floor_maps') or {'': self.session['map_yaml']}
        for floor, path in floors.items():
            zones += narrow_passages(SpawnGrid(path), radius, floor=floor)
        return zones

    def _plan(self, member, msg):
        member.plan = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        member.plan_at = time.monotonic()

    def _zone_rows(self, now, fresh):
        rows = {}
        for member in self.members.values():
            if not fresh[member.name]:
                continue
            body = self._neighbor(member)
            waiting = next((item['zone_wait'] for item in member.queue if item.get('zone_wait')), None)
            navigating = member.mode in ('navigation', 'dispatching') and member.active_item is not None
            rows[member.name] = dict(x=body.x, y=body.y, radius=member.config['radius'],
                floor=getattr(self, 'infrastructure_floors', {}).get(member.name, ''),
                plan=member.plan if navigating and now - member.plan_at < PLAN_FRESH_S else None,
                navigating=navigating, waiting_for=waiting and waiting['zone'],
                waiting_since=waiting and waiting['since'])
        return rows

    def _zone_tick(self, now, fresh):
        """Hold members before a shared zone granted to a peer; keep their task."""
        if self.zones is None or not self.zones.zones:
            return
        self.zone_state = self.zones.update(self._zone_rows(now, fresh))
        for name, wait in self.zone_state['waits'].items():
            member = self.members[name]
            original = member.active_item
            if member.mode != 'navigation' or not original or original.get('source') == 'zone_hold':
                continue
            if len(member.queue) > 62:
                self._finish_task(member, 'failed', 'No queue capacity to hold before shared zone ' + wait['zone'])
                continue
            member.active_item = None  # Suspended, not canceled or succeeded.
            self._stop_member(member, 'Holding before shared zone %s (held by %s)' % (wait['zone'], wait['holder']),
                              clear_queue=False)
            original['zone_wait'] = dict(zone=wait['zone'], holder=wait['holder'], since=now)
            member.queue.insert(0, original)
            body = self._neighbor(member)
            spots = [spot for spot in wait['holding'] if math.hypot(spot['x'] - body.x, spot['y'] - body.y) < 4.]
            if spots:
                spot = min(spots, key=lambda s: math.hypot(s['x'] - body.x, s['y'] - body.y))
                try:
                    holding = self._goal(dict(spot, timeout=60.), member, original['goal'].get('floor'))
                    member.queue.insert(0, mission(holding, 'zone_hold'))
                except ValueError:
                    spots = []
            member.queue_paused, member.mode = False, 'waiting'
            self._event('zone_wait', member=name, zone=wait['zone'], holder=wait['holder'], entry_m=wait['entry_m'],
                        suspended_task=original['task'], holding=bool(spots))

    def _event(self, operation, **data):
        # Bounded SSD journal; never create an unbounded prompt/telemetry log.
        row = json.dumps(dict(event=operation, wall=time.time(), monotonic=time.monotonic(),
                              sim_time=self.get_clock().now().nanoseconds * 1e-9, **data), allow_nan=False) + '\n'
        if self._journal_size + len(row) < 16 * 1024 * 1024:
            self._journal.write(row)
            self._journal_size += len(row)

    def _observe_clock(self, msg):
        stamp = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.last_clock is not None and stamp < self.last_clock:
            self._stop_all('World clock rewound: start a new session')
            for member in self.members.values():
                member.odom_at = member.truth_at = member.scan_at = member.estimate_at = member.localization_at = -math.inf
        self.clock_at, self.last_clock = time.monotonic(), stamp

    def _valid_pose(self, pose):
        values = [getattr(pose.position, key) for key in 'xyz'] + [getattr(pose.orientation, key) for key in 'xyzw']
        return all(math.isfinite(v) for v in values) and abs(sum(getattr(pose.orientation, key)**2 for key in 'xyzw') - 1) < .05

    def _sample_fresh(self, member, msg, kind):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_clock is None or not -1.5 <= stamp - self.last_clock <= .2:
            return False
        if stamp <= member.sample_stamps.get(kind, -math.inf):
            return False
        member.sample_stamps[kind] = stamp
        return True

    def _cargo(self, member, msg):
        config = member.config['cargo_config']
        if (msg.header.frame_id != 'map' or msg.child_frame_id != config['frame']
                or not self._valid_pose(msg.pose.pose)):
            member.cargo_at = -math.inf
        elif self._sample_fresh(member, msg, 'cargo'):
            member.cargo_odometry, member.cargo_at = msg, time.monotonic()

    def _cargo_tick(self, member, now):
        config = member.config['cargo_config']
        state = dict(retained=False, reason='Waiting for fresh box, base and deck poses', relative_xyz=None)
        member.cargo_status = state
        payload, base = member.cargo_odometry, member.truth
        if (payload is not None and base is not None and now-min(member.cargo_at, member.truth_at) < .6
                and abs(stamp_seconds(payload.header)-stamp_seconds(base.header)) < .25):
            try:
                deck = self._tf.lookup_transform(member.name+'/base_footprint',
                                                 member.name+'/'+DECK_FRAME, rclpy.time.Time())
                if abs(stamp_seconds(deck.header)-stamp_seconds(base.header)) < .35:
                    transform = deck.transform
                    retained, relative, reason = retention(config,
                        pose_frame(base.pose.pose.position, base.pose.pose.orientation),
                        pose_frame(transform.translation, transform.rotation),
                        pose_frame(payload.pose.pose.position, payload.pose.pose.orientation))
                    state.update(retained=retained, relative_xyz=relative, reason=reason,
                                 world_xyz=pose_frame(payload.pose.pose.position, payload.pose.pose.orientation)[0])
            except TransformException:
                pass
        if state['retained']:
            member.cargo_seen = True
        elif member.cargo_seen and not self.cargo_fault:
            self.cargo_fault = member.name + ' cargo hold: ' + state['reason'] + '; restart after checking the deck'
            self._stop_all(self.cargo_fault)
            self._stop_pub.publish(String(data=json.dumps(dict(session_id=self.session_id, op='all_stop'))))
        state['fault'] = self.cargo_fault

    def _odom(self, member, msg):
        if (msg.header.frame_id != member.name + '/odom' or msg.child_frame_id != member.name + '/base_footprint'
                or not self._valid_pose(msg.pose.pose)
                or not all(math.isfinite(getattr(v, key)) for v in (msg.twist.twist.linear, msg.twist.twist.angular) for key in 'xyz')):
            member.odom_at = -math.inf
            return
        if not self._sample_fresh(member, msg, 'odom'):
            return
        member.odom, member.odom_at = msg, time.monotonic()
        member.message_counts['odom'] += 1

    def _truth(self, member, msg):
        if (msg.header.frame_id != 'map' or not self._valid_pose(msg.pose.pose)
                or not all(math.isfinite(getattr(vector, key)) for vector in (msg.twist.twist.linear, msg.twist.twist.angular) for key in 'xyz')):
            member.truth_at = -math.inf
            return
        if not self._sample_fresh(member, msg, 'truth'):
            return
        # Initial model-odometry diagnostics sometimes reported zero twist
        # while measured poses moved. Derive motion from two actual
        # stamped poses; never treat that zero field as a physical Stop.
        if member.truth is not None:
            previous = member.truth
            dt = (msg.header.stamp.sec - previous.header.stamp.sec
                  + (msg.header.stamp.nanosec - previous.header.stamp.nanosec) * 1e-9)
            if dt > 1e-9:
                member.truth_velocity = tuple((getattr(msg.pose.pose.position, k) - getattr(previous.pose.pose.position, k)) / dt for k in 'xyz')
                member.truth_yaw_rate = angle(yaw(msg.pose.pose.orientation) - yaw(previous.pose.pose.orientation)) / dt
        member.truth, member.truth_at = msg, time.monotonic()
        member.message_counts['truth'] += 1
        speed = math.sqrt(sum(v * v for v in member.truth_velocity)) if member.truth_velocity is not None else math.inf
        angular = member.truth_yaw_rate if member.truth_yaw_rate is not None else math.inf
        if member.spawn_pose is None and math.hypot(msg.pose.pose.position.x - member.config['spawn']['x'],
                                                  msg.pose.pose.position.y - member.config['spawn']['y']) < .2:
            if abs(speed) < .02 and abs(angular) < .04:
                member.settled_at = member.settled_at or time.monotonic()
                if time.monotonic() - member.settled_at > .3:
                    member.spawn_pose = copy.deepcopy(msg.pose.pose)
            else:
                member.settled_at = 0.

    def _scan(self, member, msg):
        if (msg.header.frame_id != member.name + '/laser_link' or not msg.ranges
                or not all(math.isfinite(v) for v in (msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max))
                or msg.angle_increment <= 0 or msg.range_max <= msg.range_min):
            member.scan_at = -math.inf
            return
        if not self._sample_fresh(member, msg, 'scan'):
            return
        member.scan, member.scan_at = msg, time.monotonic()
        member.message_counts['scan'] += 1

    def _amcl(self, member, msg):
        if msg.header.frame_id != member.config.get('map_frame', 'map') or not self._valid_pose(msg.pose.pose):
            member.estimate_at = -math.inf
            return
        p = msg.pose.pose
        member.estimate, member.estimate_at = (p.position.x, p.position.y, yaw(p.orientation)), time.monotonic()
        member.message_counts['amcl'] += 1

    def _bounded_twist(self, member, msg):
        values = [getattr(msg.linear, key) for key in 'xyz'] + [getattr(msg.angular, key) for key in 'xyz']
        if not all(math.isfinite(v) for v in values) or any(abs(v) > 1e-9 for v in (msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y)):
            return None
        return (max(-member.config['max_linear'], min(member.config['max_linear'], msg.linear.x)),
                max(-member.config['max_angular'], min(member.config['max_angular'], msg.angular.z)))

    def _manual(self, member, msg):
        if member.mode != 'manual':
            return  # Merely connecting/enabling a GUI cannot move a member.
        values = self._bounded_twist(member, msg)
        if values is None:
            self._stop_member(member, 'Invalid manual command')
        else:
            member.manual, member.manual_at = values, time.monotonic()

    def _nav(self, member, msg):
        if member.mode != 'navigation':
            return
        values = self._bounded_twist(member, msg)
        if values is None:
            self._stop_member(member, 'Invalid Nav2 command')
        else:
            member.nav, member.nav_at = values, time.monotonic()

    def _heartbeat(self, msg):
        try:
            data = json.loads(msg.data)
            operator = data['operator_id']
            if data['session_id'] != self.session_id or not isinstance(operator, str) or not 1 <= len(operator) <= 80:
                return
            now = time.monotonic()
            if self.operator and operator != self.operator and now - self.heartbeat_at <= .8:
                return
            if operator != self.operator:
                for member in self.members.values():
                    if member.mode in ('manual', 'swarm'):
                        self._stop_member(member, 'Operator ownership changed')
                self.swarm = None
            self.operator, self.heartbeat_at = operator, now
        except (ValueError, KeyError, TypeError):
            return

    def _fresh(self, member, now):
        return (now - self.clock_at < 1. and now - member.odom_at < 1.
                and now - member.truth_at < 1. and now - member.scan_at < 1.25
                and (not self.session['navigation'] or now - member.localization_at < .3))

    def _neighbor(self, member):
        if member.odom is not None:
            p = member.odom.pose.pose
            ax, ay, heading = member.anchor
            x = ax + math.cos(heading) * p.position.x - math.sin(heading) * p.position.y
            y = ay + math.sin(heading) * p.position.x + math.cos(heading) * p.position.y
            heading = angle(heading + yaw(p.orientation))
        else:
            return None
        speed = member.odom.twist.twist.linear.x if member.odom else 0.
        return Neighbor(member.name, x, y, heading, speed, member.config['radius'])

    def _command(self, msg):
        try:
            if len(msg.data) > 8192:
                raise ValueError('Fleet command exceeds 8 KiB')
            data = json.loads(msg.data)
            if data.get('session_id') != self.session_id:
                raise ValueError('Command belongs to a different/no shared-world session')
            op = data['op']
            if op == 'all_stop':
                self._stop_all('Operator all-stop')
                return
            if self.cargo_fault:
                raise ValueError(self.cargo_fault)
            if data.get('operator_id') != self.operator or time.monotonic() - self.heartbeat_at > .8:
                raise ValueError('Connect a live operator before commanding the fleet')
            ids = data.get('targets', [])
            if not isinstance(ids, list) or len(set(ids)) != len(ids) or any(name not in self.members for name in ids):
                raise ValueError('Select distinct session member ids')
            targets = [self.members[name] for name in ids]
            reserved = getattr(self, 'infrastructure_reservations', {})
            if op == 'coverage' and not ids and reserved:
                raise ValueError('Lift transport reserves a fleet member; select other members explicitly')
            for name in ids:
                if name in reserved and op not in ('allocate', 'stop', 'pause', 'reset', 'leave'):
                    tag = data.get('request_id', '')
                    if op != 'route' or not isinstance(tag, str) or not tag.startswith(reserved[name] + '-'):
                        raise ValueError('Member is reserved for lift transport; Stop cancels it')
            if op == 'swarm':
                self._start_swarm(data, targets)
            elif op in ('dispatch', 'allocate'):
                if op == 'allocate':
                    targets = [self._nearest_idle(data, targets)]
                if not targets:
                    raise ValueError('Select a member for dispatch')
                if len(targets) != 1:
                    raise ValueError('Dispatch one member; use coverage for a coordinated group mission')
                for member in targets:
                    if member.mode not in ('idle', 'navigation', 'dispatching', 'settling', 'waiting', 'paused'):
                        raise ValueError('Stop manual/swarm/reset ownership before queuing navigation')
                    floor = self._observed_floor(member)
                    if 'floor' in data and data['floor'] != floor:
                        raise ValueError('Requested floor does not match the selected member')
                    item = mission(self._goal(data, member, floor))
                    enqueue(member.queue, item)
                    if member.mode == 'idle' and not member.queue_paused:
                        member.mode = 'waiting'
                    self._event('goal_queued', member=member.name, task=item['task'], queued=len(member.queue))
            elif op == 'coverage':
                if data.get('sensed') is True:
                    self._start_sensed(data, targets)
                else:
                    self._coverage(data, targets)
            elif op == 'route':
                if len(targets) != 1:
                    raise ValueError('A route must target exactly one member')
                route = data.get('goals')
                tag = data.get('request_id', '')
                if not isinstance(tag, str) or not 1 <= len(tag) <= 80:
                    raise ValueError('Route requires a bounded request identity')
                if not isinstance(route, list) or not 1 <= len(route) <= 64:
                    raise ValueError('A route requires 1–64 goals')
                member = targets[0]
                items = [mission(self._goal(g, member), 'route:' + tag) for g in route]
                if len({item['goal'].get('floor') for item in items}) > 1:
                    raise ValueError('One Nav2 route cannot span floors; request a lift transport between routes')
                for supplied, item in zip(route, items):
                    markers = [key for key in LIFT_TURN_FIELDS if key in supplied]
                    if markers:
                        marker = markers[0]
                        floor = supplied[marker]
                        if (len(markers) != 1 or not isinstance(floor, str) or floor != item['goal'].get('floor')
                                or not self.operator.startswith('rmf-') or not tag.startswith('rmf-')):
                            raise ValueError('Lift turns require an owned RMF facility route and one declared station')
                        item['goal'][marker] = floor
                if member.mode in ('manual', 'swarm', 'resetting'):
                    raise ValueError('Stop manual/group/reset ownership before accepting an external route')
                self._stop_member(member, 'Explicit external route replacement')
                member.queue.extend(items)
                member.mode = 'waiting'
                self._event('route_queued', member=member.name, request_id=tag, tasks=[i['task'] for i in items])
            elif op == 'traffic':
                if type(data.get('serial')) is not bool:
                    raise ValueError('Traffic mode requires a boolean serial value')
                if any(m.mode not in ('idle', 'waiting') or m.handle or m.sending for m in self.members.values()):
                    raise ValueError('Stop all active control before changing traffic mode')
                self.serial_traffic = data['serial']
            else:
                if not targets:
                    raise ValueError('Select at least one member')
                # Switching members out of a swarm stops that group as a unit.
                if self.swarm and any(m.name in self.swarm['targets'] for m in targets):
                    self._stop_swarm('Swarm membership/control changed')
                for member in targets:
                    if op == 'manual':
                        if member.handle is not None or member.sending or member.cancel_pending:
                            raise ValueError('Stop and wait for actual Nav2 cancellation before manual ownership')
                        self._stop_member(member, 'Manual control armed; neutral until input')
                        member.mode = 'manual'
                    elif op == 'stop':
                        self._stop_member(member, 'Operator stop')
                        if self.sensed and not self.sensed['finished'] and member.name in self.sensed['targets']:
                            self._finish_sensed('Operator stopped ' + member.name)
                    elif op == 'pause':
                        goal = copy.deepcopy(member.goal)
                        self._stop_member(member, 'Paused by operator', clear_queue=False, preserve_active=True)
                        member.queue_paused = True
                        member.mode, member.goal = 'paused', goal
                    elif op == 'resume':
                        if member.mode != 'paused' or member.handle or member.sending or member.cancel_pending:
                            raise ValueError('Wait for the paused Nav2 action terminal result: ' + member.name)
                        if member.active_item is not None:
                            member.queue.insert(0, member.active_item)
                            member.active_item = None
                        member.goal = None
                        member.queue_paused, member.mode = False, 'waiting' if member.queue else 'idle'
                    elif op == 'clear_queue':
                        self._clear_queue(member, 'Operator cleared queued tasks')
                    elif op == 'queue_resume':
                        if member.mode not in ('idle', 'waiting'):
                            raise ValueError('Resume the active paused task or stop it first')
                        member.queue_paused = False
                        member.mode = 'waiting' if member.queue else 'idle'
                    elif op == 'reset':
                        self._request_reset(member)
                    elif op == 'leave':
                        self._stop_member(member, 'Left group; physical robot remains in the world')
                        member.included = False
                    elif op == 'join':
                        if not self._fresh(member, time.monotonic()):
                            raise ValueError('Member must have fresh measured feedback to rejoin')
                        member.included = True
                        self.lost_members.discard(member.name)
                        member.lost_pose = None
                        self._stop_member(member, 'Rejoined; neutral until a new command')
                    else:
                        raise ValueError('Unknown fleet operation: ' + str(op))
            self._event('operator_command', command=data)
        except (ValueError, TypeError, KeyError) as exc:
            self.last_rejection = str(exc)
            self._event('command_rejected', reason=str(exc))
            self.get_logger().warning('Fleet command rejected: ' + str(exc))

    def _observed_floor(self, member, now=None):
        maps = member.config.get('floor_maps') or {}
        if not maps:
            return None
        now = time.monotonic() if now is None else now
        floor = self.infrastructure_floors.get(member.name)
        if (not isinstance(floor, str) or floor not in maps or now-self.infrastructure_at >= .6
                or member.name in self.infrastructure_holds
                or self.infrastructure_maps.get(member.name) != maps[floor]):
            raise FloorUnavailable('Wait for the observed floor and its loaded map for ' + member.name)
        return floor

    def _goal_grid(self, member, floor):
        maps = member.config.get('floor_maps') or {}
        if maps and (not isinstance(floor, str) or floor not in maps):
            raise ValueError('Choose a declared navigation floor for ' + member.name)
        if not maps and floor is not None:
            raise ValueError('This session has no floor-specific maps')
        path = maps[floor] if maps else self.session['map_yaml']
        if path not in self._goal_grids:
            self._goal_grids[path] = SpawnGrid(path)
        return self._goal_grids[path]

    def _nearest_idle(self, data, selected):
        now = time.monotonic()
        floor = data.get('floor')
        if floor is None and len(selected) == 1:
            floor = self._observed_floor(selected[0], now)
        candidates = []
        for member in self.members.values():
            if (member.mode != 'idle' or member.queue or not member.included
                    or not self._fresh(member, now) or not self._cargo_ready(member)
                    or member.name in self.infrastructure_reservations):
                continue
            try:
                actual_floor = self._observed_floor(member, now)
                if floor is not None and floor != actual_floor:
                    continue
                goal = self._goal(data, member, actual_floor)
            except ValueError:
                continue
            pose = self._neighbor(member)
            distance = math.hypot(pose.x-goal['x'], pose.y-goal['y'])
            candidates.append((actual_floor, distance, member))
        if not candidates:
            raise ValueError('No idle member with a current floor map and clearance to this goal')
        if len({candidate[0] for candidate in candidates}) > 1:
            raise ValueError('Select a member to choose the floor for nearest-idle allocation')
        return min(candidates, key=lambda candidate: (candidate[1], candidate[2].name))[2]

    def _goal(self, data, member, floor=None):
        if not self.session['navigation']:
            raise ValueError('Enable per-instance AMCL/Nav2 before Run')
        goal = {key: finite(data[key], 'goal ' + key) for key in ('x', 'y', 'yaw')}
        timeout = finite(data.get('timeout', 120.), 'goal timeout')
        if not 5 <= timeout <= 600:
            raise ValueError('Goal timeout must be between 5 and 600 wall seconds')
        goal['timeout'] = timeout
        not_before = finite(data.get('not_before', 0.), 'route departure time')
        if not 0 <= not_before <= (self.last_clock or 0.) + 600.:
            raise ValueError('Route departure must be within the next 600 simulation seconds')
        goal['not_before'] = not_before
        if floor is None:
            floor = data['floor'] if 'floor' in data else self._observed_floor(member)
        grid = self._goal_grid(member, floor)
        if not grid.clear(goal['x'], goal['y'], member.config['radius']+.05):
            raise ValueError('Goal is outside known free occupancy with body clearance' +
                             (' on '+floor if floor else ''))
        if floor is not None:
            goal['floor'] = floor
        return goal

    def _dispatch(self, member, goal, item=None):
        if member.handle is not None or member.sending or member.cancel_pending:
            raise ValueError('Wait for the previous Nav2 action to finish/cancel: ' + member.name)
        if not self._fresh(member, time.monotonic()) or not self._nav_ready(member, time.monotonic()):
            raise ValueError('Fresh localization/sensors and actual Nav2 server required: ' + member.name)
        if goal.get('floor') != self._observed_floor(member):
            raise FloorUnavailable('Queued goal belongs to a different floor; use lift transport before dispatch')
        client = member.action
        if any(key in goal for key in LIFT_TURN_FIELDS):
            request = self._lift_turn(member, goal)
            client = member.spin
        else:
            request = NavigateToPose.Goal()
            request.pose.header.frame_id = member.config.get('map_frame', 'map')
            request.pose.header.stamp = self.get_clock().now().to_msg()
            request.pose.pose.position.x, request.pose.pose.position.y = goal['x'], goal['y']
            request.pose.pose.orientation.z = math.sin(goal['yaw'] / 2)
            request.pose.pose.orientation.w = math.cos(goal['yaw'] / 2)
        self._stop_member(member, 'Sending actual Nav2 goal', clear_queue=False)
        member.active_item = item or mission(goal)
        member.goal, member.task = copy.deepcopy(goal), member.active_item['task']
        generation = member.generation
        member.sending = True
        member.mode = 'dispatching'
        member.deadline = time.monotonic() + goal['timeout']
        try:
            future = client.send_goal_async(request)
        except Exception as exc:
            member.sending = False
            member.active_item, member.goal, member.task = None, None, ''
            member.mode = 'waiting'
            raise ValueError('Nav2 action submission failed: ' + str(exc)) from exc
        future.add_done_callback(lambda done, m=member, g=generation: self._goal_sent(m, g, done))
        self._event('nav2_goal_sent', member=member.name, task=member.task, goal=goal, generation=generation)

    def _landing_wait(self, member, goal):
        """Why a facility member must wait off the lift landing before this goal, or None."""
        if not self.lift_transport or len(self.members) < 2:
            return None
        if self.lift_poses is None:
            self.lift_poses = lift_graph_poses(self.lift_transport, self.session['members'])
        floor = self.infrastructure_floors.get(member.name)
        others = {other.name: (self._truth_row(other), self.infrastructure_floors.get(other.name))
                  for other in self.members.values() if other is not member}
        return landing_wait(self.lift_poses['exits'], self.lift_area, self._truth_row(member), floor,
                            goal, goal.get('floor') or floor, others)

    def _lift_turn(self, member, goal):
        in_cabin = 'cabin_turn_floor' in goal
        floor = goal['cabin_turn_floor' if in_cabin else 'approach_turn_floor']
        now = time.monotonic()
        if (not self.lift_transport or now-self.infrastructure_at > .6 or member.name in self.infrastructure_holds
                or self.infrastructure_floors.get(member.name) != floor
                or not member.spin or not member.spin.server_is_ready()
                or now-member.localization_at > .6):
            raise ValueError('Lift turn needs the observed floor and fresh Nav2 localization')
        if in_cabin and self.open_lift_floor != floor:
            raise ValueError('Cabin turn needs an observed open and level lift')
        if self.lift_poses is None:
            self.lift_poses = lift_graph_poses(self.lift_transport, self.session['members'])
        station = self.lift_poses['boarding'] if in_cabin else self.lift_poses['landings'][floor]
        heading = (cabin_exit_heading if in_cabin else approach_boarding_heading)(self.lift_poses, floor)
        truth = self._truth_row(member)
        if (heading is None or abs(angle(heading-goal['yaw'])) > .001
                or math.hypot(goal['x']-station['x'], goal['y']-station['y']) > .001
                or truth is None or math.hypot(truth['x']-station['x'], truth['y']-station['y']) > .15):
            location = 'boarding point' if in_cabin else 'staged approach'
            raise ValueError('Lift turn must start at the observed '+location+' with the declared heading target')
        estimate = self._neighbor(member)
        if estimate is None:
            raise ValueError('Lift turn needs a localized wheel pose')
        request = Spin.Goal()
        request.target_yaw = angle(heading-estimate.yaw)
        request.time_allowance = Duration(seconds=30.).to_msg()
        return request

    def _goal_sent(self, member, generation, future):
        member.sending = False
        try:
            handle = future.result()
        except Exception as exc:
            if generation == member.generation:
                self._finish_task(member, 'failed', 'Nav2 send failed: ' + str(exc))
            return
        if not handle.accepted:
            if generation == member.generation:
                self._finish_task(member, 'failed', 'Nav2 rejected the goal')
            return
        member.handle = handle
        handle.get_result_async().add_done_callback(lambda done, m=member, g=generation, h=handle: self._goal_finished(m, g, h, done))
        if generation != member.generation or member.mode != 'dispatching':
            self._cancel_handle(member)
        else:
            member.mode, member.reason = 'navigation', 'Actual Nav2 goal accepted'
            member.nav_at = -math.inf

    def _goal_finished(self, member, generation, handle, future):
        if member.handle is handle:
            member.handle, member.cancel_pending = None, False
        try:
            status = int(future.result().status)
        except Exception:
            status = GoalStatus.STATUS_UNKNOWN
        self._event('nav2_result', member=member.name, generation=generation, status=status, task=member.task,
                    truth=self._truth_row(member))
        if generation == member.generation:
            if status == GoalStatus.STATUS_SUCCEEDED:
                member.mode, member.reason = 'settling', 'Nav2 succeeded; waiting for measured arrival and physical stop'
                member.arrival_at, member.arrival_deadline = 0., time.monotonic() + 12.
                member.nav, member.output = (0., 0.), (0., 0.)
                member.publisher.publish(Twist())
            else:
                self._finish_task(member, 'failed', 'Nav2 ended status=' + str(status))

    def _cancel_handle(self, member):
        if member.handle is None or member.cancel_pending:
            return
        member.cancel_pending = True
        try:
            member.handle.cancel_goal_async().add_done_callback(lambda done, m=member: self._cancel_ack(m, done))
        except Exception as exc:
            member.reason = 'Motor gate stopped; Nav2 cancellation failed: ' + str(exc)

    def _cancel_ack(self, member, future):
        # A cancel response is not a terminal result. Keep the handle until
        # get_result returns; replacement/manual commands must wait for it.
        try:
            accepted = bool(future.result().goals_canceling)
        except Exception:
            accepted = False
        self._event('nav2_cancel_ack', member=member.name, accepted=accepted)

    def _clear_queue(self, member, reason):
        for item in member.queue:
            self._event('task_finished', member=member.name,
                        **self.history.finish(item, 'canceled', reason))
        member.queue.clear()

    def _finish_task(self, member, state, reason):
        if member.active_item is not None:
            self._event('task_finished', member=member.name,
                        **self.history.finish(member.active_item, state, reason, self._truth_row(member)))
            member.active_item = None
        self._stop_member(member, reason, clear_queue=False)
        member.queue_paused = state != 'succeeded'
        if member.queue and not member.queue_paused:
            member.mode = 'waiting'

    def _stop_member(self, member, reason, clear_queue=True, preserve_active=False):
        if clear_queue:
            self._clear_queue(member, reason)
            member.queue_paused = False
        if member.active_item is not None and not preserve_active:
            self._event('task_finished', member=member.name,
                        **self.history.finish(member.active_item, 'canceled', reason, self._truth_row(member)))
            member.active_item = None
        member.generation += 1
        member.mode, member.reason = 'idle', reason
        member.manual = member.nav = (0., 0.)
        member.manual_at = member.nav_at = -math.inf
        member.goal = None
        if not preserve_active:
            member.task = ''
        member.output = (0., 0.)
        member.publisher.publish(Twist())
        self._cancel_handle(member)

    def _coverage(self, data, targets):
        if not self.session['navigation']:
            raise ValueError('Coverage requires per-instance AMCL/Nav2')
        if not targets or any(m.mode != 'idle' or m.queue or m.active_item or m.handle or m.sending
                              or not m.included or not self._fresh(m, time.monotonic()) for m in targets):
            raise ValueError('Coverage requires fresh included idle members with empty queues')
        floor, grid = self._coverage_grid(targets)
        members = [dict(id=m.name, x=self._neighbor(m).x, y=self._neighbor(m).y,
                        radius=m.config['radius']) for m in targets]
        plan = coverage_plan(grid, members, (data['x'], data['y']), data['width'], data['height'], data['spacing'])
        # Validate the complete plan before changing any member's ownership.
        checked = {name: [mission(self._goal(goal, self.members[name], floor), 'coverage') for goal in goals]
                   for name, goals in plan.items()}
        for member in targets:
            member.queue.extend(checked[member.name])
            member.queue_paused = False
            member.mode = 'waiting' if member.queue else 'idle'
        self.coverage_group = dict(targets=[m.name for m in targets], loss_policy=loss_policy(data))
        self._event('coverage_planned', targets=plan, loss_policy=self.coverage_group['loss_policy'],
                    scope='Clearance-aware sweep waypoints; actual completion is reported per task')

    def _coverage_grid(self, targets):
        floors = [self._observed_floor(member) for member in targets]
        grids = [self._goal_grid(member, floor) for member, floor in zip(targets, floors)]
        if any(floor != floors[0] or grid is not grids[0] for floor, grid in zip(floors, grids)):
            raise ValueError('Coverage members must share one observed floor and loaded map')
        return floors[0], grids[0]

    def _start_sensed(self, data, targets):
        """Coverage measured from scans: members go to the nearest unseen free cells."""
        if not self.session['navigation']:
            raise ValueError('Sensed coverage requires per-instance AMCL/Nav2')
        now = time.monotonic()
        if not targets or any(m.mode != 'idle' or m.queue or m.active_item or m.handle or m.sending
                              or not m.included or not self._fresh(m, now) for m in targets):
            raise ValueError('Sensed coverage requires fresh included idle members with empty queues')
        floor, grid = self._coverage_grid(targets)
        goal_fraction = finite(data.get('goal_fraction', .95), 'coverage goal fraction')
        if not .1 <= goal_fraction <= 1.:
            raise ValueError('Coverage goal fraction must be 0.1–1')
        area = SensedCoverage(grid, (finite(data['x'], 'x'), finite(data['y'], 'y')), data['width'], data['height'],
                              finite(data.get('sensor_range', 2.), 'sensor range'))
        self.sensed = dict(map=area, targets=[m.name for m in targets], initial=[m.name for m in targets], goal_fraction=goal_fraction,
                           loss_policy=loss_policy(data), goals={}, tasks={}, skipped=[], reachable={},
                           integrated_at={}, started=now, finished=None, floor=floor, grid=grid)
        for member in targets:
            member.queue_paused, member.mode = False, 'waiting'
        self._event('sensed_coverage_started', targets=self.sensed['targets'], area=area.area,
                    goal_fraction=goal_fraction, loss_policy=self.sensed['loss_policy'])

    def _sensed_tick(self, now, fresh):
        task = self.sensed
        if not task or task['finished']:
            return
        area, radius = task['map'], max(m.config['radius'] for m in self.members.values())
        names = [n for n in task['targets'] if n not in self.lost_members]
        if names:
            try:
                floor, grid = self._coverage_grid([self.members[name] for name in names])
                if floor != task['floor'] or grid is not task['grid']:
                    raise ValueError('Sensed coverage floor or map changed')
            except FloorUnavailable:
                return
            except ValueError as exc:
                return self._finish_sensed(str(exc))
        for name in names:
            member = self.members[name]
            if fresh[name] and member.scan is not None and now - task['integrated_at'].get(name, -math.inf) >= .2:
                body, scan = self._neighbor(member), member.scan
                area.integrate(body.x, body.y, body.yaw, scan.ranges, scan.angle_min + scan_yaw(member), scan.angle_increment,
                               scan.range_min, scan.range_max)
                task['integrated_at'][name] = now
        if area.fraction() >= task['goal_fraction']:
            return self._finish_sensed('Sensed coverage goal reached')
        idle = []
        task['skipped'] = [s for s in task['skipped'] if now - s[2] < 60.]
        for name in names:
            member = self.members[name]
            if member.queue_paused and not member.active_item and member.queue:
                # A failed step (or its traffic yield) holds the queue; coverage drops that goal
                # for a minute and continues instead of waiting for the operator.
                for item in member.queue:
                    if item.get('source') == 'sensed_coverage':
                        task['skipped'].append((item['goal']['x'], item['goal']['y'], now))
                self._clear_queue(member, 'Sensed coverage reassigns after a failed step')
                task['tasks'].pop(name, None)
                task['goals'].pop(name, None)
            if member.active_item or member.queue or member.handle or member.sending or member.mode not in ('idle', 'waiting'):
                continue
            previous = task['tasks'].pop(name, None)
            if previous:
                row = next((r for r in reversed(self.history.rows) if r['task'] == previous), None)
                if row and row['state'] != 'succeeded' and task['goals'].get(name):
                    task['skipped'].append((*task['goals'][name], now))  # Unreachable now; retry after a minute.
                task['goals'].pop(name, None)
            member.queue_paused = False
            idle.append(name)
        for name in idle:
            member = self.members[name]
            body = self._neighbor(member)
            if now - task['reachable'].get(name, (-math.inf, None))[0] > 10.:
                task['reachable'][name] = (now, reachable_from(task['grid'], (body.x, body.y), radius))
            held = ([goal for other, goal in task['goals'].items() if other != name and goal]
                    + [(x, y) for x, y, _ in task['skipped']])
            goal = area.next_goal((body.x, body.y), radius, held, task['reachable'][name][1])
            if goal is None:
                task['goals'][name] = None
                member.reason = 'Sensed coverage: no reachable unseen cells left for this member'
                continue
            try:
                item = mission(self._goal(dict(goal, timeout=120.), member, task['floor']), 'sensed_coverage')
            except ValueError as exc:
                task['skipped'].append((goal['x'], goal['y'], now))
                member.reason = 'Sensed coverage goal skipped: ' + str(exc)
                continue
            member.queue.append(item)
            member.mode = 'waiting'
            task['goals'][name], task['tasks'][name] = (goal['x'], goal['y']), item['task']
        if names and all(task['goals'].get(n, 0) is None for n in names) and not task['skipped']:
            self._finish_sensed('No reachable unseen cells remain')
        elif not names:
            self._finish_sensed('No remaining members')

    def _end_groups(self, reason):
        """Stop/loss ends coverage missions; nothing is reassigned afterwards."""
        if self.sensed and not self.sensed['finished']:
            self._finish_sensed('Stopped: ' + reason)
        self.coverage_group = None

    def _finish_sensed(self, reason):
        task = self.sensed
        task['finished'] = reason
        for name in task['targets']:
            member = self.members[name]
            if name not in self.lost_members and (member.queue or member.active_item):
                self._stop_member(member, 'Sensed coverage finished: ' + reason)
        self._event('sensed_coverage_finished', reason=reason, **task['map'].state(),
                    elapsed_s=round(time.monotonic() - task['started'], 3), lost=sorted(self.lost_members & set(task['initial'])))

    def _replan_loss(self, missing, fresh, now):
        """Continue a group whose loss policy is replan; False means stop everything."""
        groups = [(self.swarm, 2), (self.sensed if self.sensed and not self.sensed['finished'] else None, 1),
                  (self.coverage_group, 1)]
        group = next(((g, need) for g, need in groups if g and g['loss_policy'] == 'replan'
                      and set(missing) <= set(g['targets'])), None)
        if group is None:
            return False
        group, need = group
        moving = {m.name for m in self.members.values()
                  if m.mode in ('manual', 'navigation', 'dispatching', 'settling', 'swarm')}
        remaining = [n for n in group['targets'] if n not in missing and n not in self.lost_members and fresh[n]]
        if not moving <= set(group['targets']) or len(remaining) < need:
            return False
        for name in missing:
            member = self.members[name]
            goals = [item['goal'] for item in ([member.active_item] if member.active_item else []) + member.queue
                     if item.get('source') == 'coverage']
            member.lost_pose, member.lost_at = self._neighbor(member), now
            self._stop_member(member, 'Feedback lost; excluded from the group and replanned around')
            member.included = False
            self.lost_members.add(name)
            group['targets'] = [n for n in group['targets'] if n != name]
            if group is self.swarm and group.get('local'):
                group['local'].pop(name, None)
            handed = {}
            if goals:
                positions = {n: (self._neighbor(self.members[n]).x, self._neighbor(self.members[n]).y) for n in remaining}
                for other, extra in redistribute(goals, positions).items():
                    for goal in extra:
                        self.members[other].queue.append(mission(goal, 'coverage'))
                    if extra:
                        self.members[other].mode = 'waiting' if self.members[other].mode == 'idle' else self.members[other].mode
                        handed[other] = len(extra)
            self._event('member_lost_replanned', member=name, remaining=remaining, reassigned=handed,
                        last_pose=dict(x=member.lost_pose.x, y=member.lost_pose.y) if member.lost_pose else None)
        return True

    def _schedule(self, now, fresh):
        if not all(ready for name, ready in fresh.items() if name not in self.lost_members):
            return  # Every physical peer must be observable before dispatch (except replanned-around losses).
        busy = any(m.mode in ('navigation', 'dispatching', 'settling', 'manual', 'swarm', 'resetting')
                   or m.handle or m.sending or m.cancel_pending for m in self.members.values())
        if self.serial_traffic and busy:
            return
        candidates = [m for m in self.members.values() if m.mode in ('idle', 'waiting') and m.included
                      and m.queue and not m.queue_paused and fresh[m.name]
                      and self.last_clock is not None and self.last_clock >= m.queue[0]['goal'].get('not_before', 0.)
                      and not m.handle and not m.sending and not m.cancel_pending and self._nav_ready(m, now)]
        candidates.sort(key=lambda m: (m.queue[0]['admitted'], m.name))
        for member in candidates[:1] if self.serial_traffic else candidates:
            item = member.queue[0]
            zone_wait = item.get('zone_wait')
            if zone_wait:
                if member.name in self.zone_state['waits']:
                    if now - zone_wait['since'] > item['goal']['timeout']:
                        member.queue.pop(0)
                        self._event('task_finished', member=member.name,
                            **self.history.finish(item, 'failed', 'Shared-zone wait budget expired; queue held for operator'))
                        member.queue_paused = True
                    member.reason = 'Waiting for shared zone %s (held by %s)' % (zone_wait['zone'], zone_wait['holder'])
                    continue
                item.pop('zone_wait')
                self._event('zone_granted', member=member.name, zone=zone_wait['zone'], task=item['task'],
                            waited_s=round(now - zone_wait['since'], 3))
            landing = self._landing_wait(member, item['goal'])
            if landing:
                # One robot at a time in the lift's car and landings (fleet_landing_gate).
                if now - item.setdefault('landing_wait_at', now) > float(
                        (self.lift_transport or {}).get('queue_wait_timeout_s', 1800.)):
                    member.queue.pop(0)
                    self._event('task_finished', member=member.name,
                                **self.history.finish(item, 'failed', 'Lift landing wait budget expired; queue held for operator'))
                    member.queue_paused = True
                member.reason = landing
                continue
            if item.pop('landing_wait_at', None) is not None:
                self._event('landing_granted', member=member.name, task=item['task'])
            waiting_for = item.get('traffic_wait_for')
            if waiting_for:
                peer = self.members.get(waiting_for['member'])
                peer_items = ([peer.active_item] if peer and peer.active_item else []) + (peer.queue if peer else [])
                if self._same_floor(member,peer) and any(p['task'] == waiting_for['task'] for p in peer_items):
                    if now - waiting_for['since'] > item['goal']['timeout']:
                        member.queue.pop(0)
                        self._event('task_finished', member=member.name,
                            **self.history.finish(item, 'failed', 'Traffic wait budget expired; queue held for operator'))
                        member.queue_paused = True
                    member.reason = 'Yielded; waiting for priority task on '+waiting_for['member']
                    continue
                item.pop('traffic_wait_for')  # A dispatched task waits for no one.
            try:
                self._dispatch(member, item['goal'], item)
                member.queue.pop(0)  # Only remove after successful action submission.
            except (ValueError, RuntimeError) as exc:
                member.reason = 'Queued task waiting: ' + str(exc)
                guarded = isinstance(exc, FloorUnavailable) or any(key in item['goal'] for key in LIFT_TURN_FIELDS)
                if guarded and now-item.setdefault('dispatch_wait_at', now) > 30.:
                    member.queue.pop(0)
                    self._event('task_finished', member=member.name,
                                **self.history.finish(item, 'failed', member.reason))
                    member.queue_paused = True

    def _traffic_recovery_tick(self, now, fresh):
        """Bounded measured-peer recovery; retain the interrupted task identity."""
        for member in sorted(self.members.values(), key=lambda m: (
                (m.active_item or {}).get('admitted', 0.), m.name), reverse=True):
            blocked = (member.mode == 'navigation' and member.active_item and fresh[member.name]
                       and member.reason.startswith(('predicted member separation', 'member footprint proximity',
                                                     'scan stopping corridor', 'scan footprint proximity')))
            if not blocked:
                member.blocked_at = 0.
                continue
            member.blocked_at = member.blocked_at or now
            if now-member.blocked_at < 2. or now-member.recovery_checked_at < 1.:
                continue
            member.recovery_checked_at = now
            robot = self._neighbor(member)
            peers = [(other, self._neighbor(other)) for other in self.members.values()
                     if other is not member and fresh[other.name] and self._same_floor(member,other)]
            close = [(m, p) for m, p in peers if math.hypot(robot.x-p.x, robot.y-p.y) < 1.2]
            if not close:
                continue  # A wall is not a fleet deadlock.
            peer, _ = min(close, key=lambda item: math.hypot(robot.x-item[1].x, robot.y-item[1].y))
            original = member.active_item
            # Older work wins ties. Never interrupt a peer's existing yield.
            if peer.active_item and (peer.active_item.get('source') == 'traffic_yield' or
                    (peer.active_item['admitted'], peer.name) > (original['admitted'], member.name)):
                continue
            if original.get('traffic_retries', 0) >= 3:
                self._finish_task(member, 'failed', 'Traffic recovery limit reached; remaining queue held')
                continue
            try:
                floor = self._observed_floor(member, now)
                grid = self._goal_grid(member, floor)
                target = traffic_yield_goal(grid, robot, [p for _, p in peers])
                target = self._goal(target, member, floor)
                if len(member.queue) > 62:
                    raise ValueError('No queue capacity for a bounded traffic recovery')
            except ValueError as exc:
                if now-member.blocked_at > 12.:
                    self._finish_task(member, 'failed', str(exc))
                continue
            member.active_item = None  # It is suspended, not canceled or succeeded.
            self._stop_member(member, 'Yielding to measured blocking peer', clear_queue=False)
            original['traffic_retries'] = original.get('traffic_retries', 0)+1
            if peer.active_item:
                original['traffic_wait_for'] = dict(member=peer.name, task=peer.active_item['task'], since=now)
            member.queue[:0] = [mission(target, 'traffic_yield'), original]
            member.queue_paused, member.mode = False, 'waiting'
            member.blocked_at = 0.
            self._event('traffic_yield_planned', member=member.name, peer=peer.name,
                        suspended_task=original['task'], target=target, attempt=original['traffic_retries'])
            break

    def _contact_monitor(self, now, fresh):
        """Detect imminent inter-robot contact and trigger emergency stop.

        Contacts are measured from fresh truth/odometry poses, never from
        declared intent.  A contact event is recorded but does not by itself
        claim physical contact qualification -- it is an observable proximity
        threshold crossed by measured bodies.
        """
        neighbors = [self._neighbor(m) for m in self.members.values() if fresh[m.name]]
        for i, a in enumerate(neighbors):
            for b in neighbors[i + 1:]:
                if not self._same_floor(a,b):continue
                distance = math.hypot(a.x - b.x, a.y - b.y)
                threshold = a.radius + b.radius + .08  # 8 cm contact margin
                member_a = self.members[a.name]
                member_b = self.members[b.name]
                if distance < threshold:
                    margin = threshold - distance
                    # Record contact on both members; the closer pair wins.
                    if margin > member_a.contact_margin:
                        member_a.contact_at = now
                        member_a.contact_peer = b.name
                        member_a.contact_margin = margin
                    if margin > member_b.contact_margin:
                        member_b.contact_at = now
                        member_b.contact_peer = a.name
                        member_b.contact_margin = margin
                    # Imminent contact: stop both members immediately.
                    self._stop_member(member_a, 'Imminent contact with '+b.name+'; explicit new command required')
                    self._stop_member(member_b, 'Imminent contact with '+a.name+'; explicit new command required')
                    event = dict(kind='contact_detected', member_a=a.name, member_b=b.name,
                                 distance_m=round(distance, 4), margin_m=round(margin, 4), now=now)
                    self._contact_events.append(event)
                    self._event('contact_detected', member_a=a.name, member_b=b.name,
                                distance_m=round(distance, 4), margin_m=round(margin, 4))
                else:
                    # Decay contact records when clear.
                    if member_a.contact_peer == b.name:
                        member_a.contact_peer = ''
                        member_a.contact_margin = 0.
                    if member_b.contact_peer == a.name:
                        member_b.contact_peer = ''
                        member_b.contact_margin = 0.

    def _multi_robot_conflict(self, now, fresh):
        """Break circular traffic waits among queued tasks.

        A queued task that yielded waits until its peer's named task ends. If
        those waits form a cycle, no member would dispatch until each budget
        expires; the oldest admission in the cycle proceeds instead. Nothing
        is canceled: the other members keep waiting for it.
        """
        waits = {}
        for member in self.members.values():
            wait = member.queue[0].get('traffic_wait_for') if member.queue else None
            peer = self.members.get(wait['member']) if wait else None
            if peer and any(item['task'] == wait['task']
                            for item in ([peer.active_item] if peer.active_item else []) + peer.queue):
                waits[member.name] = wait['member']
        for start in sorted(waits):
            cycle, current = [start], waits[start]
            while current in waits and current not in cycle:
                cycle.append(current)
                current = waits[current]
            if current != start:
                continue
            oldest = min(cycle, key=lambda name: (self.members[name].queue[0]['admitted'], name))
            self.members[oldest].queue[0].pop('traffic_wait_for')
            event = dict(kind='conflict_resolved', proceeding=oldest, cycle=cycle, now=now)
            self._contact_events.append(event)
            self._event('conflict_resolved', proceeding=oldest, cycle=cycle)
            return

    def _nav_ready(self, member, now):
        return (self._cargo_ready(member) and member.lifecycle_active
                and now - member.lifecycle_at < 2. and member.action.server_is_ready())

    def _cargo_ready(self, member):
        return not self.cargo_fault and (not member.config.get('cargo_config') or member.cargo_status.get('retained') is True)

    def _probe_navigation(self, member, now):
        future = member.lifecycle_future
        if future is not None:
            if future.done():
                try:
                    member.lifecycle_active = future.result().current_state.id == 3
                except Exception:
                    member.lifecycle_active = False
                member.lifecycle_at = now
                member.lifecycle_future = None
            elif now - member.lifecycle_probe_at > 2.:
                member.lifecycle_active = False
                future.cancel()
                member.lifecycle_future = None
        if member.lifecycle_future is None and now - member.lifecycle_probe_at > .5 and member.lifecycle_client.service_is_ready():
            member.lifecycle_probe_at = now
            member.lifecycle_future = member.lifecycle_client.call_async(GetState.Request())

    def _arrival_tick(self, member, now, fresh):
        if 'floor' in member.goal:
            try:
                if member.goal['floor'] != self._observed_floor(member, now):
                    self._finish_task(member, 'failed', 'Observed floor differs from the queued goal')
                    return
            except FloorUnavailable:
                fresh = False
        truth = self._truth_row(member)
        observed = ((truth['x'], truth['y'], truth['yaw']) if truth else None)
        if fresh and truth and settled(member.goal, observed, truth['linear'], truth['angular']):
            member.arrival_at = member.arrival_at or now
            if now - member.arrival_at >= .4:
                self._finish_task(member, 'succeeded', 'Actual Nav2 success and measured settled arrival')
                return
        else:
            member.arrival_at = 0.
        if now > member.arrival_deadline:
            self._finish_task(member, 'failed', 'Nav2 returned success but measured arrival/settling did not pass')

    def _stop_swarm(self, reason):
        if self.swarm:
            for name in self.swarm['targets']:
                self._stop_member(self.members[name], reason)
            self._event('swarm_stopped', reason=reason)
        self.swarm = None

    def _stop_all(self, reason):
        self._end_groups(reason)
        self.swarm = None
        for member in self.members.values():
            self._stop_member(member, reason)
        self._event('all_stop', reason=reason)

    def _stop_service(self, _request, response):
        self._stop_all('Fleet stop service')
        # The topic path also reaches physical facility ownership. Stopping
        # only wheels here would otherwise leave an in-progress lift ride live.
        self._stop_pub.publish(String(data=json.dumps(dict(session_id=self.session_id, op='all_stop'))))
        response.success, response.message = True, 'Motor gates latched neutral; owned Nav2 and facility stop requested'
        return response

    def _same_floor(self,first,second):
        """Separate planar traffic only with fresh observed, settled floors."""
        if not getattr(self,'session',{}).get('infrastructure_file'):
            return True
        if time.monotonic()-getattr(self,'infrastructure_at',-math.inf)>=.6:
            return True
        a=getattr(first,'name',first);b=getattr(second,'name',second)
        if a in getattr(self,'infrastructure_holds',set()) or b in getattr(self,'infrastructure_holds',set()):
            return True
        floors=getattr(self,'infrastructure_floors',{})
        return not (floors.get(a) and floors.get(b) and floors[a]!=floors[b])

    def _start_swarm(self, data, targets):
        if len(targets) < 2 or any(not m.included or not self._fresh(m, time.monotonic()) for m in targets):
            raise ValueError('Swarm requires at least two included members with fresh measured state')
        if any(not self._same_floor(targets[0],m) for m in targets[1:]):
            raise ValueError('A planar ground swarm must share one observed floor')
        if any(m.handle is not None or m.sending or m.cancel_pending for m in targets):
            raise ValueError('Cancel Nav2 tasks and wait for terminal results before swarm control')
        mode, spacing = data['controller'], finite(data.get('spacing', 1.), 'swarm spacing')
        heading = finite(data.get('heading', 0.), 'swarm heading')
        policy = loss_policy(data)
        neighbors = [self._neighbor(m) for m in targets]
        anchor = (finite(data['x'], 'anchor x'), finite(data['y'], 'anchor y')) if 'x' in data or 'y' in data else None
        local = None
        if mode in BEHAVIOURS:
            # Each member decides from its own scan only (ROS2swarm port).
            # Optional migration: flocking members travel along 'heading'.
            migration = heading if mode == 'local_flocking' and data.get('migrate') else None
            local = {m.name: LocalBehaviour(mode, m.config['max_linear'], m.config['max_angular'], radius=m.config['radius'],
                                            migration=migration)
                     for m in targets}
        else:
            swarm_velocities(mode, neighbors, .25, .6, spacing, anchor, heading)  # Validate before ownership changes.
        self._stop_swarm('New swarm controller')
        for member in targets:
            self._stop_member(member, 'Ground ' + mode + ' controller active')
            member.mode = 'swarm'
        self.swarm = dict(controller=mode, targets=[m.name for m in targets], spacing=spacing, anchor=anchor, heading=heading,
                          loss_policy=policy, local=local, started=time.monotonic())

    def _request_reset(self, member):
        if self.cargo_fault or member.config.get('cargo_config'):
            raise ValueError('Restart the loaded fleet session instead of resetting a deck under loose cargo')
        if member.spawn_pose is None:
            raise ValueError('No measured settled spawn pose recorded for ' + member.name)
        self._stop_member(member, 'Scoped reset: waiting for physical stop and Nav2 cancellation')
        member.mode, member.reset_at, member.settled_at = 'resetting', time.monotonic(), 0.
        member.reset_future = None

    def _reset_service(self, member, response):
        try:
            self._request_reset(member)
            response.success, response.message = True, 'Scoped reset accepted; observe /fleet/state for completion'
        except ValueError as exc:
            response.success, response.message = False, str(exc)
        return response

    def _publish_anchors(self):
        transforms = []
        for member in self.members.values():
            transform = TransformStamped()
            transform.header.frame_id, transform.child_frame_id = member.config.get('map_frame', 'map'), member.name + '/odom'
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.transform.translation.x, transform.transform.translation.y = member.anchor[:2]
            transform.transform.rotation.z = math.sin(member.anchor[2] / 2)
            transform.transform.rotation.w = math.cos(member.anchor[2] / 2)
            transforms.append(transform)
        self._anchors.sendTransform(transforms)

    def _reset_tick(self, member, now):
        if now - member.reset_at > 12.:
            self._stop_member(member, 'Scoped reset timed out; world clock preserved')
            return
        if member.handle is not None or member.sending or member.cancel_pending or now - member.truth_at > 1. or member.odom is None:
            return
        if member.reset_future is not None:
            if not member.reset_future.done():
                return
            try:
                accepted = member.reset_future.result().success
            except Exception:
                accepted = False
            member.reset_future = None
            if not accepted:
                self._stop_member(member, 'Gazebo rejected the scoped entity pose reset')
                return
            # Encoders keep their continuous history. Re-anchor that history
            # instead of resetting world time or another robot's controllers.
            p = member.odom.pose.pose
            heading = yaw(member.spawn_pose.orientation) - yaw(p.orientation)
            member.anchor = (member.spawn_pose.position.x - math.cos(heading) * p.position.x + math.sin(heading) * p.position.y,
                             member.spawn_pose.position.y - math.sin(heading) * p.position.x - math.cos(heading) * p.position.y, heading)
            if self.session['navigation']:
                member.reset_anchor_pending = member.anchor
                pose = PoseWithCovarianceStamped()
                pose.header.frame_id, pose.header.stamp = member.config.get('map_frame', 'map'), self.get_clock().now().to_msg()
                pose.pose.pose = copy.deepcopy(member.spawn_pose)
                pose.pose.covariance[0] = pose.pose.covariance[7] = .01
                pose.pose.covariance[35] = .01
                member.initial_pub.publish(pose)
                member.estimate_at = member.localization_at = -math.inf
            else:
                self._publish_anchors()
            self._stop_member(member, 'Scoped entity pose reset acknowledged; commands neutral')
            # A deliberate pose reset is discontinuous; the next two samples
            # establish physical velocity rather than differentiating a teleport.
            member.truth, member.truth_at = None, -math.inf
            member.truth_velocity = member.truth_yaw_rate = None
            self._event('entity_reset_acknowledged', member=member.name, pose=member.config['spawn'])
            return
        p = member.spawn_pose.position
        for other in self.members.values():
            if other is member:
                continue
            if now - other.truth_at > 1. or math.hypot(other.truth.pose.pose.position.x - p.x, other.truth.pose.pose.position.y - p.y) < member.config['radius'] + other.config['radius'] + .15:
                member.reason = 'Scoped reset destination occupied or peer state stale'
                return
        if (member.truth_velocity is None or member.truth_yaw_rate is None
                or math.sqrt(sum(v * v for v in member.truth_velocity)) > .02 or abs(member.truth_yaw_rate) > .04):
            member.settled_at = 0.
            return
        member.settled_at = member.settled_at or now
        if now - member.settled_at < .3 or not self._set_pose.service_is_ready():
            return
        request = SetEntityPose.Request()
        request.entity.name, request.entity.type = member.name, request.entity.MODEL
        request.pose = copy.deepcopy(member.spawn_pose)
        member.reset_future = self._set_pose.call_async(request)
        member.reason = 'Setting this entity pose; peers and world clock unchanged'

    def _truth_row(self, member):
        if member.truth is None:
            return None
        pose, twist = member.truth.pose.pose, member.truth.twist.twist
        heading = yaw(pose.orientation)
        linear = (member.truth_velocity[0] * math.cos(heading) + member.truth_velocity[1] * math.sin(heading)) if member.truth_velocity is not None else None
        return dict(x=pose.position.x, y=pose.position.y, z=pose.position.z, yaw=yaw(pose.orientation),
                    linear=linear, angular=member.truth_yaw_rate,
                    velocity_source='finite difference of measured stamped Gazebo poses',
                    source_reported_twist=dict(linear=twist.linear.x, angular=twist.angular.z))

    def _infrastructure(self,msg):
        try:
            data=json.loads(msg.data)
            if data.get('session_id')==self.session_id and data.get('ready'):
                self.infrastructure_holds=set(data['held_members']);self.infrastructure_at=time.monotonic()
                self.infrastructure_reservations = data.get('reservations', {})
                self.infrastructure_floors = data.get('robot_floors', {})
                self.infrastructure_maps = data.get('active_robot_maps', {})
                floor = (data.get('lift') or {}).get('door_admitted_floor')
                doors = [self.lift_door, self.landing_doors.get(floor)]
                self.open_lift_floor = (floor if floor and self.lift_door and all(
                    data.get('doors', {}).get(name, {}).get('mode') == 2 for name in doors if name) else None)
        except (ValueError,KeyError,TypeError):return

    def _tick(self):
        now = time.monotonic()
        for member in self.members.values():
            if member.config.get('cargo_config'):
                self._cargo_tick(member, now)
        if self.session['navigation']:
            for member in self.members.values():
                self._probe_navigation(member, now)
        if self.session['navigation'] and self.last_clock is not None:
            for member in self.members.values():
                try:
                    transform = self._tf.lookup_transform('map', member.name + '/odom', rclpy.time.Time())
                    stamp = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
                    if abs(stamp - self.last_clock) < 1.5:
                        t = transform.transform
                        candidate = (t.translation.x, t.translation.y, yaw(t.rotation))
                        expected = member.reset_anchor_pending
                        if expected is None or (math.hypot(candidate[0] - expected[0], candidate[1] - expected[1]) < .15
                                                and abs(angle(candidate[2] - expected[2])) < .15):
                            member.anchor = candidate
                            member.localization_at = now
                            member.reset_anchor_pending = None
                except TransformException:
                    pass
        if now - self.heartbeat_at > .8:
            for member in self.members.values():
                if member.mode in ('manual', 'swarm', 'navigation', 'dispatching', 'settling', 'waiting', 'paused') or member.queue:
                    self._stop_member(member, 'Operator heartbeat lost; explicit new ownership required')
            self._end_groups('Operator heartbeat lost')
            self.swarm = None
        fresh = {m.name: self._fresh(m, now) for m in self.members.values()}
        missing = [name for name, ready in fresh.items() if not ready and name not in self.lost_members]
        if missing and any(m.mode in ('manual','navigation','dispatching','settling','swarm')
                           for m in self.members.values()):
            if not self._replan_loss(missing, fresh, now):
                self._stop_all('Physical peer feedback lost: '+', '.join(missing)+'; new commands required after rejoin')
        if now - self.heartbeat_at <= .8:
            self._schedule(now, fresh)
        neighbors = [self._neighbor(m) for m in self.members.values() if fresh[m.name]]
        # A lost member may still be physically there: keep its last pose as an inflated obstacle.
        neighbors += [Neighbor(m.name, m.lost_pose.x, m.lost_pose.y, m.lost_pose.yaw, 0., m.config['radius'] + .3)
                      for m in self.members.values() if m.name in self.lost_members and m.lost_pose]
        if self.session['navigation'] and now-self.heartbeat_at <= .8:
            self._traffic_recovery_tick(now, fresh)
            self._zone_tick(now, fresh)
            self._sensed_tick(now, fresh)
        self._contact_monitor(now, fresh)
        self._multi_robot_conflict(now, fresh)
        swarm_commands = {}
        if self.swarm:
            ids = self.swarm['targets']
            if any(not fresh[name] for name in ids):
                self._stop_swarm('Member feedback/scan lost')
            elif self.swarm['local']:
                for name in ids:
                    scan = self.members[name].scan
                    pose = self._neighbor(self.members[name])
                    linear, angular, info = self.swarm['local'][name].step(
                        scan.ranges, scan.angle_min + scan_yaw(self.members[name]), scan.angle_increment, now,
                        scan.range_min, scan.range_max, yaw=pose.yaw if pose else None)
                    swarm_commands[name] = (linear, angular)
                    self.members[name].swarm_info = dict(info, linear=round(linear, 3), angular=round(angular, 3))
            else:
                swarm_commands = swarm_velocities(self.swarm['controller'], [n for n in neighbors if n.name in ids],
                                                  .25, .6, self.swarm['spacing'], self.swarm['anchor'], self.swarm['heading'])
        for member in self.members.values():
            linear = angular = 0.
            if member.mode == 'resetting':
                self._reset_tick(member, now)
            elif member.mode == 'settling':
                self._arrival_tick(member, now, fresh[member.name])
            elif member.mode in ('navigation', 'dispatching') and now > member.deadline:
                self._finish_task(member, 'failed', 'Nav2 wall-time goal budget expired')
            elif member.mode in ('manual', 'navigation', 'swarm'):
                if not fresh[member.name]:
                    self._stop_member(member, 'Measured clock/odometry/truth/scan/localization stale')
                else:
                    if member.mode == 'manual' and now - member.manual_at < .35:
                        linear, angular = member.manual
                    elif member.mode == 'navigation' and now - member.nav_at < .35:
                        linear, angular = member.nav
                    elif member.mode == 'swarm':
                        linear, angular = swarm_commands.get(member.name, (0., 0.))
                    robot = self._neighbor(member)
                    peers = [peer for peer in neighbors if self._same_floor(robot,peer)]
                    wanted, turned = linear, False
                    linear, angular, reason = separation_guard(robot, peers, linear, angular)
                    if (reason.startswith('predicted member separation') and member.mode == 'swarm' and wanted > 0
                            and self.swarm and self.swarm['local']):
                        # A scan-only behaviour cannot see every peer (a Labbot's
                        # lidar passes over a Bumperbot) and kept driving at one
                        # it was held from, frozen (2026-11-18): turn in place,
                        # away from the nearest member, still under both guards.
                        linear, angular, reason = separation_guard(
                            robot, peers, 0., turn_away_from_nearest(robot, peers, member.config['max_angular']))
                        turned = not reason
                    if not reason:
                        scan = member.scan
                        linear, angular, reason = scan_guard(linear, angular, scan.ranges, scan.angle_min + scan_yaw(member),
                                                             scan.angle_increment, member.config['radius'])
                    if turned and not reason:
                        reason = 'swarm member turning from a peer its scan does not show'
                    member.reason = reason or ('Neutral; waiting for input' if linear == angular == 0 and member.mode == 'manual'
                                               else member.mode + ' command active')
            message = Twist()
            message.linear.x, message.angular.z = float(linear), float(angular)
            turn_floor = (member.goal or {}).get('cabin_turn_floor')
            if self.session.get('infrastructure_file') and (now-self.infrastructure_at>.6
                    or member.name in self.infrastructure_holds or turn_floor and turn_floor != self.open_lift_floor):
                message=Twist();linear=angular=0.;member.reason='Lift interlock / stale facility feedback; wheel input held neutral'
            if not self._cargo_ready(member):
                message = Twist()
                linear = angular = 0.
                member.reason = self.cargo_fault or member.cargo_status.get('reason', 'Waiting for cargo pose')
            goal_floor = (member.goal or {}).get('floor')
            if goal_floor is not None and member.mode in ('navigation', 'dispatching'):
                try:
                    if self._observed_floor(member, now) != goal_floor:
                        self._finish_task(member, 'failed', 'Observed floor differs from the active goal')
                        message, linear, angular = Twist(), 0., 0.
                except FloorUnavailable as exc:
                    message, linear, angular = Twist(), 0., 0.
                    member.reason = str(exc)
            member.publisher.publish(message)
            member.output = (linear, angular)
        if now - self.last_status >= .2:
            self.last_status = now
            rows = []
            for member in self.members.values():
                estimate = self._neighbor(member)
                try:
                    navigation_floor, map_ready = self._observed_floor(member, now), True
                except FloorUnavailable:
                    navigation_floor, map_ready = None, False
                def age(stamp):
                    return round(now - stamp, 3) if math.isfinite(stamp) else None
                rows.append(dict(id=member.name, model=member.config['model'], mode=member.mode, reason=member.reason,
                    included=member.included, ready=fresh[member.name] and self._cargo_ready(member),
                    cargo=member.cargo_status if member.config.get('cargo_config') else None,
                    limits=dict(linear=member.config['max_linear'], angular=member.config['max_angular']),
                    navigation_ready=self.session['navigation'] and map_ready and self._nav_ready(member, now),
                    navigation_floor=navigation_floor,
                    estimate=dict(x=estimate.x, y=estimate.y, yaw=estimate.yaw) if estimate else None,
                    estimate_source=('AMCL transform + wheel feedback' if math.isfinite(member.localization_at) else 'waiting for AMCL; wheel feedback + spawn anchor')
                        if self.session['navigation'] else 'wheel feedback + spawn/reset anchor',
                    truth=self._truth_row(member), command=dict(linear=member.output[0], angular=member.output[1]),
                    wheel_twist=dict(linear=member.odom.twist.twist.linear.x, angular=member.odom.twist.twist.angular.z) if member.odom else None,
                    ages=dict(odom=age(member.odom_at), truth=age(member.truth_at), scan=age(member.scan_at),
                              amcl=age(member.estimate_at), localization_tf=age(member.localization_at)),
                    message_counts=member.message_counts, task=member.task, goal=member.goal,
                    active_source=member.active_item['source'] if member.active_item else '',
                    nav2_pending=member.sending or member.handle is not None, cancel_pending=member.cancel_pending,
                    queued=len(member.queue),
                    queued_tasks=[dict(task=item['task'], goal=item['goal'], source=item['source']) for item in member.queue],
                    zone_wait=next((item['zone_wait'] for item in member.queue if item.get('zone_wait')), None),
                    swarm_state=member.swarm_info if member.mode == 'swarm' else None,
                    # -inf means closer than the lidar minimum; the scan guard treats it as contact.
                    scan_too_close_rays=sum(1 for v in member.scan.ranges if v == -math.inf) if member.scan else None,
                    queue_paused=member.queue_paused,
                    settled_spawn_recorded=member.spawn_pose is not None,
                    reset_pose=[member.spawn_pose.position.x,member.spawn_pose.position.y,yaw(member.spawn_pose.orientation)] if member.spawn_pose else None,
                    radius_m=member.config['radius'],battery=None,charging=None,
                    contact=contact_state(member, now)))
            data = dict(schema_version=1, session_id=self.session_id, map=self.session['map'], backend='gazebo',
                        navigation=self.session['navigation'], directory=self.session['directory'],
                        sim_time=self.last_clock, clock_age=round(now - self.clock_at, 3) if math.isfinite(self.clock_at) else None,
                        operator_id=self.operator, operator_fresh=now - self.heartbeat_at < .8, members=rows,
                        swarm=dict({k: v for k, v in self.swarm.items() if k != 'local'}, distributed=bool(self.swarm['local'])) if self.swarm else None,
                        last_rejection=self.last_rejection,
                        traffic=dict(serial=self.serial_traffic, policy='One autonomous route at a time; queued work waits for measured settling' if self.serial_traffic else 'Concurrent routes with local scan/separation guards'),
                        task_history=list(self.history.rows),
                        contacts=dict(active=[m.name for m in self.members.values() if m.contact_peer],
                                      events=[dict(kind=e['kind'], member_a=e.get('member_a'), member_b=e.get('member_b'),
                                                   yielding=e.get('yielding'), priority=e.get('priority'),
                                                   proceeding=e.get('proceeding'),
                                                   distance_m=e.get('distance_m'), margin_m=e.get('margin_m'),
                                                   attempt=e.get('attempt'), cycle=e.get('cycle'),
                                                   wall=round(e['now'], 3)) for e in self._contact_events][-32:]),
                        lost_members=sorted(self.lost_members),
                        sensed_coverage=(dict(self.sensed['map'].state(), targets=self.sensed['targets'],
                            goal_fraction=self.sensed['goal_fraction'], loss_policy=self.sensed['loss_policy'],
                            goals=self.sensed['goals'], skipped=len(self.sensed['skipped']), finished=self.sensed['finished'])
                            if self.sensed else None),
                        swarm_loss_policy=self.swarm['loss_policy'] if self.swarm else None,
                        zones=dict(declared=[z.describe() for z in self.zones.zones.values()] if self.zones else [],
                                   **self.zone_state,
                                   policy='One member per single-lane passage, door sweep and dock; others hold %.1f m before entry' % (
                                       self.zones.stop_distance if self.zones else 0.)),
                        scope='Experimental shared-world runtime; contact and mission qualification pending')
            self._state_pub.publish(String(data=json.dumps(data, allow_nan=False)))

    def close(self):
        self._stop_all('Fleet controller shutdown')
        self._journal.close()


def main(args=None):
    from robot_lab_utils.process_lifetime import exit_with_parent
    exit_with_parent()
    rclpy.init(args=args)
    node = FleetController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
