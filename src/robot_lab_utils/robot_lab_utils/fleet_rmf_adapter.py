#!/usr/bin/python3 -s
"""Humble Open-RMF RobotCommandHandle -> actual shared-world Nav2 missions.

Uses the official Apache-2.0 Open-RMF Python API (fleet_adapter_template,
humble). Declared facility sessions add physical door/lift feedback and docking.
Energy accounting is enabled only when every member's source carries an
actuator-power calibration (fleet_energy_calibration); the robot's modeled
state of charge then reaches RMF only while it is observation-backed.
"""
import argparse
from datetime import timedelta
import json
import math
from pathlib import Path
from queue import SimpleQueue
import threading
import time
import uuid

import numpy as np
if int(np.__version__.split('.')[0]) >= 2:
    raise RuntimeError('Humble Open-RMF Eigen bindings require system NumPy 1.x; run /usr/bin/python3 -s, as the installed executable does')
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

import rmf_adapter as adpt
import rmf_adapter.battery as battery
import rmf_adapter.geometry as geometry
import rmf_adapter.graph as graph
import rmf_adapter.plan as plan
import rmf_adapter.vehicletraits as traits

from robot_lab_utils.fleet_missions import rmf_navigation_graph
from robot_lab_utils.fleet_facility_graph import facility_graph, install_lanes
from robot_lab_utils.fleet_building_graph import building_graph
from robot_lab_utils.fleet_landing_gate import leading_reached
from robot_lab_utils.fleet_session import SpawnGrid


class Robot(adpt.RobotCommandHandle):
    def __init__(self, owner, name):
        super().__init__()
        self.owner, self.name = owner, name
        self.update = None
        self.lock = threading.RLock()
        self.request = None
        self.dock_request = None
        self.sequence = 0
        self.position = None          # last observed (x, y, yaw) estimate

    def follow_new_path(self, waypoints, next_arrival_estimator, path_finished_callback):
        with self.lock:
            if not self.owner.enabled:
                return  # A late negotiation cannot reacquire disabled ownership.
            self.sequence += 1
            self.dock_request = None
            if not 1 <= len(waypoints) <= 64:
                if self.update:
                    self.update.log_error('Robot Lab requires a path of 1–64 waypoints')
                return
            positions = [list(map(float, wp.position)) for wp in waypoints]
            floors = [self.owner.waypoint_floors.get(wp.graph_index) for wp in waypoints]
            known_floors = {floor for floor in floors if floor is not None}
            # RMF can add an interpolated start or heading waypoint without
            # a graph index. Keep it on the route's declared floor.
            route_floor = next(iter(known_floors)) if len(known_floors) == 1 else None
            request_id = 'rmf-' + uuid.uuid4().hex
            self.request = dict(id=request_id, positions=positions, arrived=set(),
                estimator=next_arrival_estimator, finished=path_finished_callback, sequence=self.sequence,
                acknowledged=False, failed=False, sent=False, accepted_at=time.monotonic(),
                departures=[max(0.,waypoints[max(0,index-1)].time.timestamp()) for index in range(len(positions))])
            # A replanned path starts where the robot stands (fleet_landing_gate.leading_reached).
            keep = {index for index, wp in enumerate(waypoints) if wp.graph_index in self.owner.lift_turns}
            reached = leading_reached(positions, floors, self.position, self.owner.robot_floors.get(self.name), keep)
            self.request['arrived'].update('start-at-current-position-%d' % index for index in range(reached))
            goals = []
            for index, (waypoint, p) in enumerate(zip(waypoints, positions)):
                if index < reached:
                    continue
                goal = dict(x=p[0], y=p[1], yaw=p[2], timeout=180.,
                            not_before=self.request['departures'][index])
                floor = floors[index] or route_floor
                if floor is not None:
                    goal['floor'] = floor
                turn = self.owner.lift_turns.get(waypoint.graph_index)
                if turn:
                    marker, floor, heading = turn
                    if abs(math.remainder(p[2]-heading, 2*math.pi)) < .001:
                        goal[marker] = floor
                goals.append(goal)
            self.owner.pending.put((self.name, self.sequence, dict(op='route', targets=[self.name],
                                                                  request_id=request_id, goals=goals)))

    def stop(self):
        with self.lock:
            self.sequence += 1
            self.request = None
            self.dock_request = None
            self.owner.pending.put((self.name, self.sequence, dict(op='stop', targets=[self.name])))

    def dock(self, dock_name, docking_finished_callback):
        self.stop()
        if not self.owner.session.get('infrastructure_file'):
            if self.update:self.update.log_error('Selected world has no physical docking adapter: '+str(dock_name))
            return
        with self.lock:
            identity=uuid.uuid4().hex
            self.dock_request=dict(id=identity,dock=dock_name,finished=docking_finished_callback)
            self.owner.pending.put((self.name,self.sequence,dict(op='infrastructure_dock',robot=self.name,dock=dock_name,request_id=identity)))

    def observe(self, row, outcomes):
        position = row.get('estimate')
        if not self.update or not row.get('ready') or not position:
            return
        p = [position[k] for k in ('x', 'y', 'yaw')]
        self.position = p
        # Humble's update_position binding takes Start sets. Use tight merge
        # bounds and retain actual XY on lanes; a one-metre waypoint snap can
        # place two distinct bodies on the same holding node.
        current_map = self.owner.map_for(self.name)
        if current_map is None:
            return
        starts = plan.compute_plan_starts(self.owner.graph, current_map, p,
                                         self.owner.adapter.now(), .15, .35)
        if starts:
            self.update.update_position(starts)
        else:
            self.update.update_lost_position(current_map, np.array(p), .15, .35)
        with self.lock:
            request = self.request
            if request is None or request['failed']:
                return
            source = 'route:' + request['id']
            matching = [o for o in outcomes if o['source'] == source]
            waiting = [o for o in row.get('queued_tasks', []) if o['source'] == source]
            request['acknowledged'] |= bool(matching or waiting or row.get('active_source') == source)
            if waiting and row.get('queue_paused'):
                request['failed'] = True
                self.update.log_error('Fleet recovery paused the route; requesting a new RMF plan from actual position')
                self.update.replan()
                return
            for outcome in matching:
                if outcome['state'] != 'succeeded':
                    request['failed'] = True
                    self.update.log_error('Robot Lab task ended: ' + outcome['reason'])
                    self.update.replan()
                    return
                request['arrived'].add(outcome['task'])
            index = len(request['arrived'])
            if index >= len(request['positions']):
                callback = request['finished']
                self.request = None
                callback()  # Only after every real Nav2 + measured-settle result.
            elif request['acknowledged']:
                target = request['positions'][index]
                wait = max(0.,request['departures'][index]-self.owner.adapter.now().timestamp())
                request['estimator'](index, timedelta(seconds=wait+math.hypot(p[0] - target[0], p[1] - target[1]) / .15))
            elif request['sent'] and time.monotonic() - request['accepted_at'] > 10.:
                request['failed'] = True
                self.update.log_error('No actual fleet acknowledgement for the RMF route')
                self.update.replan()


class RmfBridge(Node):
    def __init__(self, session, adapter, nav_graph, fleet, vertices):
        super().__init__('robot_lab_rmf_bridge')
        self.session, self.adapter, self.graph, self.fleet = session, adapter, nav_graph, fleet
        self.vertices = vertices
        self.waypoint_floors = {v['graph_index']: v['floor'] for v in vertices if 'floor' in v}
        self.lift_turns = {vertex['graph_index']: (marker, vertex['floor'], vertex[heading])
                           for vertex in vertices
                           for heading, marker in (('exit_heading', 'cabin_turn_floor'),
                                                   ('boarding_heading', 'approach_turn_floor'))
                           if heading in vertex}
        self.level_graph = any('floor' in vertex for vertex in vertices)
        self.robot_floors = {}
        self.floor_at = -math.inf
        self.authorization_epoch = ''
        self.enabled_at = 0.
        self.operator = 'rmf-' + uuid.uuid4().hex
        self.enabled = False
        self.traffic_requested = False
        self.runtime = None
        self.runtime_at = -math.inf
        self.pending = SimpleQueue()
        self.robots = {}
        self.energy_calibration = None
        self.battery = {}
        self.command = self.create_publisher(String, '/fleet/command', 10)
        self.heartbeat = self.create_publisher(String, '/fleet/operator_heartbeat', 10)
        self.status = self.create_publisher(String, '/fleet/rmf/state', 10)
        self.infrastructure_command=self.create_publisher(String,'/fleet/infrastructure/command',10)
        self.create_subscription(String,'/fleet/infrastructure/state',self.observe_infrastructure,10)
        self.create_subscription(String, '/fleet/state', self.observe, 10)
        self.create_subscription(String, '/fleet/command', self.stop_notice, 10)
        self.create_subscription(String, '/fleet/rmf/control', self.control, 10)
        self.create_timer(.2, self.tick)

    def observe_infrastructure(self,msg):
        try:
            state=json.loads(msg.data)
            if not isinstance(state, dict):return
            if state.get('session_id')!=Path(self.session['directory']).name or not state.get('ready'):return
            stopped_at=state.get('rmf_stopped_at')
            if self.enabled and isinstance(stopped_at,(int,float)) and self.enabled_at<=stopped_at:
                self.send(dict(op='all_stop',targets=[]))
                self.enabled=False
                for robot in self.robots.values():robot.stop()
                self.get_logger().warning('Facility Stop/loss invalidated RMF ownership; explicit Give RMF control is required')
            self.robot_floors = state.get('robot_floors', {})
            for name, energy in (state.get('energy') or {}).items():
                fraction = energy.get('fraction') if self.energy_calibration else None
                self.battery[name] = dict(fraction=fraction, reason=energy.get('reason') if self.energy_calibration
                                          else 'RMF energy accounting disabled: no qualified actuator-power calibration')
                robot = self.robots.get(name)
                if fraction is not None and robot and robot.update:
                    robot.update.update_battery_soc(max(0., min(1., float(fraction))))
            self.floor_at = time.monotonic()
            for name,robot in self.robots.items():
                callback=None
                with robot.lock:
                    request=robot.dock_request;actual=state.get('docking',{}).get(name,{})
                    if request and actual.get('request_id')==request['id'] and actual.get('docked'):
                        callback=request['finished'];robot.dock_request=None
                if callback:callback() # Actual independent body settling, never a sent goal or nominal dock flag.
        except (ValueError,KeyError,TypeError):return

    def map_for(self, name):
        if not self.level_graph:
            return self.session['map']
        if time.monotonic() - self.floor_at > 1.:
            return None
        floor = self.robot_floors.get(name)
        return floor if floor in {v['floor'] for v in self.vertices} else None

    def stop_notice(self, msg):
        try:
            data=json.loads(msg.data)
            if not isinstance(data, dict):return
            if data.get('session_id') == Path(self.session['directory']).name and data.get('op') == 'all_stop':
                self.enabled = False
                for robot in self.robots.values():
                    robot.stop()
        except (ValueError, KeyError, TypeError):pass

    def send(self, command):
        self.command.publish(String(data=json.dumps(dict(session_id=Path(self.session['directory']).name,
            operator_id=self.operator, **command), allow_nan=False)))

    def control(self, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):return
            if data.get('session_id') != Path(self.session['directory']).name:
                return
            if data['op'] == 'enable':
                self.enabled = True
                self.authorization_epoch = uuid.uuid4().hex
                self.enabled_at = time.monotonic()
                self.traffic_requested = False
            elif data['op'] == 'disable':
                self.send(dict(op='all_stop', targets=[]))
                self.enabled = False
                for robot in self.robots.values():
                    robot.stop()
            elif data['op'] == 'patrol':
                if not self.enabled or data['robot'] not in self.robots:
                    raise ValueError('Enable RMF and select an initialized robot')
                targets = data['waypoints'] if 'waypoints' in data else [data['waypoint']]
                selectable = {v['name'] for v in self.vertices if v.get('selectable', True)}
                if (not isinstance(targets, list) or not 1 <= len(targets) <= 16
                        or any(not isinstance(target, str) or target not in selectable for target in targets)):
                    raise ValueError('Choose 1–16 destinations from the actual generated graph')
                robot = self.robots[data['robot']]
                if not robot.update:
                    raise ValueError('Robot RMF update handle is not ready')
                robot.update.submit_direct_request(dict(category='patrol', description=dict(places=targets, rounds=1)),
                    'gui-' + uuid.uuid4().hex, lambda response: self.get_logger().info('RMF task response: ' + json.dumps(response)))
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning('RMF request rejected: ' + str(exc))

    def observe(self, msg):
        try:
            state = json.loads(msg.data)
            if state['session_id'] != Path(self.session['directory']).name:
                return
            self.runtime, self.runtime_at = state, time.monotonic()
            for row in state['members']:
                if row['id'] not in self.robots and row.get('ready') and row.get('estimate'):
                    p = [row['estimate'][k] for k in ('x', 'y', 'yaw')]
                    current_map = self.map_for(row['id'])
                    if current_map is None:
                        continue
                    starts = plan.compute_plan_starts(self.graph, current_map, p, self.adapter.now(), .15, .35)
                    if not starts:
                        continue
                    robot = Robot(self, row['id'])
                    self.robots[row['id']] = robot
                    self.fleet.add_robot(robot, row['id'], self.profile, starts,
                                         lambda update, r=robot: setattr(r, 'update', update))
                robot = self.robots.get(row['id'])
                if robot:
                    robot.observe(row, state.get('task_history', []))
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning('RMF state rejected: ' + str(exc))

    def tick(self):
        if self.enabled and time.monotonic() - self.runtime_at > 1.:
            self.send(dict(op='all_stop', targets=[]))
            self.enabled = False
            for robot in self.robots.values():
                robot.stop()
        if self.enabled:
            self.heartbeat.publish(String(data=json.dumps(dict(session_id=Path(self.session['directory']).name,
                                                               operator_id=self.operator))))
        if self.enabled and self.runtime and self.runtime['operator_id'] == self.operator:
            if self.runtime.get('traffic',{}).get('serial',True):
                if not self.traffic_requested and all(not m.get('nav2_pending') and not m.get('cancel_pending')
                        and m['mode'] in ('idle','waiting') for m in self.runtime['members']):
                    self.send(dict(op='traffic',targets=[],serial=False))
                    self.traffic_requested = True
            while not self.pending.empty() and not self.runtime.get('traffic',{}).get('serial',True):
                name, sequence, command = self.pending.get()
                robot = self.robots[name]
                with robot.lock:
                    if sequence == robot.sequence:
                        if command['op']=='infrastructure_dock':
                            self.infrastructure_command.publish(String(data=json.dumps(dict(session_id=Path(self.session['directory']).name,
                                operator_id=self.operator,**dict(command,op='dock')))))
                        else:self.send(command)
                        if robot.request:
                            robot.request['sent'] = True
                            robot.request['accepted_at'] = time.monotonic()
        routes = {}
        for name, robot in self.robots.items():
            with robot.lock:
                request = robot.request
                routes[name] = (dict(id=request['id'], acknowledged=request['acknowledged'],
                    failed=request['failed'], arrived=len(request['arrived']),
                    total=len(request['positions']), positions=request['positions']) if request else None)
        self.status.publish(String(data=json.dumps(dict(enabled=self.enabled,
            session_id=Path(self.session['directory']).name, operator_id=self.operator,
            robots=list(self.robots), waypoints=self.vertices, routes=routes, battery=self.battery or None,
            energy_calibration=self.energy_calibration,
            infrastructure=bool(self.session.get('infrastructure_file')),
            robot_floors=self.robot_floors, levels=sorted({v['floor'] for v in self.vertices if 'floor' in v}),
            authorization_epoch=self.authorization_epoch, enabled_at=self.enabled_at,
            scope='Actual Open-RMF adapter; declared facility adds physical door/lift protocol and independently observed docking; energy accounting '+('from the simulated-drivetrain calibration' if self.energy_calibration else 'disabled')+'; mission qualification separate'), allow_nan=False)))


def main(args=None):
    from robot_lab_utils.process_lifetime import exit_with_parent
    exit_with_parent()
    rclpy.init(args=args)
    parser = argparse.ArgumentParser()
    parser.add_argument('--session', required=True)
    options = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    session = json.loads(Path(options.session).read_text())
    radius = max(m['radius'] for m in session['members'])
    profile = traits.Profile(geometry.make_final_convex_circle(radius), geometry.make_final_convex_circle(radius + .15))
    vehicle = traits.VehicleTraits(traits.Limits(.25, .3), traits.Limits(.6, .8), profile)
    occupancy = SpawnGrid(session['map_yaml'])
    import yaml
    infra_config = yaml.safe_load(Path(session['infrastructure_file']).read_text()) if session.get('infrastructure_file') else {}
    building = None
    if session.get('floor_maps') and infra_config.get('transport'):
        building, vertices = building_graph(session, infra_config)
        building_file = Path(session['directory']) / 'rmf-building.yaml'
        building_file.write_text(yaml.safe_dump(building, sort_keys=False))
        data = dict(vertices=vertices, levels=building['levels'], native_parser=True,
                    scope='Clearance-derived native RMF building graph with real lift-session events; mission scope is separate')
    else:
        data = rmf_navigation_graph(occupancy, session['members'])
        if infra_config:
            data = facility_graph(data, occupancy, session['members'], infra_config)
    (Path(session['directory']) / 'rmf-graph.json').write_text(json.dumps(data, indent=2) + '\n')
    adpt.init_rclcpp()
    adapter = adpt.Adapter.make('robot_lab_rmf_adapter')
    if not adapter:
        raise RuntimeError('Open-RMF schedule must be running before the fleet adapter')
    adapter.node.use_sim_time()
    if building is not None:
        graph_value = graph.parse_graph(str(building_file), vehicle)
        for vertex in data['vertices']:
            vertex['graph_index'] = graph_value.find_waypoint(vertex['name']).index
    else:
        graph_value = graph.Graph()
        for v in data['vertices']:
            wp = graph_value.add_waypoint(session['map'], np.array([v['x'], v['y']]))
            wp.holding_point = v.get('holding', True)
            if v.get('dock') or (not any(x.get('dock') for x in data['vertices']) and v['name'] == 'p0'):
                wp.charger = True
            graph_value.add_key(v['name'], wp.index)
        install_lanes(graph_value, data, graph.lane)
    adapter.start()
    fleet = adapter.add_fleet('robot_lab', vehicle, graph_value)
    fleet.fleet_state_publish_period(None)
    fleet.fleet_state_topic_publish_period(None)
    from robot_lab_utils.fleet_energy_calibration import fleet_calibration, rmf_systems
    calibration = fleet_calibration(session, infra_config)
    if calibration:
        energy = infra_config['energy']
        battery_system, motion, ambient, tool = rmf_systems(battery, energy, calibration)
        planned = fleet.set_task_planner_params(battery_system, motion, ambient, tool,
            float(energy.get('recharge_threshold', .2)), 1., True, 'nothing')
    else:
        # Required RMF API cost objects are nominal and explicitly unused for
        # energy accounting. Do not publish the library's default battery values.
        power = battery.PowerSystem.make(1.)
        nominal_battery = battery.BatterySystem.make(24., 1., 1.)
        motion = battery.SimpleMotionPowerSink(nominal_battery, battery.MechanicalSystem.make(1., 1., .1))
        device = battery.SimpleDevicePowerSink(nominal_battery, power)
        planned = fleet.set_task_planner_params(nominal_battery, motion, device, device, 0., 1., False, 'nothing')
    if not planned:
        raise RuntimeError('Open-RMF task planner initialization failed')
    def consider_patrol(description):
        # Humble's binding takes one JSON argument and returns Confirmation;
        # newer callback examples with a second argument abort this C++ ABI.
        confirmation = adpt.fleet_update_handle.Confirmation()
        confirmation.accept()
        return confirmation
    fleet.consider_patrol_requests(consider_patrol)
    bridge = RmfBridge(session, adapter, graph_value, fleet, data['vertices'])
    bridge.profile = profile
    bridge.energy_calibration = calibration
    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            bridge.send(dict(op='all_stop', targets=[]))
        adapter.stop()
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
