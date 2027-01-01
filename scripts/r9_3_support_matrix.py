#!/usr/bin/env python3
"""Build scoped support rows from hashed measurements and gates from the ledger.

Historical October 1 reports are preserved. A short successful screen is
partial support, not full mission qualification. Unindexed cells are untested.
"""
import argparse
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from enum import Enum
import hashlib
import json
import math
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]


class SupportLevel(str, Enum):
    FULLY_SUPPORTED = 'fully_supported'
    PARTIALLY_SUPPORTED = 'partially_supported'
    EXPERIMENTAL = 'experimental'
    UNSUPPORTED = 'unsupported'
    NOT_TESTED = 'not_tested'


class EvidenceLevel(str, Enum):
    RUNTIME_EVIDENCE = 'runtime_evidence'
    STATIC_CHECK = 'static_check'
    CATALOG_ONLY = 'catalog_only'
    NONE = 'none'


class ReleaseStatus(str, Enum):
    READY = 'ready'
    CONDITIONAL = 'conditional'
    BLOCKED = 'blocked'
    DEFERRED = 'deferred'


@dataclass
class SupportCell:
    robot_id: str
    environment_id: str
    simulator: str
    task_type: str
    support_level: SupportLevel = SupportLevel.NOT_TESTED
    evidence_level: EvidenceLevel = EvidenceLevel.NONE
    last_tested: str = ''
    revision: str = ''
    test_result: str = 'not_tested'
    artifacts: list = field(default_factory=list)
    limitations: list = field(default_factory=list)
    notes: str = ''
    steering_mode: str = ''
    round_runs: int = 0
    round_passed: int = 0

    def to_dict(self):
        return asdict(self)


@dataclass
class ReleaseGate:
    condition: str
    status: ReleaseStatus = ReleaseStatus.BLOCKED
    required_for: list = field(default_factory=list)
    blocking_issues: list = field(default_factory=list)
    evidence_required: list = field(default_factory=list)
    decision: str = ''

    def to_dict(self):
        return asdict(self)


def round_of(record):
    """The repeats of one cell measured together: same date, revision and folder,
    or the same named round where each repeat wrote its own folder."""
    return record.get('date'),record.get('revision'),record.get('round') or str(Path(record['report']).parent)


def flatten_tasks(tasks):
    result = {}
    for key,task in tasks.items():
        if isinstance(task,dict):
            result[key] = task
            result.update(flatten_tasks(task.get('tasks',{})))
    return result


def finite(value):
    return isinstance(value,(int,float)) and not isinstance(value,bool) and math.isfinite(value)


def valid_position(value):
    return isinstance(value,list) and len(value)==3 and all(finite(v) for v in value)


def measured_result(report,kind):
    """Recompute declared screen checks; never accept a bare PASS marker."""
    if kind == 'skid_drive_screen':
        # The named Husky lab kit has a different motor/sensor envelope from
        # TurtleBot3/4. Body turning must include a drift bound: a high yaw
        # rate while crawling in a circle was a real failed Isaac trial.
        phases, sensors = report.get('phases', {}), report.get('sensors', {})
        def bounded(phase, key, lo, hi):
            value = phases.get(phase, {}).get(key)
            return finite(value) and lo < value < hi
        def displacement(phase, limit):
            values = [phases.get(phase, {}).get(key) for key in ('dx', 'dy')]
            return all(finite(v) for v in values) and math.hypot(*values) < limit
        height = report.get('body_height_m', {})
        lo, hi = height.get('minimum'), height.get('maximum')
        passed = (report.get('robot') == 'asset_husky'
            and report.get('launch_returncode') == report.get('first_launch_returncode') == 0
            and report.get('neutral_commands') == 0 and report.get('silence_commands') in (0, 1)
            and report.get('body_samples', 0) > 50 and report.get('joint_samples', 0) > 30
            and bounded('forward', 'tail_vx', .2, .56)
            and bounded('reverse', 'tail_vx', -.56, -.2)
            and bounded('left_turn', 'tail_wz', .5, 1.4)
            and bounded('right_turn', 'tail_wz', -1.4, -.5)
            and bounded('left_turn', 'tail_vx', -.12, .12)
            and bounded('right_turn', 'tail_vx', -.12, .12)
            and displacement('left_turn', .35) and displacement('right_turn', .35)
            and displacement('armed_neutral', .02)
            and bounded('armed_neutral', 'yaw_change', -.05, .05)
            and finite(lo) and finite(hi) and -.25 <= lo <= hi <= .75 and hi-lo < .25
            and finite(report.get('max_body_tilt_rad')) and 0 <= report['max_body_tilt_rad'] < .3
            and finite(report.get('relaunch_reset', {}).get('error_m'))
            and 0 <= report['relaunch_reset']['error_m'] < .04)
        for label in ('forward_stop', 'reverse_stop', 'left_turn_stop', 'right_turn_stop', 'publisher_loss'):
            passed = passed and bounded(label, 'tail_vx', -.025, .025) and bounded(label, 'tail_wz', -.05, .05)
        for wheel in ('front_left_wheel_joint', 'rear_left_wheel_joint', 'front_right_wheel_joint', 'rear_right_wheel_joint'):
            data = report.get('wheel_feedback', {}).get(wheel, {})
            low, high = data.get('minimum'), data.get('maximum')
            passed = passed and finite(low) and finite(high) and high-low > .1 and data.get('samples', 0) > 30
        scan, depth, info = (sensors.get(key, {}) for key in ('last_scan', 'last_depth', 'camera_info'))
        calibration = info.get('k', [])
        fx = 160/math.tan(1.0471975512/2)
        passed = (passed and all(sensors.get(key, 0) >= 5 for key in ('scan_messages', 'depth_messages', 'camera_info_messages'))
            and scan.get('frame') == 'lab_laser_link' and scan.get('samples') == 360
            and finite(scan.get('minimum')) and abs(scan['minimum']-.1) < 1e-5
            and finite(scan.get('maximum')) and abs(scan['maximum']-12) < 1e-5
            and scan.get('finite', 0) > 30
            and depth.get('frame') == info.get('frame') == 'oakd_rgb_camera_optical_frame'
            and depth.get('width') == info.get('width') == 320
            and depth.get('height') == info.get('height') == 240
            and depth.get('finite_positive', 0) > 100 and len(calibration) == 9
            and finite(calibration[0]) and abs(calibration[0]-fx) < .01
            and finite(calibration[4]) and abs(calibration[4]-fx) < .01)
        for name, expected in (('lab_laser_link', [.3, 0., .4]), ('oakd_rgb_camera_optical_frame', [.35, 0., .45])):
            actual = sensors.get('frames', {}).get(name, {}).get('position_m')
            passed = passed and valid_position(actual) and math.dist(actual, expected) < 1e-5
        return bool(passed)
    if kind == 'arm_cartesian_screen':
        sys.path.insert(0, str(ROOT/'src/robot_lab_utils'))
        from robot_lab_utils.asset_support import panda_planning_acceptance
        return panda_planning_acceptance(report)
    if kind in ('drive_sensor_screen', 'drive_lidar_screen'):
        phases, sensors = report.get('phases', {}), report.get('sensors', {})
        def bounded(phase, key, lo, hi):
            value = phases.get(phase, {}).get(key)
            return finite(value) and lo < value < hi
        passed = (report.get('launch_returncode') == 0 and report.get('neutral_commands') == 0
            and report.get('silence_commands') in (0, 1) and report.get('body_samples', 0) > 50
            and report.get('joint_samples', 0) > 30
            and bounded('forward', 'tail_vx', .15, .36)
            and bounded('reverse', 'tail_vx', -.36, -.15)
            and bounded('left_turn', 'tail_wz', .5, 1.45)
            and bounded('right_turn', 'tail_wz', -1.45, -.5))
        for label in ('forward_stop', 'reverse_stop', 'left_turn_stop', 'right_turn_stop', 'publisher_loss'):
            passed = passed and bounded(label, 'tail_vx', -.025, .025) and bounded(label, 'tail_wz', -.05, .05)
        if kind == 'drive_lidar_screen':
            # TurtleBot3's pinned simulation cameras are RGB-only. This screen
            # validates its actual LDS geometry and wheel feedback; it must
            # neither borrow TurtleBot4's RGB-D proof nor invent a depth stream.
            scan = sensors.get('last_scan', {})
            neutral = phases.get('armed_neutral', {})
            passed = (passed and sensors.get('scan_messages', 0) >= 5
                and scan.get('frame') == 'base_scan' and scan.get('samples') == 360
                and finite(scan.get('range_min')) and abs(scan['range_min']-.12) < 1e-6
                and finite(scan.get('range_max')) and abs(scan['range_max']-3.5) < 1e-6
                and sensors.get('max_finite_scan_points', 0) > 30
                and sensors.get('depth_messages') == sensors.get('camera_info_messages') == 0
                and finite(neutral.get('dx')) and finite(neutral.get('dy'))
                and math.hypot(neutral['dx'], neutral['dy']) < .02
                and bounded('armed_neutral', 'yaw', -.05, .05)
                and finite(report.get('max_body_tilt_rad')) and 0 <= report['max_body_tilt_rad'] < .3)
            ranges = report.get('joint_position_ranges', {})
            for wheel in ('wheel_left_joint', 'wheel_right_joint'):
                extent = ranges.get(wheel)
                passed = (passed and wheel in report.get('joint_names', [])
                          and finite(extent) and extent > .1)
            for name in ('base_scan', 'imu_link'):
                frame = sensors.get('mounted_frames', {}).get(name, {})
                actual, expected = frame.get('position'), frame.get('expected_position')
                passed = (passed and valid_position(actual) and valid_position(expected)
                          and math.dist(actual, expected) < 1e-5)
            return bool(passed)
        scan, depth, info = (sensors.get(key, {}) for key in ('last_scan', 'last_depth', 'camera_info'))
        fx = 160 / math.tan(1.047 / 2)
        calibration = info.get('k', [])
        passed = (passed and all(sensors.get(key, 0) >= 5 for key in
            ('scan_messages', 'depth_messages', 'camera_info_messages'))
            and scan.get('samples') == 640 and scan.get('frame') == 'rplidar_link'
            and finite(scan.get('range_min')) and abs(scan['range_min']-.164) < 1e-6
            and finite(scan.get('range_max')) and abs(scan['range_max']-12) < 1e-6
            and depth.get('frame') == info.get('frame') == 'oakd_rgb_camera_optical_frame'
            and depth.get('width') == info.get('width') == 320
            and depth.get('height') == info.get('height') == 240
            and depth.get('finite_positive', 0) > 100 and len(calibration) == 9
            and finite(calibration[0]) and abs(calibration[0]-fx) < .01
            and finite(calibration[4]) and abs(calibration[4]-fx) < .01
            and finite(sensors.get('depth_mean_change_m')) and sensors['depth_mean_change_m'] > .01)
        for name in ('rplidar_link', 'oakd_rgb_camera_optical_frame'):
            frame = sensors.get('mounted_frames', {}).get(name, {})
            actual, expected = frame.get('position'), frame.get('expected_position')
            passed = passed and valid_position(actual) and valid_position(expected) and math.dist(actual, expected) < 1e-5
        return bool(passed)
    if kind == 'navigation_screen':
        limits = report.get('acceptance',{}).get('limits',{})
        position,heading,age = (report.get(key) for key in (
            'final_error_truth_m','final_yaw_error_truth_deg','truth_age_wall_s'))
        passed = (report.get('outcome')=='succeeded' and report.get('settled_sim_second') is True
                  and finite(position) and finite(heading) and finite(age) and 0<=age<1
                  and finite(limits.get('position_m')) and 0<=position<=limits['position_m']
                  and finite(limits.get('yaw_deg')) and abs(heading)<=limits['yaw_deg'])
        route = report.get('route_acceptance')
        if route is not None:
            passed = passed and finite(route.get('min_swept_clearance_m')) and (
                route['min_swept_clearance_m']>=route['min_clearance_limit_m'])
            if 'straight_route_blocked' in route.get('checks',{}):
                passed = passed and finite(route.get('direct_route_clearance_m')) and route['direct_route_clearance_m']<0
        # New imported-world trials also check the vertical body trace. A
        # valid XY endpoint while falling through a missing floor is a failure.
        if 'body_height' in report:
            height = report['body_height']
            expected, low, high = (height.get(key) for key in
                                  ('expected_floor_m', 'minimum_m', 'maximum_m'))
            passed = (passed and all(finite(v) for v in (expected, low, high))
                      and expected-.25 <= low <= high <= expected+.75
                      and height.get('samples', 0) > 10)
        if 'gui_recording_completed' in report:
            passed = passed and report['gui_recording_completed'] is True
        return bool(passed)
    if kind == 'mission_screen':
        # scripts/sim_nav_mission.py: detour goal, cancel/stop, resume and a
        # near-obstacle goal, each judged against simulator truth.
        steps = report.get('steps', {})
        needed = ('cancel_a', 'resume_a', 'near_obstacle_b')
        if report.get('error') or not all(key in steps for key in needed):
            return False
        passed = report.get('passed') is True and all(steps[key].get('passed') is True for key in needed)
        for key in ('resume_a', 'near_obstacle_b'):
            error = steps[key].get('final_error_truth_m')
            passed = (passed and steps[key].get('outcome') == 'succeeded'
                      and finite(error) and 0 <= error <= .25)
        stop = steps['cancel_a'].get('stop_sim_s')
        return bool(passed and finite(stop) and 0 <= stop < 1.0)
    if kind == 'drive_screen':
        # scripts/sim_drive_check.py: truth-measured /cmd_vel phases.  The
        # screen passes when the robot moves forward at half to one and a half
        # times the commanded speed and comes to rest; a robot that is thrown
        # about fails.  Per-phase tracking is in the report.
        phases = {item.get('phase'): item for item in report.get('phases', [])}
        if report.get('error') or 'straight' not in phases or 'stop' not in phases:
            return False
        command = phases['straight'].get('command') or [0.0]
        straight, stop = phases['straight'].get('measured', {}), phases['stop'].get('measured', {})
        return bool(finite(straight.get('vx')) and finite(command[0]) and command[0] > 0
                    and .5*command[0] <= straight['vx'] <= 1.5*command[0]
                    and all(finite(stop.get(key)) and abs(stop[key]) < .05 for key in ('vx', 'vy'))
                    and finite(stop.get('wz')) and abs(stop['wz']) < .1)
    if kind == 'workflow_screen':
        checks,phases = report.get('checks',{}),report.get('phases',{})
        return (bool(checks) and all(value is True for value in checks.values())
                and report.get('truth_samples',0)>1 and report.get('clock_backward_jumps')==0
                and finite(phases.get('forward',{}).get('distance_m'))
                and phases['forward']['distance_m']>.25
                and finite(phases.get('reverse',{}).get('distance_m'))
                and phases['reverse']['distance_m']>.25
                and finite(report.get('localization_error_m')) and report['localization_error_m']<.25)
    if kind == 'flight_manual_screen':
        try:
            neutral, trace = report['neutral'], report['body_trace']
            # Takeoff climbs 3 m, or the lower rise a clear selected-world
            # check allowed under a ceiling (small_house, 2026-11-22).
            rise = 3.
            if 'takeoff_check' in report:
                check = report['takeoff_check']
                if check.get('state') != 'clear' or not finite(check.get('rise_m')) or not .8 <= check['rise_m'] <= 3.:
                    return False
                rise = check['rise_m']
            passed = (report.get('launch_returncode') == 0 and neutral['commands'] == 0
                and neutral['armed'] is False and finite(neutral['displacement_m'])
                and 0 <= neutral['displacement_m'] < .08
                and finite(report['takeoff_height_m']) and abs(report['takeoff_height_m']-rise) < .35
                and finite(report['publisher_loss_drift_m']) and 0 <= report['publisher_loss_drift_m'] < .2
                and finite(report['landing_height_error_m']) and 0 <= report['landing_height_error_m'] < .1
                and finite(report['rotor_max_rad_s']) and report['rotor_max_rad_s'] > 10
                and trace['samples'] > 100 and all(finite(trace[k]) for k in ('initial_z', 'min_z', 'max_z'))
                and trace['initial_z']-.1 <= trace['min_z'] <= trace['max_z'] <= trace['initial_z']+10.)
            directions = report['directions']
            if set(directions) != {'Forward', 'Reverse', 'Strafe L', 'Strafe R', 'Turn Left', 'Turn Right'}:
                return False
            for label, sign in (('Turn Left', 1), ('Turn Right', -1)):
                item = directions[label]
                passed = (passed and finite(item['yaw_rad']) and .25 < sign*item['yaw_rad'] < .85
                    and finite(item['net_xy_m']) and 0 <= item['net_xy_m'] < .25
                    and finite(item['command_max_yaw_rad_s']) and 0 < item['command_max_yaw_rad_s'] <= .300001)
            for label, axis, sign in (('Forward', 0, 1), ('Reverse', 0, -1), ('Strafe L', 1, 1), ('Strafe R', 1, -1)):
                travel = directions[label]['body_frame_travel_m']
                passed = (passed and len(travel) == 2 and all(finite(v) for v in travel)
                          and travel[axis]*sign > .3 and abs(travel[1-axis]) < .25)
            for label, sign in (('up', 1), ('down', -1)):
                height = report['altitude'][label]['height_change_m']
                passed = passed and finite(height) and .3 < sign*height < 1.6
            for item in list(directions.values())+list(report['altitude'].values()):
                stop = item['stop']
                passed = (passed and finite(stop['drift_m']) and 0 <= stop['drift_m'] < .2
                          and finite(stop['yaw_drift_rad']) and 0 <= stop['yaw_drift_rad'] < .06)
            return bool(passed)
        except (KeyError, TypeError, IndexError):
            return False
    if kind == 'flight_screen':
        phases = report.get('phases',{})
        idle,goal,drive = (phases.get(k,{}) for k in ('idle','goal','drive'))
        vectors = [idle.get('start_truth'),idle.get('end_truth'),phases.get('hover_truth'),
                   goal.get('target_enu'),goal.get('final_truth'),drive.get('start_truth'),
                   drive.get('stop_truth'),drive.get('held_truth'),phases.get('land_truth')]
        if not all(valid_position(p) for p in vectors):
            return False
        start,end,hover,target,arrived,moved,stopped,held,landed = vectors
        passed = (not report.get('error') and idle.get('state',{}).get('armed') is False
            and math.dist(start,end)<.08 and abs(hover[2]-start[2]-3)<.35
            and math.dist(target,arrived)<.25 and math.dist(moved[:2],stopped[:2])>1
            and math.dist(stopped,held)<.2 and abs(landed[2]-start[2])<.1
            and phases.get('land_state',{}).get('armed') is False
            and phases.get('land_state',{}).get('phase')=='idle'
            and finite(report.get('rotor_max_measured_rad_s')) and report['rotor_max_measured_rad_s']>10
            and report.get('truth_messages',0)>100 and finite(report.get('truth_age_wall_s'))
            and 0<=report['truth_age_wall_s']<1)
        if 'gui_altitude' in phases:
            for label,lo,hi in [('up',.5,1.6),('down',-1.6,-.5)]:
                event = phases['gui_altitude'].get(label,{})
                a,b,c = (event.get(k) for k in ('start_truth','stopped_truth','held_truth'))
                if not all(valid_position(p) for p in (a,b,c)):
                    return False
                passed = passed and lo<b[2]-a[2]<hi and math.dist(b,c)<.2
        return bool(passed)
    if kind == 'course_screen':
        # scripts/sim_car_course.py: every slalom gate and the parking bay
        # reached within their truth tolerances (parking also in heading),
        # with the footprint clear of every cone and box throughout.
        steps = report.get('steps', {})
        sections = [steps.get(name, {}) for name in ('slalom', 'parking')]
        return bool(not report.get('error') and report.get('passed') is True
                    and all(section.get('passed') is True and finite(section.get('min_footprint_clearance_m'))
                            and section['min_footprint_clearance_m'] > 0 for section in sections))
    if kind == 'calibration_screen':
        # scripts/r7_2_calibration_room_check.py / r7_2_calibration_check.py:
        # the chessboard pinhole fit agrees with the published camera model
        # (fx within 3 %, principal point within 1.5 px, RMS under 1 px).
        fit, info = report.get('script_calibration_pinhole', {}), report.get('camera_info', {})
        values = [fit.get(k) for k in ('fx', 'cx', 'cy', 'rms_px')] + [info.get(k) for k in ('fx', 'cx', 'cy')]
        if report.get('error') or not all(finite(v) for v in values):
            return False
        return bool(abs(fit['fx'] - info['fx']) <= .03 * info['fx']
                    and abs(fit['cx'] - info['cx']) <= 1.5 and abs(fit['cy'] - info['cy']) <= 1.5
                    and fit['rms_px'] < 1.0)
    if kind == 'command_loss_screen':
        # scripts/sim_drive_check.py --command-loss: the base drove, then came
        # to rest within a bounded coast after its commands stopped.
        loss = report.get('publisher_loss') or {}
        phases = report.get('phases', [])
        values = [loss.get(k) for k in ('coast_distance_m', 'tail_vx_mps', 'tail_wz_rps')]
        return bool(not report.get('error') and phases and all(p.get('measured') for p in phases)
                    and all(finite(v) for v in values) and 0 <= loss['coast_distance_m'] <= .35
                    and abs(loss['tail_vx_mps']) <= .02 and abs(loss['tail_wz_rps']) <= .05)
    if kind == 'articulation_screen':
        # scripts/qualify_molar_hri_gui.py: normal-GUI differential drive, the
        # lift and both coupled telescope stages to their source limits,
        # roller, Stop hold and the heartbeat watchdog, from actual joints.
        phases = report.get('phases', {})
        moved = [phases.get(name, {}).get('displacement') for name in ('forward', 'base_stop', 'extended_base_inhibit')]
        full, hold = report.get('full_range') or {}, report.get('stop_hold') or {}
        values = moved + [full.get(k) for k in ('lift', 'total_tip', 'coupling_error')] + [report.get('watchdog_roller_velocity')]
        return bool(report.get('passed') is True and report.get('launch_returncode') == 0
                    and all(finite(v) for v in values) and moved[0] > .15 and moved[1] < .03 and moved[2] < .03
                    and .64 < full['lift'] <= .69 and .26 < full['total_tip'] <= .30
                    and abs(full['coupling_error']) < .012
                    and hold and all(finite(v) and abs(v) < .015 for v in hold.values())
                    and abs(report['watchdog_roller_velocity']) < .1)
    if kind == 'cleaning_screen':
        return cleaning_screen(report)
    if kind == 'arm_repeat_screen':
        return arm_repeat_screen(report)
    if kind == 'mobile_fetch_screen':
        return mobile_fetch_screen(report)
    if kind == 'gait_terrain_screen':
        return gait_terrain_screen(report)
    raise ValueError(f'Unrecognized measured report kind: {kind}')


def _yaw(quaternion):
    w, x, y, z = quaternion
    return math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))


def pick_place_errors(result, symmetry=1):
    """(distance m, heading rad) between the planned and the final object pose
    after the hand retreated, by simulator truth; None for what the report does
    not record (a mobile fetch has no final heading). `symmetry` equal turns
    leave the object looking the same."""
    plan = result.get('plan') or {}
    last = next((s for s in reversed(result.get('stages') or []) if s.get('stage') == 'retreat'), {})
    poses = (last.get('final_pose'), plan.get('place_centre'))
    turns = (last.get('final_orientation'), plan.get('place_orientation'))
    placed = all(valid_position(p) for p in poses)
    turned = all(isinstance(q, list) and len(q) == 4 and all(finite(v) for v in q) for q in turns)
    return (math.dist(poses[0][:2], poses[1][:2]) if placed else None,
            abs(math.remainder(_yaw(turns[0]) - _yaw(turns[1]), 2*math.pi/symmetry)) if turned else None)


def arm_repeat_screen(report):
    """A fixed arm moves one object ten or more times in a row
    (arm_pick_place_repeat.py, or ten pairs of moves for
    arm_camera_pick_place_repeat.py). Every move must have passed in the node
    and rest within 1 cm and 5 degrees of its plan; a round object has no
    heading to judge. The errors come from the recorded poses, not from the
    script's own verdict."""
    rows = report.get('cycles', report.get('moves')) or []
    limit, turn, symmetry = report.get('max_error_m'), report.get('max_heading_deg'), report.get('symmetry', 1)
    if (len(rows) < (20 if 'moves' in report else 10) or not finite(limit) or not 0 < limit <= .01
            or turn is not None and not (finite(turn) and 0 < turn <= 5.) or symmetry not in (1, 2, 4)):
        return False
    for row in rows:
        result = row.get('result') or {}
        error, heading = pick_place_errors(result, symmetry)
        if (result.get('passed') is not True or result.get('object') != report.get('object') or error is None
                or error > limit or turn is not None and (heading is None or heading > math.radians(turn))
                or 'moves' in report and result.get('pose_source') != row.get('pose_source')):
            return False
    return True


def mobile_fetch_screen(report):
    """arm_pick_place_check.py: one fetch by a mobile manipulator. The node
    passed a fresh result, the object rests within 3 cm of its plan, stayed
    put while the robot withdrew, and a Nav2 transit really ran. With
    --probe-interlock the two interlocks must have held too: the base ignored
    a drive command while the arm moved (< 1 cm) and the arm refused a target
    while the base drove (< 0.01 rad)."""
    sys.path.insert(0, str(ROOT/'src/robot_lab_utils'))
    from robot_lab_utils.fetch_receipt import loaded_nav2_outcome, withdrawal_verified
    result, probe = report.get('result') or {}, report.get('interlock_probe')
    base, arm = (probe or {}).get('cmd_vel_during_arm_motion') or {}, (probe or {}).get('arm_target_during_carry') or {}
    error, _ = pick_place_errors(result)
    return bool(report.get('fresh_result') is True and result.get('passed') is True
                and result.get('mobile') is True and error is not None and error <= .03
                and withdrawal_verified(result)
                and (result.get('transit') != 'nav2' or loaded_nav2_outcome(result) is not None)
                and (probe is None or base.get('fresh') is True and base.get('base_inhibited') is True
                     and finite(base.get('peak_m')) and base['peak_m'] < .01
                     and arm.get('fresh') is True and arm.get('rejected')
                     and finite(arm.get('peak_rad')) and arm['peak_rad'] < .01))


def gait_terrain_screen(report):
    """terrain_probe.py: a walking gait crosses relief forward and turns
    both ways, each with at least half the commanded motion, tilts at most
    0.3 rad and then stands within 3 cm. A case that expects a refusal is a
    safety check, not a walk."""
    if report.get('expect') != 'walk' or report.get('reason') != 'completed':
        return False
    shares = {}
    for row in report.get('segments') or []:
        turning = row.get('segment') in ('left', 'right')
        moved, rate = row.get('turned_rad' if turning else 'along_m'), row.get('wz' if turning else 'vx')
        if not all(finite(v) for v in (moved, rate, row.get('seconds'))) or not rate*row['seconds']:
            return False
        shares[row['segment']] = min(moved/(rate*row['seconds']), shares.get(row['segment'], math.inf))
    return bool(all(shares.get(name, 0.) >= .5 for name in ('forward', 'left', 'right'))
                and finite(report.get('max_tilt_rad')) and report['max_tilt_rad'] <= .3
                and finite(report.get('held_drift_m')) and report['held_drift_m'] <= .03)


def cleaning_screen(report):
    """scripts/sim_vacuum_mission.sh: one robot-vacuum job judged from its
    record and the simulator-truth trail.  A cleaning job completes with at
    least 85 % of its reachable target cleaned; a mapping run completes with
    two or more rooms.  Either way the robot ends on its dock (truth within
    0.10 m and 10 degrees), its centre never comes within (radius - 2 cm) of
    a no-go polygon and no truth step crosses a virtual wall.  A job that
    mopped treats its carpet areas as no-go polygons (a wet mop stays off
    rugs).  A GUI-driven
    job (scripts/qualify_vacuum_gui.py) that was paused also needs the pause
    to hold the robot (truth drift < 3 cm, < 0.05 rad over 5 s) and Resume to
    move it again."""
    trail = [s['truth'] for s in report.get('trail') or [] if valid_position(s.get('truth'))]
    dock, final = report.get('dock'), report.get('final_truth')
    if report.get('error') or len(trail) < 10 or not valid_position(dock) or not valid_position(final):
        return False
    if report.get('mode') == 'explore':
        passed = report.get('result') == 'map complete' and len(report.get('rooms') or {}) >= 2
    else:
        passed = (report.get('result') == 'completed' and finite(report.get('coverage_pct'))
                  and report['coverage_pct'] >= 85.0)
    yaw = math.degrees(math.atan2(math.sin(final[2] - dock[2]), math.cos(final[2] - dock[2])))
    passed = (passed and report.get('final_state') in ('docked', 'charging')
              and math.dist(final[:2], dock[:2]) <= .10 and abs(yaw) <= 10.0)
    radius = report.get('robot_radius', .165)
    layout = report.get('layout') or {}
    keepouts = list(layout.get('no_go') or [])
    if report.get('clean_mode') in ('vacuum_mop', 'mop'):
        keepouts += layout.get('carpets') or []
    for zone in keepouts:
        poly = zone.get('polygon') or []
        passed = passed and len(poly) >= 3 and all(
            _polygon_distance(p[0], p[1], poly) >= radius - .02 for p in trail)
    for wall in layout.get('walls') or []:
        a, b = wall.get('p1'), wall.get('p2')
        passed = passed and not any(_crosses(p[:2], q[:2], a, b) for p, q in zip(trail, trail[1:]))
    pause = report.get('gui_pause')
    if pause is not None:
        passed = passed and finite(pause.get('drift_m')) and pause['drift_m'] < .03 and \
            finite(pause.get('yaw_drift_rad')) and pause['yaw_drift_rad'] < .05 and \
            finite(pause.get('moved_after_resume_m')) and pause['moved_after_resume_m'] > .05
    if 'object_truth' in report:
        clearance = cleaning_object_clearance(report)
        passed = passed and clearance['measured'] and clearance['minimum_body_clearance_m'] > 0.0
    return bool(passed)


def _point_segment_distance(point, start, end):
    dx, dy = end[0] - start[0], end[1] - start[1]
    t = max(0.0, min(1.0, ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy)
                     / max(dx * dx + dy * dy, 1e-20)))
    return math.hypot(point[0] - start[0] - t * dx, point[1] - start[1] - t * dy)


def _segment_box_distance(start, end, half):
    """Distance to an axis-aligned closed rectangle, including edge contact."""
    low, high = 0.0, 1.0
    intersects = True
    for axis in (0, 1):
        delta = end[axis] - start[axis]
        if abs(delta) < 1e-12:
            if abs(start[axis]) > half[axis]:
                intersects = False
                break
        else:
            a, b = sorted(((-half[axis] - start[axis]) / delta,
                           (half[axis] - start[axis]) / delta))
            low, high = max(low, a), min(high, b)
            if low > high:
                intersects = False
                break
    if intersects:
        return 0.0
    distances = [math.hypot(max(abs(p[0]) - half[0], 0.0),
                            max(abs(p[1]) - half[1], 0.0)) for p in (start, end)]
    distances.extend(_point_segment_distance((x, y), start, end)
                     for x in (-half[0], half[0]) for y in (-half[1], half[1]))
    return min(distances)


def cleaning_object_clearance(report):
    """Independent swept-disc clearance against generated-world footprints.

    Detector boxes/estimated object positions never supply this evidence.
    Consecutive truth samples are swept linearly; this is conservative at
    corners and does not assert continuous collision-free curved dynamics.
    Historical reports without a manifest remain explicitly unmeasured.
    """
    missing = {'measured': False, 'minimum_body_clearance_m': None, 'objects': []}
    source = report.get('object_truth')
    if not isinstance(source, dict) or not source.get('manifest') or not source.get('sha256'):
        return missing
    objects = source.get('objects')
    trail = [s.get('truth') for s in report.get('trail') or []]
    ages = [s.get('truth_age_s') for s in report.get('trail') or []]
    ages.append(report.get('final_truth_age_s'))
    final = report.get('final_truth')
    radius = report.get('robot_radius')
    if (not isinstance(objects, list) or not objects or len(trail) < 10
            or not all(valid_position(p) for p in trail) or not valid_position(final)
            or not all(finite(age) and 0.0 <= age <= 0.5 for age in ages)
            or not finite(radius) or radius <= 0):
        return missing
    trail.append(final)
    rows = []
    for obj in objects:
        try:
            x, y = obj['x'], obj['y']
            foot = obj['footprint']
            if not finite(x) or not finite(y):
                return missing
            if foot['kind'] == 'circle':
                extent = foot['radius']
                if not finite(extent) or extent <= 0:
                    return missing
                distance = min(_point_segment_distance((x, y), p, q)
                               for p, q in zip(trail, trail[1:])) - extent
            elif foot['kind'] == 'box':
                half, yaw = foot['half_extents'], foot['yaw']
                if len(half) != 2 or not all(finite(v) and v > 0 for v in half) or not finite(yaw):
                    return missing
                c, s = math.cos(yaw), math.sin(yaw)
                local = [(c * (p[0] - x) + s * (p[1] - y),
                          -s * (p[0] - x) + c * (p[1] - y)) for p in trail]
                distance = min(_segment_box_distance(p, q, half) for p, q in zip(local, local[1:]))
            else:
                return missing
            rows.append({'class': obj['class'], 'x': x, 'y': y,
                         'body_clearance_m': distance - radius})
        except (KeyError, TypeError, ValueError):
            return missing
    return {'measured': True, 'minimum_body_clearance_m': min(o['body_clearance_m'] for o in rows),
            'objects': rows, 'method': 'linear sweep of actual truth samples and final body pose'}


def _polygon_distance(x, y, poly):
    inside = False
    for i in range(len(poly)):
        (x1, y1), (x2, y2) = poly[i], poly[i - 1]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    if inside:
        return 0.0
    best = math.inf
    for i in range(len(poly)):
        (ax, ay), (bx, by) = poly[i - 1], poly[i]
        dx, dy = bx - ax, by - ay
        t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / max(dx * dx + dy * dy, 1e-12)))
        best = min(best, math.hypot(x - ax - t * dx, y - ay - t * dy))
    return best


def _crosses(p1, p2, q1, q2):
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    return orient(p1, p2, q1) * orient(p1, p2, q2) < 0 and orient(q1, q2, p1) * orient(q1, q2, p2) < 0


class SupportMatrixFramework:
    def __init__(self,evidence_index=None,ledger=None,root=ROOT):
        self.root = Path(root)
        self.evidence_index = Path(evidence_index) if evidence_index else self.root/'docs/status/runtime-evidence-index.yaml'
        self.ledger_path = Path(ledger) if ledger else self.root/'docs/status/platform-status.yaml'
        self.records = []
        if self.evidence_index.is_file():
            self.records = (yaml.safe_load(self.evidence_index.read_text()) or {}).get('records',[])
        self.ledger = yaml.safe_load(self.ledger_path.read_text()) if self.ledger_path.is_file() else {}
        self.support_matrix = {}
        self.release_gates = {}

    def path(self,value):
        path = Path(value)
        return path if path.is_absolute() else self.root/path

    def _verified_result(self,cell,record):
        """Check one record's provenance and hashes, then recompute its screen."""
        if not record.get('revision') or not record.get('source_hashes') or not record.get('scope'):
            raise ValueError('Missing source provenance or measured scope')
        sources = self.path(record['source_hashes'])
        if not sources.is_file() or not json.loads(sources.read_text()):
            raise ValueError('Missing source-hash manifest')
        if record.get('source_hashes_sha256') and hashlib.sha256(sources.read_bytes()).hexdigest() != record['source_hashes_sha256']:
            raise ValueError('Source manifest hash mismatch')
        payload = self.path(record['report']).read_bytes()
        if hashlib.sha256(payload).hexdigest()!=record.get('sha256'):
            raise ValueError('Report hash mismatch')
        report = json.loads(payload)
        for key, expected in (('robot', cell.robot_id), ('map', cell.environment_id), ('backend', cell.simulator)):
            if key in report and report[key] != expected:
                raise ValueError('Report identity does not match the indexed '+key)
        observed = report.get('drive_configuration')
        if cell.steering_mode and observed is not None:
            configuration = observed.get('configuration', {})
            if (observed.get('passed') is not True
                or observed.get('expected_mode') != cell.steering_mode
                or configuration.get('steering_mode') != cell.steering_mode
                or configuration.get('type') != 'four_wheel_steer'):
                raise ValueError('Measured drive configuration does not match the indexed steering mode')
        return measured_result(report,record['report_kind'])

    def _determine_support_level(self,cell):
        key = (cell.robot_id,cell.environment_id,cell.simulator,cell.task_type,cell.steering_mode)
        matches = [r for r in self.records if tuple(r.get(k,'') for k in (
            'robot_id','environment_id','simulator','task_type','steering_mode'))==key]
        cell.support_level,cell.evidence_level = SupportLevel.NOT_TESTED,EvidenceLevel.NONE
        cell.limitations = ['No verified measurement for this exact robot/map/backend/task/pattern']
        if not matches:
            return
        # The index keeps individual repeats/negative results. A failing latest
        # record stays visible rather than being hidden by an earlier success.
        # Every repeat of the newest round counts, so the order of its seeds
        # cannot turn one success of three into a pass. An older round indexed
        # late must not outrank a newer one; index order only breaks date ties.
        matches.sort(key=lambda r: str(r.get('date','')))
        record = matches[-1]
        repeats = [r for r in matches if round_of(r)==round_of(record)]
        try:
            results = [self._verified_result(cell,r) for r in repeats]
        except (OSError,ValueError,KeyError,TypeError) as exc:
            cell.limitations = [f'Unverified artifact: {exc}']
            return
        cell.round_runs,cell.round_passed = len(results),sum(results)
        passed = all(results)
        cell.evidence_level = EvidenceLevel.RUNTIME_EVIDENCE
        cell.support_level = SupportLevel.PARTIALLY_SUPPORTED if passed else SupportLevel.EXPERIMENTAL
        cell.test_result = 'passed_screen' if passed else 'mixed_screen' if any(results) else 'failed_screen'
        cell.revision,cell.last_tested = record['revision'],record.get('date','')
        cell.artifacts = [record['report'],record['source_hashes']]
        cell.notes = record['scope']
        cell.limitations = record.get('limitations',[])+['Screen evidence; full ROADMAP mission acceptance remains separate']

    def generate_support_matrix(self):
        for record in self.records:
            cell = SupportCell(*(record[key] for key in ('robot_id','environment_id','simulator','task_type')),
                               steering_mode=record.get('steering_mode',''))
            self._determine_support_level(cell)
            key = '/'.join([cell.robot_id,cell.environment_id,cell.simulator,cell.task_type,cell.steering_mode])
            self.support_matrix[key] = cell
        return len(self.support_matrix)

    def generate_release_gates(self):
        tasks = flatten_tasks(self.ledger.get('tasks',{}))
        # Newly requested robot/world work must also block a full-scope claim.
        groups = {'robot_tasks':sorted(set(f'R5.{i}' for i in range(1,7)) |
                                      {k for k in tasks if k.startswith('R5.')}),
                  'environment_tasks':sorted(set(f'R6.{i}' for i in range(1,5)) |
                                            {k for k in tasks if k.startswith('R6.')}),
                  'algorithm_breadth':[f'R7.{i}' for i in range(1,9)],
                  'backend_qualification':[f'R8.{i}' for i in range(1,4)],
                  'reproduction_and_comparisons':['R3.6','R4.3','R9.1','R9.2']}
        for name,ids in groups.items():
            blockers = [f"{key}: {tasks.get(key,{}).get('state','missing')}" for key in ids
                        if tasks.get(key,{}).get('state')!='done' or not tasks[key].get('evidence')]
            self.release_gates[name] = ReleaseGate(name,
                status=ReleaseStatus.BLOCKED if blockers else ReleaseStatus.READY,
                required_for=['full_release'],blocking_issues=blockers,evidence_required=ids,
                decision='Derived from current task states and evidence references; no scope waiver recorded')
        return self.release_gates

    def report(self):
        self.generate_support_matrix()
        self.generate_release_gates()
        required_pass = all(g.status==ReleaseStatus.READY for g in self.release_gates.values())
        return {'generated_utc':datetime.now(timezone.utc).isoformat(),'task':'R9.3',
                'status':'ready' if required_pass else 'partial',
                'qualification':'Exact hashed screens only; artifact validation does not rerun a mission',
                'unlisted_cells':'not_tested',
                'support_cells':[c.to_dict() for c in self.support_matrix.values()],
                'release_gates':{k:g.to_dict() for k,g in self.release_gates.items()},
                'acceptance_criteria':{'required_tasks_pass':required_pass}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence-index',type=Path)
    parser.add_argument('--ledger',type=Path)
    parser.add_argument('--out-directory',type=Path,default=ROOT/'log/status')
    parser.add_argument('--require-release-ready',action='store_true')
    args = parser.parse_args()
    report = SupportMatrixFramework(args.evidence_index,args.ledger).report()
    args.out_directory.mkdir(parents=True,exist_ok=True)
    output = args.out_directory/'support-matrix-current.json'
    output.write_text(json.dumps(report,indent=2)+'\n')
    lines = ['# Measured support screens','',report['qualification'],'',
             'Unlisted combinations are untested. No row establishes full mission support.','',
             '| Robot | Map | Backend | Task / pattern | Result | Newest round |',
             '|---|---|---|---|---|---|']
    for cell in report['support_cells']:
        lines.append(f"| {cell['robot_id']} | {cell['environment_id']} | {cell['simulator']} | "
                     f"{cell['task_type']} / {cell['steering_mode']} | {cell['test_result']} | "
                     f"{cell['round_passed']}/{cell['round_runs']} |")
    lines.extend(['','Full release blockers:',''])
    lines.extend(f'- {issue}' for gate in report['release_gates'].values() for issue in gate['blocking_issues'])
    (args.out_directory/'support-matrix-current.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps({'output':str(output),'status':report['status'],
                      'measured_cells':len(report['support_cells']),'unlisted_cells':'not_tested'}))
    return 1 if args.require_release_ready and report['status']!='ready' else 0


if __name__=='__main__':
    raise SystemExit(main())
