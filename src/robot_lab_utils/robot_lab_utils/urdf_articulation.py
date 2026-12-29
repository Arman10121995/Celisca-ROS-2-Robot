"""Optional source-bounded URDF lift/slide/roller control shared by plants.

This implements a simulator interface, not a hardware controller or runtime
qualification. No body poses or passive joints are commanded.
"""
import hashlib
import json
import math
from pathlib import Path
import threading
import time
import uuid
import xml.etree.ElementTree as ET

# Seconds of measured positions behind each joint's activity rate.
RATE_WINDOW = .25
MOTION_EXCURSION = .004


def measured_motion_rate(samples, fallback=0., excursion_floor=MOTION_EXCURSION):
    """Position-derived activity, including motion returning to its start.

    Retain the endpoint derivative for slow monotone motion. Once an excursion
    clears the noise floor, its range also counts: opposite movements must not
    cancel in the ownership interlock. The 4 mm floor exceeds the observed
    settled Isaac lift spans (0.24-0.58 mm); it is a simulator noise allowance,
    not a physical sensor specification. Angular channels use radians.
    """
    if len(samples) < 2 or samples[-1][0]-samples[0][0] < RATE_WINDOW/2:
        return fallback
    span = samples[-1][0]-samples[0][0]
    rate = (samples[-1][1]-samples[0][1])/span
    values = [sample[1] for sample in samples]
    excursion = max(values)-min(values)
    if excursion > excursion_floor:
        return max(abs(rate), excursion/span)
    return rate


# The articulation holds while the base moves: by default above 0.025 m/s or
# 0.05 rad/s.  A robot whose own arm reaction rocks a light, compliant base
# past that (myAGV Pro + Pro630: up to 0.058 m/s, 0.052 rad/s while still) may
# declare ``base_motion_limits: [linear m/s, angular rad/s]`` in its
# articulation config; it must stay well below its driving speed.
DEFAULT_BASE_MOTION_LIMITS = (.025, .05)

# Grip joints (``grip_joints``: a gripper's independent finger channels) keep
# holding an object when the articulation stops, so a mobile manipulator can
# carry it.  A grip joint that is not moving keeps its squeeze across Stop,
# a base-motion hold or a lost heartbeat, bounded to ``grip_hold_squeeze``
# metres or radians past its measured position (default 5 mm, at most
# 30 mm): that sets the retained force through the joint's kp, and is the
# furthest a finger moves at its own rate if the object leaves.  A grip
# joint counts as active only while it measurably moves, not while it
# presses on an object.  (2026-11-17: a 100 g block crept 2.6 mm/s down
# TIAGo's fingers in MuJoCo at 5 mm x 800 N/m = 4 N; it held at 16 N.)
DEFAULT_GRIP_HOLD_SQUEEZE = .005
# Coupled follower deviation (rad or m) above which the base is inhibited.
COUPLING_TOLERANCE, MAX_COUPLING_TOLERANCE = .01, .05
MAX_GRIP_HOLD_SQUEEZE = .03


def base_motion_limits(config):
    """(linear, angular) base-motion thresholds for one articulation config."""
    if isinstance(config, str):
        config = json.loads(config) if config else {}
    limits = (config or {}).get('base_motion_limits', DEFAULT_BASE_MOTION_LIMITS)
    linear, angular = (float(v) for v in limits)
    if not (0 < linear <= .15 and 0 < angular <= .3):
        raise ValueError('base_motion_limits must be positive and at most 0.15 m/s, 0.3 rad/s')
    return linear, angular


class BaseMotionWindow:
    """Whether the base moves, from its pose change over the last 0.25 s.

    Velocities at one instant are not evidence of driving: Isaac's reported
    velocities jitter at rest, and an arm's own reaction rocks a compliant
    base by fractions of a millimetre.  One such peak cancelled a running arm
    move for good (EVE R3 on MuJoCo, 2026-12-26).  The reported velocity
    decides until 0.1 s of poses exist.
    """

    def __init__(self, interval=.01):
        self.interval = interval   # s between kept poses
        self._history, self._moving = [], False

    def moving(self, stamp, position, orientation, limits, reported):
        """Pose with an xyzw quaternion; ``limits`` (m/s, rad/s); ``reported`` (vx, vy, wz)."""
        linear, angular = limits
        x, y = position[:2]
        qx, qy, qz, qw = orientation
        yaw = math.atan2(2*(qw*qz+qx*qy), 1-2*(qy*qy+qz*qz))
        history = self._history
        if history and stamp < history[-1][0]:
            history.clear()   # a reset rewound the pose
        if history and stamp-history[-1][0] < self.interval-1e-9 and stamp-history[0][0] >= .1:
            return self._moving
        if history:
            # Unwrapped, so that a turn through pi stays continuous.
            yaw = history[-1][3]+math.remainder(yaw-history[-1][3], 2*math.pi)
        history.append((stamp, x, y, yaw))
        while len(history) > 2 and history[1][0] <= stamp-RATE_WINDOW:
            history.pop(0)
        start, x0, y0, yaw0 = history[0]
        span = stamp-start
        if span < .1:
            self._moving = math.hypot(*reported[:2]) > linear or abs(reported[2]) > angular
            return self._moving
        # Net motion, and also a reversal that returns to the window's first
        # pose. The excursion floors exceed the recorded settled Isaac noise
        # (<0.3 mm / <0.00012 rad), and are simulator allowances rather than
        # physical sensor specifications.
        x_rate, y_rate, yaw_rate = (
            measured_motion_rate([(row[0], row[axis]) for row in history], excursion_floor=floor)
            for axis, floor in ((1, MOTION_EXCURSION), (2, MOTION_EXCURSION), (3, .01)))
        self._moving = (math.hypot(x-x0, y-y0)/span > linear or abs(yaw-yaw0)/span > angular
                        or math.hypot(x_rate, y_rate) > linear or abs(yaw_rate) > angular)
        return self._moving


class DriveHold:
    """Hold envelope of a settled articulation for one stretch of driving.

    A base that accelerates rocks the arm it carries: the PR2's shoulders
    swing 0.01 rad on Isaac, faster than the 0.01 rad/s that counts as arm
    motion, so the interlock stopped the base about once a second
    (2026-12-26).  The poses are latched when driving starts with the arm at
    rest.  A joint that then stays inside its deflection does not stop the
    base; one that is slow enough never did.  A commanded arm still does,
    and a rate joint keeps the ordinary rule.
    """

    DEFLECTION = .05        # rad, or .005 m for a slide
    SLIDE_DEFLECTION = .005
    GRIP_DEFLECTION = .008  # the F100's; fingers and couplings follow closely

    def __init__(self, slides=()):
        self.slides = set(slides)
        self._centers = None

    def reset(self):
        self._centers = None

    def update(self, contract, positions, requested, moving):
        """The ``base_hold`` for this step, or None for the ordinary rule."""
        if self._centers is None:
            if not requested or moving or not contract.initialized or contract.base_inhibited:
                return None
            if any(abs(contract.targets[name]-contract.references[name]) > 1e-9
                   for name in contract.commanded_joints):
                return None   # an arm command accepted since the last step goes first
            self._centers = {name: float(positions[name]) for name in contract.joints}
        elif not requested and not moving:
            self._centers = None
            return None
        return {name: self._limit(contract, name, center) for name, center in self._centers.items()}

    def _limit(self, contract, name, center):
        rate_joint = contract.joints[name]['mode'] != 'position'
        if abs(contract._rate(name)) <= (.05 if rate_joint else .01):
            return center, math.inf
        if rate_joint:
            return center, -1.
        if name in self.slides:
            return center, self.SLIDE_DEFLECTION
        close = name in contract.grip or name in contract.couplings
        return center, self.GRIP_DEFLECTION if close else self.DEFLECTION


def effort_budget(feedforward, limit):
    """Finite feedforward and symmetric servo budget within one source limit."""
    if not math.isfinite(feedforward) or not math.isfinite(limit) or limit <= 0:
        raise ValueError('Articulation force budget must be finite with a positive limit')
    feedforward = max(-limit, min(limit, feedforward))
    return feedforward, max(0., limit-abs(feedforward))


def grip_aperture_samples(config, joint):
    """Validate one measured/CAD-mapped rotary jaw stroke, in radians and metres.

    The samples follow the shaft angle; the gap may open or close with it (the
    Robotiq 2F-85 closes). Returned narrowest gap first.
    """
    calibration = config.get('grip_aperture', {})
    if not isinstance(calibration, dict):
        raise ValueError('Gripper aperture calibration must be keyed by the grip joint')
    samples = calibration.get(joint)
    if samples is None:
        return ()
    if (not isinstance(samples, (list, tuple)) or len(samples) < 2
            or any(not isinstance(pair, (list, tuple)) or len(pair) != 2
                   or any(isinstance(value, bool) or not isinstance(value, (int, float))
                          or not math.isfinite(value) for value in pair) for pair in samples)):
        raise ValueError('Gripper aperture needs finite shaft and gap samples')
    spec = config['joints'][joint]
    opening = 1. if samples[-1][1] > samples[0][1] else -1.
    if (joint not in config.get('grip_joints', ()) or samples[0][0] < spec['lower']
            or samples[-1][0] > spec['upper'] or max(gap for _angle, gap in samples) <= 0.
            or any(a[0] >= b[0] or (b[1] - a[1]) * opening <= 0. for a, b in zip(samples, samples[1:]))):
        raise ValueError('Gripper aperture must rise or fall steadily within the declared grip joint stroke')
    return tuple(tuple(pair) for pair in samples[::int(opening)])


def grip_aperture_interpolate(value, samples, *, by_gap=False):
    """Convert an in-range shaft angle to a gap, or a gap to its shaft angle."""
    index = int(by_gap)
    for start, end in zip(samples, samples[1:]):
        low, high = start[index], end[index]
        if min(low, high) <= value <= max(low, high):
            ratio = (value-low)/(high-low)
            return start[1-index] + ratio*(end[1-index]-start[1-index])
    raise ValueError('Opening must stay within the calibrated grip stroke.')


class URDFArticulation:
    """Measured-position hold, bounded targets and one explicit coupling tree."""
    def __init__(self, configuration, urdf, model_path, *, symmetric_grip=False):
        config = json.loads(configuration) if isinstance(configuration, str) else configuration
        if not isinstance(config, dict) or config.get('schema') != 'robot_lab.urdf_articulation.v1':
            raise ValueError('Expected robot_lab.urdf_articulation.v1 articulation config')
        self.config = config
        self.model_path = str(Path(model_path).resolve())
        self.model_sha256 = hashlib.sha256(Path(model_path).read_bytes()).hexdigest()
        self.urdf_sha256 = hashlib.sha256(urdf.encode()).hexdigest()
        source = {joint.get('name'): joint for joint in ET.fromstring(urdf).findall('joint')}
        entries = config.get('joints')
        if not isinstance(entries, dict) or not entries:
            raise ValueError('articulation joints must be a nonempty mapping')
        self.masters = tuple(entries)
        self.joints, self.couplings = {}, dict(config.get('couplings', {}))
        self.lock = threading.RLock()

        def number(value, label, positive=False):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError('Articulation '+label+' must be finite')
            if positive and value <= 0:
                raise ValueError('Articulation '+label+' must be positive')
            return float(value)

        def checked(name, entry):
            if name not in source or source[name].get('type') not in ('prismatic', 'revolute', 'continuous'):
                raise ValueError('Articulation movable source joint missing: '+name)
            joint = source[name]
            limit = joint.find('limit')
            if limit is None:
                raise ValueError('Articulation source limits missing: '+name)
            spec = dict(entry)
            if spec.get('mode') not in ('position', 'velocity'):
                raise ValueError('Articulation mode must be position/velocity: '+name)
            spec['type'] = joint.get('type')
            for key in ('effort', 'max_velocity'):
                spec[key] = number(spec[key], name+' '+key, True)
            if spec['effort'] > float(limit.get('effort', '0')) + 1e-9 or spec['max_velocity'] > float(limit.get('velocity', '0')) + 1e-9:
                raise ValueError('Articulation effort/rate exceeds source: '+name)
            spec['kp'], spec['kd'] = number(spec.get('kp', 0), name+' kp'), number(spec.get('kd', 0), name+' kd')
            if spec['kp'] < 0 or spec['kd'] < 0 or (spec['mode'] == 'position' and spec['kp'] <= 0) or (spec['mode'] == 'velocity' and spec['kd'] <= 0):
                raise ValueError('Articulation needs positive position/velocity gains: '+name)
            if spec['mode'] == 'position':
                spec['lower'] = number(spec['lower'], name+' lower')
                spec['upper'] = number(spec['upper'], name+' upper')
                # A continuous joint is a position channel only within a range
                # its source declares (Kinova's +-2 pi; urdf_lab_servos).
                from .urdf_lab_servos import has_source_range
                if not spec['lower'] < spec['upper'] or (spec['type'] == 'continuous' and not has_source_range(joint)) \
                        or spec['lower'] < float(limit.get('lower', '0')) - 1e-9 or spec['upper'] > float(limit.get('upper', '0')) + 1e-9:
                    raise ValueError('Articulation position range exceeds source: '+name)
            else:
                spec['lower'], spec['upper'] = -spec['max_velocity'], spec['max_velocity']
            return spec

        for name, entry in entries.items():
            self.joints[name] = checked(name, entry)
        home = config.get('home') or {}
        # Plants spawn joints at 0. A joint whose range excludes 0 (Kinova's
        # shoulder, 0.82-5.46 rad) would start outside its bounds, which
        # faults the contract; it starts at its home, clamped into range.
        # ``spawn_at_home`` starts every position joint at its home: the
        # Stretch 3's zero pose points the gripper straight out beside the base.
        spawn_at_home = config.get('spawn_at_home', False)
        if not isinstance(spawn_at_home, bool):
            raise ValueError('spawn_at_home must be boolean')
        self.spawn_positions = {
            name: min(max(float(home.get(name, spec['lower'])), spec['lower']), spec['upper'])
            for name, spec in self.joints.items()
            if spec['mode'] == 'position' and (
                not spec['lower'] <= 0.0 <= spec['upper'] or (spawn_at_home and name in home))}
        self.grip = tuple(config.get('grip_joints', ()))
        if any(name not in self.joints or self.joints[name]['mode'] != 'position' for name in self.grip):
            raise ValueError('grip_joints must be configured position joints')
        if not isinstance(symmetric_grip, bool):
            raise ValueError('Symmetric grip must be boolean')
        self.symmetric_grip = self.grip if symmetric_grip else ()
        if symmetric_grip and (len(set(self.grip)) != 2 or len(self.grip) != 2
                or self.joints[self.grip[0]]['type'] != 'prismatic'
                or self.joints[self.grip[0]] != self.joints[self.grip[1]]):
            raise ValueError('Symmetric grip requires two matching prismatic position channels')
        self.grip_squeeze = number(config.get('grip_hold_squeeze', DEFAULT_GRIP_HOLD_SQUEEZE), 'grip_hold_squeeze', True)
        if self.grip_squeeze > MAX_GRIP_HOLD_SQUEEZE:
            raise ValueError('grip_hold_squeeze must be at most %g' % MAX_GRIP_HOLD_SQUEEZE)
        for name, coupling in self.couplings.items():
            if name in self.joints or not isinstance(coupling, dict) or coupling.get('joint') not in self.masters:
                raise ValueError('Couplings must reference one independent master: '+name)
            if coupling.get('passive') and coupling.get('mechanical') is not True:
                raise ValueError('Passive followers require a mechanical coupling: '+name)
            master = self.joints[coupling['joint']]
            if master['mode'] != 'position':
                raise ValueError('Only bounded position joints can be coupled')
            # A negative ratio turns the follower against its master (the EVE
            # R3's hip and ankle against its knee).
            ratio = coupling['multiplier'] = number(coupling.get('multiplier', 1), name+' multiplier')
            if not ratio:
                raise ValueError('Coupling multiplier must not be zero: '+name)
            coupling['offset'] = number(coupling.get('offset', 0), name+' offset')
            # Deviation that inhibits the base. A follower that keeps its own
            # servo may declare more under load: the Stretch 3's fingers split
            # 0.015 rad round a held block on Isaac (2026-12-19).
            coupling['tolerance'] = number(coupling.get('tolerance', COUPLING_TOLERANCE), name+' tolerance', True)
            if not 0. < coupling['tolerance'] <= MAX_COUPLING_TOLERANCE:
                raise ValueError('Coupling tolerance must be within 0-%g: %s' % (MAX_COUPLING_TOLERANCE, name))
            follower = dict(master)
            follower['lower'], follower['upper'] = sorted(
                master[end] * ratio + coupling['offset'] for end in ('lower', 'upper'))
            follower['max_velocity'] *= abs(ratio)
            self.joints[name] = checked(name, follower)
            # A follower with its own servo starts where its master puts it.
            if coupling['joint'] in self.spawn_positions and not coupling.get('mechanical'):
                self.spawn_positions[name] = self.spawn_positions[coupling['joint']]*ratio + coupling['offset']
            mimic = source[name].find('mimic')
            if mimic is not None and (mimic.get('joint') != coupling['joint'] or abs(float(mimic.get('multiplier', 1))-coupling['multiplier']) > 1e-9 or abs(float(mimic.get('offset', 0))-coupling['offset']) > 1e-9):
                raise ValueError('Configured coupling differs from source mimic: '+name)
        self.reset()

    def reset(self):
        with self.lock:
            self.plant_id = uuid.uuid4().hex
            self.measured, self.velocities, self.targets, self.references = {}, {}, {}, {}
            self.commanded_joints = set()
            self.heartbeat_at = -math.inf
            self.initialized, self.active = False, False
            self.holding = True
            self.fault, self.status = '', 'waiting for measured articulation'
            self.base_inhibited = True
            # Simulated time and recent measured positions, for motion rates
            # taken from position change (see _rate).
            self.clock, self.history = 0., {}

    def heartbeat(self, now=None):
        with self.lock:
            self.heartbeat_at = time.monotonic() if now is None else now

    def stop(self, reason='stopped; holding measured positions'):
        with self.lock:
            # A delayed pre-Stop command must not revive the prior motion.
            # The operator must observe this generation and re-arm heartbeat.
            self.plant_id = uuid.uuid4().hex
            self.heartbeat_at = -math.inf
            self.commanded_joints.clear()
            if self.initialized:
                for name, spec in self.joints.items():
                    # Physics joint limits permit tiny penetration. Retain
                    # measured truth, but never publish an illegal hold target.
                    value = max(spec['lower'], min(spec['upper'], self.measured[name])) if spec['mode'] == 'position' else 0.
                    if name in self.grip and name in self.targets and abs(self._rate(name)) <= .01:
                        # A still gripper keeps a bounded squeeze on what it holds.
                        squeeze = max(-self.grip_squeeze, min(self.grip_squeeze, self.targets[name]-value))
                        value = max(spec['lower'], min(spec['upper'], value+squeeze))
                    self.targets[name] = self.references[name] = value
            self.status = reason
            self.holding = True

    def hold_for_planning(self, reason='Holding measured joints for an explicit plan'):
        """Hold within the current authorized lease; this is not operator Stop.

        Stop still revokes plant generation and heartbeat. A Plan request may
        only freeze already-settled measured joints under its existing lease.
        """
        with self.lock:
            if not self.initialized or self.fault or self.active or time.monotonic()-self.heartbeat_at > .5:
                raise ValueError('Planning hold requires settled measured joints and a fresh lease')
            for name, spec in self.joints.items():
                value = max(spec['lower'], min(spec['upper'], self.measured[name])) if spec['mode'] == 'position' else 0.
                self.targets[name] = self.references[name] = value
            self.status, self.holding = reason, True
            self.commanded_joints.clear()

    def command(self, message, now=None, base_moving=False):
        with self.lock:
            now = time.monotonic() if now is None else now
            try:
                message = json.loads(message) if isinstance(message, str) else message
                targets = message['targets']
                if not self.initialized or self.fault or message.get('plant_id') != self.plant_id or now-self.heartbeat_at > .5 or base_moving:
                    raise ValueError('Requires current plant, fresh heartbeat and stopped base')
                if not isinstance(targets, dict) or not targets or set(targets)-set(self.masters):
                    raise ValueError('Targets must name independent configured joints')
                for name, value in targets.items():
                    spec = self.joints[name]
                    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not spec['lower'] <= value <= spec['upper']:
                        raise ValueError('Finite target outside source bounds: '+name)
                if self.symmetric_grip:
                    pair_targets = [targets[name] for name in self.symmetric_grip if name in targets]
                    if pair_targets:
                        if abs(pair_targets[0]-pair_targets[-1]) > 1e-8:
                            raise ValueError('The linked fingers require one common target')
                        targets = dict(targets, **dict.fromkeys(self.symmetric_grip, pair_targets[0]))
                self.targets.update({name: float(value) for name, value in targets.items()})
                self.commanded_joints.update(targets)
                self.holding = False
                self.status = 'executing bounded articulation targets'
                return True
            except (ValueError, TypeError, KeyError) as exc:
                self.stop('rejected: '+str(exc))
                return False

    def step(self, positions, velocities, dt, now=None, base_moving=False, position_rates=None, base_hold=None):
        with self.lock:
            position_rates = {} if position_rates is None else position_rates
            if not isinstance(position_rates, dict) or any(
                    name not in self.masters or self.joints[name]['mode'] != 'position'
                    or isinstance(rate, bool) or not isinstance(rate, (int, float)) or not math.isfinite(rate)
                    or not 0 < rate <= self.joints[name]['max_velocity']
                    for name, rate in position_rates.items()):
                raise ValueError('Planned position rates must stay positive and within the source envelope')
            now = time.monotonic() if now is None else now
            try:
                measured = {name: float(positions[name]) for name in self.joints}
                rates = {name: float(velocities[name]) for name in self.joints}
                if not all(math.isfinite(value) for value in [*measured.values(), *rates.values()]):
                    raise ValueError('Non-finite articulation feedback; reset required')
                for name, value in measured.items():
                    spec = self.joints[name]
                    if spec['mode'] == 'position' and not spec['lower']-.01 <= value <= spec['upper']+.01:
                        raise ValueError('Measured articulation outside source bounds: '+name)
                self.measured, self.velocities = measured, rates
            except (ValueError, KeyError, TypeError) as exc:
                self.fault = str(exc)
                self.stop('fault; holding last finite measured articulation')
            if not self.measured:
                self.base_inhibited = True
                return {'position': {}, 'velocity': {}}
            if not self.initialized:
                self.initialized = True
                self.stop('neutral; holding initial measured articulation')
            if (self.fault or base_moving or now-self.heartbeat_at > .5) and not self.holding:
                self.stop('fault/ownership/watchdog hold' if self.fault or base_moving else 'heartbeat absent; holding measured articulation')
            dt = max(0., min(.05, float(dt))) if math.isfinite(dt) else 0.
            self.clock += dt
            for name, value in self.measured.items():
                samples = self.history.setdefault(name, [])
                samples.append((self.clock, value))
                while len(samples) > 2 and samples[1][0] <= self.clock-RATE_WINDOW:
                    samples.pop(0)
            result = {'position': {}, 'velocity': {}}
            for name in self.masters:
                spec = self.joints[name]
                if spec['mode'] == 'position':
                    previous = self.references[name]
                    rate = position_rates.get(name, spec['max_velocity'])
                    delta = max(-rate*dt, min(rate*dt, self.targets[name]-previous))
                    self.references[name] = max(spec['lower'], min(spec['upper'], previous+delta))
                else:
                    self.references[name] = self.targets[name]
                result[spec['mode']][name] = self.references[name]
            for name, coupling in self.couplings.items():
                spec = self.joints[name]
                if not self.holding:
                    # Stop preserves each actual stage independently. When
                    # movement is explicitly requested again, recouple through
                    # the follower's own bounded reference rate, not a jump.
                    master = coupling['joint']
                    goal = self.targets[master]*coupling['multiplier']+coupling['offset']
                    self.targets[name] = max(spec['lower'], min(spec['upper'], goal))
                    reference = self.references[master]*coupling['multiplier']+coupling['offset']
                    reference = max(spec['lower'], min(spec['upper'], reference))
                    previous = self.references[name]
                    delta = max(-spec['max_velocity']*dt, min(spec['max_velocity']*dt, reference-previous))
                    self.references[name] = max(spec['lower'], min(spec['upper'], previous+delta))
                result['position'][name] = self.references[name]
            pending_position = any(
                self.joints[name]['mode'] == 'position' and name not in self.grip
                and abs(self.targets[name] - self.measured[name]) > .002
                for name in self.commanded_joints)
            self.active = pending_position or any(
                abs(self._rate(name)) > .01 if spec['mode'] == 'position'
                else abs(self.references[name]) > .001 or abs(self._rate(name)) > .05
                for name, spec in self.joints.items())
            coupling_errors = self._coupling_errors()
            holding_inside_envelope = (
                base_moving and self.holding and base_hold is not None
                and base_hold.keys() == self.joints.keys()
                and all(abs(self.measured[name] - center) <= radius
                        for name, (center, radius) in base_hold.items()))
            measured_motion_blocks_base = self.active if base_hold is None else not holding_inside_envelope
            self.base_inhibited = bool(self.fault or measured_motion_blocks_base
                                       or any(self.measured.get(name, 0.) > .005 for name in ('telescope_stage1_joint', 'telescope_stage2_joint'))
                                       or self._coupling_exceeded(coupling_errors))
            return result

    def _coupling_exceeded(self, errors):
        return any(abs(error) > self.couplings.get(name, {}).get('tolerance', COUPLING_TOLERANCE)+1e-9
                   for name, error in errors.items())

    def _coupling_errors(self):
        errors = {name: self.measured.get(name, 0.)-(self.measured.get(c['joint'], 0.)*c['multiplier']+c['offset'])
                  for name, c in self.couplings.items()}
        if self.symmetric_grip:
            left, right = self.symmetric_grip
            errors[right] = self.measured.get(right, 0.)-self.measured.get(left, 0.)
        return errors

    def _rate(self, name):
        """Measured motion: position change over the last RATE_WINDOW s.

        Reported joint velocities are not used for activity: Isaac reported
        the resting MOLAR lift at -0.044 m/s (std 0.018) with its position
        unchanged within 1.5 mm, and its wheels and roller jittered at
        0.3 and 0.05 rad/s, which held the base inhibited (2026-10-16).
        Until RATE_WINDOW/2 of samples exist the reported velocity is used.
        """
        return measured_motion_rate(self.history.get(name) or [], self.velocities[name])

    def state(self):
        with self.lock:
            coupling_error = self._coupling_errors()
            coupling_inhibited = self._coupling_exceeded(coupling_error)
            return dict(schema=self.config['schema'], plant_id=self.plant_id,
                state_monotonic=time.monotonic(), heartbeat_ready=0. <= time.monotonic()-self.heartbeat_at <= .5,
                model_path=self.model_path, model_sha256=self.model_sha256, urdf_sha256=self.urdf_sha256,
                initialized=self.initialized, status=self.status+('; coupling deviation inhibits base' if coupling_inhibited else ''), fault=self.fault,
                base_inhibited=self.base_inhibited, active=self.active, holding=self.holding,
                qualification='implemented adapter; runtime validation pending',
                coupling_error=coupling_error, coupling_inhibited=coupling_inhibited, symmetric_grip=self.symmetric_grip,
                channels=[dict(name=name, mode=spec['mode'], units=('m' if spec['type']=='prismatic' else 'rad')+('/s' if spec['mode']=='velocity' else ''), measured=self.measured.get(name), target=self.targets.get(name), reference=self.references.get(name), measured_velocity=self.velocities.get(name), limits=[spec['lower'],spec['upper']], max_velocity=spec['max_velocity'], coupled=name in self.couplings) for name,spec in self.joints.items()])


class ArticulationROS:
    """ROS endpoints; the plant supplies actual measurements and applies targets."""
    def __init__(self, node, configuration, urdf, model_path):
        from std_msgs.msg import Empty, String
        from std_srvs.srv import Trigger
        self.contract = configuration if isinstance(configuration, URDFArticulation) else URDFArticulation(configuration, urdf, model_path)
        self.base_moving = False
        self.motion_planner = None  # optional backend-owned private collision model
        self.grip_contacts = None   # optional backend-owned physical contact reader
        self.base_limits = base_motion_limits(self.contract.config)   # the contract holds the parsed config
        self.publisher = node.create_publisher(String, '/molar/articulation/state', 10)
        self._string = String
        node.create_subscription(Empty, '/molar/articulation/heartbeat', lambda _: self.contract.heartbeat(), 1)
        node.create_subscription(String, '/molar/articulation/command', self.command, 1)
        def stop(_request, response):
            if self.motion_planner is not None:
                self.motion_planner.cancel('Stop requested; plan revoked')
            else:
                self.contract.stop()
            response.success, response.message = True, 'Holding measured articulation; roller stopped'
            return response
        node.create_service(Trigger, '/molar/articulation/stop', stop)
        self.last_publish = -math.inf

    @property
    def base_inhibited(self):
        return self.contract.base_inhibited or bool(self.motion_planner is not None and self.motion_planner.busy)

    def command(self, message):
        try:
            if not isinstance(message.data, str) or len(message.data) > 65536:
                raise ValueError('Articulation command exceeds the bounded message size')
            request = json.loads(message.data)
            if not isinstance(request, dict):
                raise ValueError('Articulation command must be an object')
            operation = request.get('operation')
            if operation in ('plan', 'plan_cartesian', 'execute_plan'):
                if self.motion_planner is None:
                    raise ValueError('Collision planning is unavailable on this backend/profile')
                self.motion_planner.request(request)
                return
            if operation == 'cancel_plan':
                if self.motion_planner is not None:
                    self.motion_planner.cancel('Plan canceled; holding measured joints')
                else:
                    self.contract.stop('Plan canceled; holding measured joints')
                return
            if operation not in (None, 'targets'):
                raise ValueError('Unknown articulation operation')
            if self.motion_planner is not None:
                if self.motion_planner.phase in ('requested', 'planning', 'ready', 'executing'):
                    self.motion_planner.cancel('Manual intervention held the whole plan; observe fresh state and retry the direct target')
                    return
                self.motion_planner.cancel('Manual target revoked the plan', stop=False)
            self.contract.command(request, base_moving=self.base_moving)
        except (ValueError, TypeError) as exc:
            if self.motion_planner is not None:
                self.motion_planner.cancel(str(exc), 'failed')
            self.contract.stop(str(exc))

    def reset(self):
        if self.motion_planner is not None:
            self.motion_planner.cancel('Plant reset; plan revoked')
        self.contract.reset()

    def step(self, positions, velocities, dt, base_moving=False, base_hold=None):
        self.base_moving = bool(base_moving)
        if self.motion_planner is not None:
            self.motion_planner.tick(positions, velocities, dt, base_moving=self.base_moving)
        rates = (self.motion_planner.rates if self.motion_planner is not None
                 and self.motion_planner.phase == 'executing' else None)
        targets = self.contract.step(positions, velocities, dt, base_moving=self.base_moving,
                                     position_rates=rates, base_hold=base_hold)
        now = time.monotonic()
        if now-self.last_publish >= .1:
            state = self.contract.state()
            if self.grip_contacts is not None:
                contacts = self.grip_contacts()
                if contacts is not None:
                    state['grip_contacts'] = contacts
            if self.motion_planner is not None:
                state['planning'] = self.motion_planner.state()
                state['base_inhibited'] = self.base_inhibited
                state['holding'] = state['holding'] and not self.motion_planner.busy
            self.publisher.publish(self._string(data=json.dumps(state, allow_nan=False)))
            self.last_publish = now
        return targets


def _rpy_matrix(text):
    roll, pitch, yaw = (float(value) for value in (text or '0 0 0').split())
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return ((cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr),
            (sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr),
            (-sp, cp*sr, cp*cr))


def _matmul(a, b):
    return tuple(tuple(sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def gravity_loads(urdf, contract):
    """Subtree mass and root-frame axis of each position-mode slide.

    A plant adds mass * g * (axis . up) to the slide's servo force, as a
    geared motor carries its load; a pure PD sags by load / kp instead.
    Slides with a revolute joint between them and the root are left out:
    their axis would depend on the pose.
    """
    root = ET.fromstring(urdf)
    joints = {joint.get('name'): joint for joint in root.findall('joint')}
    by_child = {joint.find('child').get('link'): joint for joint in joints.values()}
    children = {}
    for joint in joints.values():
        children.setdefault(joint.find('parent').get('link'), []).append(joint.find('child').get('link'))
    masses = {}
    for link in root.findall('link'):
        mass = link.find('inertial/mass')
        masses[link.get('name')] = float(mass.get('value')) if mass is not None else 0.

    def origin_rpy(joint):
        origin = joint.find('origin')
        return _rpy_matrix(origin.get('rpy') if origin is not None else None)

    loads = {}
    for name, spec in contract.joints.items():
        joint = joints[name]
        if spec['mode'] != 'position' or joint.get('type') != 'prismatic':
            continue
        rotation, link, fixed_axis = origin_rpy(joint), joint.find('parent').get('link'), True
        while link in by_child:
            parent = by_child[link]
            if parent.get('type') not in ('fixed', 'prismatic'):
                fixed_axis = False
                break
            rotation = _matmul(origin_rpy(parent), rotation)
            link = parent.find('parent').get('link')
        if not fixed_axis:
            continue
        axis = [float(value) for value in (joint.find('axis').get('xyz') if joint.find('axis') is not None
                                           else '1 0 0').split()]
        norm = math.sqrt(sum(value*value for value in axis))
        axis = tuple(sum(rotation[i][k]*axis[k] for k in range(3))/norm for i in range(3))
        total, stack = 0., [joint.find('child').get('link')]
        while stack:
            link = stack.pop()
            total += masses.get(link, 0.)
            stack.extend(children.get(link, []))
        loads[name] = (total, axis)
    return loads


def gravity_feedforward(loads, orientation_xyzw, efforts, gravity=9.81):
    """Joint force holding each slide's subtree up, within its effort limit."""
    x, y, z, w = (float(value) for value in orientation_xyzw)
    up = (2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y))   # world z of a root-frame vector
    return {name: max(-efforts[name], min(efforts[name], mass*gravity*sum(u*a for u, a in zip(up, axis))))
            for name, (mass, axis) in loads.items()}


def add_mujoco_articulation_actuators(mjcf, contract):
    """Physical finite-force servos on the configured hinges/slides only."""
    root = ET.fromstring(mjcf)
    option = root.find('option')
    if option is None:
        option = ET.SubElement(root, 'option')
    option.set('integrator', 'implicitfast')
    actuator = root.find('actuator')
    if actuator is None:
        actuator = ET.SubElement(root, 'actuator')
    existing = {child.get('joint') for child in actuator}
    joints = {joint.get('name'): joint for joint in root.findall('worldbody//joint')}
    armature = contract.config.get('mujoco_joint_armature', {})
    if not isinstance(armature, dict) or set(armature)-contract.joints.keys():
        raise ValueError('MuJoCo armature must name configured articulation joints')
    for name, value in armature.items():
        if (name not in joints or isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or value < 0.):
            raise ValueError('Invalid MuJoCo armature for '+name)
        joints[name].set('armature', str(value))
    rate_scales = contract.config.get('mujoco_rate_damping_scale', {})
    powered_rates = {name for name in contract.masters if contract.joints[name]['mode'] == 'velocity'}
    if not isinstance(rate_scales, dict) or set(rate_scales) - powered_rates:
        raise ValueError('MuJoCo rate scaling must name an independent velocity joint')
    for name, scale in rate_scales.items():
        if name not in joints or type(scale) not in (int, float) or not 0. < scale <= 1.:
            raise ValueError('Invalid MuJoCo rate scale for ' + name)
    damping = contract.config.get('mujoco_joint_servo_damping', {})
    powered_positions = {name for name in contract.masters if contract.joints[name]['mode'] == 'position'}
    if not isinstance(damping, dict) or set(damping) - powered_positions:
        raise ValueError('MuJoCo servo damping must name an independent position joint')
    for name, value in damping.items():
        if (name not in joints or isinstance(value, bool) or not isinstance(value, (int, float))
                or not math.isfinite(value) or value < 0.):
            raise ValueError('Invalid MuJoCo servo damping for ' + name)
    for name, spec in contract.joints.items():
        if name in existing:
            raise ValueError('Articulation joint already controlled: '+name)
        position = spec['mode'] == 'position'
        if position and name in joints:
            # A stiff hard stop (MuJoCo's default limit time constant is
            # 20 ms): the spawn landing otherwise pushed the loaded MOLAR
            # lift several mm past its stop (2026-10-19).
            joints[name].set('solreflimit', '0.005 1')
        if contract.couplings.get(name, {}).get('passive'):
            continue
        # A speed drive applies kd * (requested - measured). Scale both
        # terms together so command units and the zero-torque speed stay fixed.
        kd = damping.get(name, spec['kd']) * rate_scales.get(name, 1.)
        gain = spec['kp'] if position else kd
        bias = '0 %g %g' % (-spec['kp'], -kd) if position else f'0 0 {-kd}'
        ET.SubElement(actuator, 'general', name=name+'_articulation', joint=name,
            gaintype='fixed', gainprm=str(gain), biastype='affine', biasprm=bias,
            ctrllimited='true', ctrlrange='%g %g'%(spec['lower'],spec['upper']),
            forcelimited='true', forcerange='%g %g'%(-spec['effort'],spec['effort']))
    return ET.tostring(root, encoding='unicode')
