#!/usr/bin/env python3
"""R5.8 arm transport: an arm-mounted bench hand picks a block off one post and sets it on another, judged by truth.

For a hand on an arm (robot_lab_utils.hand_arm, e.g. asset_allegro_fer on allegro_fer_transport) on a running
launch, through the lab articulation interface only (/molar/articulation/{state,heartbeat,command}). The arm plan is
robot_lab_mujoco.hand_transport's; the hand closes in its bench module's grasp_stages(simulator) order, each for its
GRASP_SECONDS, and opens in its RELEASE_STAGES order (else every grasp joint at once for 6 s), as hand_cycle.py did
on the bench (docs/status/evidence/r58-leap-urdf-2026-12-17/hand_cycle.py). The lift is planned from the
measured finger angles once the hand has closed, the transfer from the measured hand and block after the hold, and
the departure once the hand has opened.
Every arm target carries a bounded steady-state bias, learned at home and at each stage end (a servo that holds
short of its target under the hand's weight). The lift and the hold keep the closing targets; for the transfer a finger that rested on the pick post beside the
block targets the angles it measures after the hold plus at most 0.05 rad. The set-down puts the block, where it sits in the hand after
the hold, at its place.
The block pose comes from /simulation/free_bodies, the supports (world boxes named pick_* and place_*: a post, or a
slotted support's rails) from the world file. Phases wait simulated time.

Pass (the bench checks, plus the carry and the place):
  grasp    - the block moves less than 10 mm while the hand closes
  lift     - the block rises 50 mm +- 10 mm, off its post
  hold     - over 3 s held still the block moves less than 10 mm and tilts less than 0.15 rad
  carry    - over the place post, or over the start of a side exit's slide onto it (after a clear to 120 mm), the
             block is still lifted (40 mm or more) and within 15 mm of the carried position
  placed   - lowered, the block is within 5 mm of its start height and 10 mm of its place position (the requested
             one moved by the planner's clear set-down offset, at most 10 mm)
  release  - opening and raising the hand moves the block less than 5 mm and leaves it upright (0.15 rad), and it
             stays there 3 s after the raise
  home     - the arm returns to its home within 0.05 rad
Prints the report as JSON. usage: hand_transport_cycle.py <bench module> --simulator S --description robot.urdf
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import importlib
import json
import math
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'src/robot_lab_utils'), str(ROOT/'src/robot_lab_mujoco/python')]
import numpy as np
import rclpy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty, String

from robot_lab_mujoco import hand_transport
from robot_lab_mujoco.arm_pick_place import ArmScene, Box, PlanningError, synchronised
from robot_lab_utils import hand_arm, hand_bench

PERIOD, RATE = .1, .3          # s between arm targets, rad/s (below the 0.35 rad/s servo cap), as urdf_pick_place
SETTLE_RAD, SETTLE_S = .003, 5.   # about 2 mm at the hand
REST_S, REST_RAD = .5, .001    # at rest: no arm joint moves more than this over this simulated time
CORRECTIONS, CORRECTION_RAD = 4, .05
HOME_RAD, HOME_S = .05, 60.     # the start: every joint this near its home target, within this simulated time
GRIP_SQUEEZE_RAD = .05         # a finger resting on the pick post squeezes at most this past its measured angles


def world_boxes(path):
    """Static box models of an SDF world: {name: (centre, size)} (one box collision per model)."""
    boxes = {}
    for model in ET.parse(path).getroot().iter('model'):
        size = model.find('.//collision/geometry/box/size')
        if size is None:
            continue
        pose = [float(v) for v in (model.findtext('pose') or '0 0 0 0 0 0').split()]
        boxes[model.get('name')] = (pose[:3], [float(v) for v in size.text.split()])
    return boxes


class Cycle:
    def __init__(self, args):
        self.args = args
        self.bench = importlib.import_module('robot_lab_utils.'+args.bench)
        rclpy.init()
        self.node = rclpy.create_node('hand_transport_cycle')
        self.state, self.bodies, self.sim = {}, {}, None
        self.stage, self.trace = None, open(args.trace, 'w') if args.trace else None
        self.node.create_subscription(String, '/molar/articulation/state', lambda m: self.state.update(json.loads(m.data)), 10)
        self.node.create_subscription(String, '/simulation/free_bodies', lambda m: self.bodies.update(json.loads(m.data)), 10)
        self.node.create_subscription(Clock, '/clock', self._clock, 10)
        beat = self.node.create_publisher(Empty, '/molar/articulation/heartbeat', 10)
        self.command = self.node.create_publisher(String, '/molar/articulation/command', 10)
        self.node.create_timer(.1, lambda: beat.publish(Empty()))

    def _clock(self, message):
        self.sim = message.clock.sec+message.clock.nanosec*1e-9

    def spin(self, seconds):
        while self.sim is None:
            rclpy.spin_once(self.node, timeout_sec=.05)
        end = self.sim+seconds
        while self.sim < end:
            rclpy.spin_once(self.node, timeout_sec=.02)

    def plan(self, planner, *args, **kwargs):
        """Run a hand_transport planner on a worker thread while this one keeps the heartbeat.

        A plan takes up to 3 s, and after 0.5 s without a heartbeat the articulation holds every joint at its measured
        angle. That took the squeeze from a block already in the hand: the Allegro, which has no finger under the
        block, dropped it on Isaac before the arm moved (2026-12-23)."""
        with ThreadPoolExecutor(1) as worker:
            result = worker.submit(planner, *args, **kwargs)
            while not result.done():
                rclpy.spin_once(self.node, timeout_sec=.02)
        return result.result()

    def block(self):
        name = self.args.block
        for key, pose in self.bodies.items():
            if key == name or key.startswith(name+'::') or key.endswith('/'+name):
                x, y, z, qw, qx, qy, qz = pose
                return dict(x=x, y=y, z=z, tilt=math.acos(max(-1., min(1., 1-2*(qx*qx+qy*qy)))), quat=[qw, qx, qy, qz])
        return None

    def measured(self):
        return {c['name']: c['measured'] for c in self.state.get('channels', [])}

    def send(self, targets):
        self.command.publish(String(data=json.dumps(dict(plant_id=self.state['plant_id'], targets=targets))))

    def announce(self, stage):
        """Name the stage that starts, on stderr (the GUI shows it); stdout keeps the report alone."""
        self.stage = stage
        print('stage: '+stage, file=sys.stderr, flush=True)

    def status(self):
        return dict(status=self.state.get('status'), fault=self.state.get('fault'))

    def _biased(self, target):
        """An arm target moved by the steady-state bias, inside the source bounds."""
        joints = self.contract['joints']
        return {n: min(max(v+self.bias.get(n, 0.), joints[n]['lower']), joints[n]['upper']) for n, v in target.items()}

    def _correct(self, final):
        """Move the bias by the measured residual toward ``final`` (at most CORRECTION_RAD per joint in all)."""
        measured = self.measured()
        for n in final:
            self.bias[n] = max(-CORRECTION_RAD, min(CORRECTION_RAD, self.bias.get(n, 0.)+final[n]-measured[n]))

    def rest(self):
        """Wait (at most SETTLE_S) until the arm stands still; returns (seconds waited, joint spread over REST_S).

        Being near the target is not enough: Isaac's UR10e swings through it for about 0.6 s after a stage, and a
        sample or a release taken in that swing put the block up to 9 mm off (Shadow, 2026-12-23)."""
        start, window = self.sim, []
        while True:
            measured = self.measured()
            window = [(t, m) for t, m in window if t >= self.sim-REST_S-.05]+[(self.sim, measured)]
            spread = max(max(m[n] for _t, m in window)-min(m[n] for _t, m in window) for n in self.args_arm)
            if (self.sim-window[0][0] >= REST_S and spread <= REST_RAD) or self.sim-start >= SETTLE_S:
                return self.sim-start, spread
            self.spin(.05)

    def move(self, waypoints, fingers):
        """Stream the arm waypoints at PERIOD with the hand held, then wait for the arm to come to rest.

        Steady-state bias: a servo that holds short of its target under the hand's weight (Isaac's arm, 3.5-7 mrad,
        several millimetres at the hand, so the palm met the block on the way down) gets every streamed target moved
        by a bias, learned from the measured residual at home and after each stage (CORRECTIONS rounds of 1 s at
        most), never more than CORRECTION_RAD per joint and always inside the source bounds."""
        arm = self.args_arm
        start = {n: self.measured()[n] for n in arm}
        caps = {n: self.contract['joints'][n]['max_velocity'] for n in arm}
        targets = synchronised(waypoints, start, RATE, PERIOD, caps)
        extremes, strayed = {}, None
        for number, target in enumerate(targets):
            self.send(dict(self._biased(target), **fingers))
            self.spin(PERIOD)
            self._watch(extremes)
            measured = self.measured()
            if strayed is None and any(abs(measured[n]-v) > .1 for n, v in fingers.items()):
                # The first arm pose at which a hand joint is pushed 0.1 rad off its target.
                strayed = dict(step=number, arm={n: round(measured[n], 4) for n in arm},
                               hand={n: round(measured[n], 3) for n, v in fingers.items() if abs(measured[n]-v) > .1})
        final = targets[-1]
        waited, spread = self.rest()
        error, rounds = max(abs(self.measured()[n]-final[n]) for n in arm), 0
        while error > SETTLE_RAD and rounds < CORRECTIONS:
            self._correct(final)
            self.send(dict(self._biased(final), **fingers))
            self.spin(1.); rounds += 1
            more, spread = self.rest(); waited += more
            error = max(abs(self.measured()[n]-final[n]) for n in arm)
        return dict(self.status(), extremes=extremes, strayed=strayed, targets=len(targets), settle_s=round(waited, 1),
                    rest_spread_rad=round(spread, 5),
                    corrections=rounds, bias_rad=round(max(abs(v) for v in self.bias.values()), 4),
                    error_rad=round(error, 4))

    def _watch(self, extremes):
        """Record the extremes each hand joint measures (a phase report's 'extremes')."""
        for name in self.bench.FINGER_JOINTS:
            value = round(self.measured()[name], 3)
            low, high = extremes.get(name, (value, value))
            extremes[name] = [min(low, value), max(high, value)]
        if self.trace:
            self.trace.write(json.dumps(dict(t=self.sim, stage=self.stage, block=self.block(), joints=self.measured()))+'\n')

    def hand(self, targets, seconds):
        """Send the hand targets and wait; reports the extremes each hand joint measured meanwhile."""
        self.spin(.3)
        self.send(targets)
        extremes, waited = {}, 0.
        while waited < seconds:
            self.spin(.1); waited += .1
            self._watch(extremes)
        return dict(self.status(), extremes=extremes)

    def scene(self, block):
        description = Path(self.args.description).read_text()
        from robot_lab_mujoco.mujoco_spawner import _build_mjcf_from_urdf
        import mujoco
        mjcf = _build_mjcf_from_urdf(description, {}, robot_name='hand_transport_robot')
        model = mujoco.MjModel.from_xml_string(mjcf)
        bodies = {model.body(i).name for i in range(model.nbody)}
        tool, offset, quat = hand_transport.tool_frame(description, bodies, hand_arm.ADAPTER)
        spec = hand_transport.arm_spec(self.contract, self.args_arm, self.bench.FINGER_JOINTS, tool, offset, quat)
        boxes = world_boxes(self.args.world)
        self.pick = tuple(sorted(n for n in boxes if n.startswith(self.args.pick_support)))
        self.place = tuple(sorted(n for n in boxes if n.startswith(self.args.place_support)))
        if not self.pick or not self.place:
            raise ValueError('the world has no %s* or %s* support' % (self.args.pick_support, self.args.place_support))
        obstacles = [hand_transport.support_box(n, *boxes[n]) for n in (*self.pick, *self.place)]
        if 'ground_plane' in boxes:
            obstacles.append(Box('ground_plane', boxes['ground_plane'][0], [1., 0., 0., 0.], boxes['ground_plane'][1], floor=True))
        size = boxes[self.args.block][1]
        obj = Box(self.args.block, [block['x'], block['y'], block['z']], block['quat'], size)
        return ArmScene(mjcf, spec, obstacles, obj), boxes

    def run(self):
        args, bench, report = self.args, self.bench, dict(phases={}, samples={})
        self.announce('waiting_for_home')
        deadline = time.monotonic()+180
        while time.monotonic() < deadline and not (self.state.get('initialized') and self.block()):
            rclpy.spin_once(self.node, timeout_sec=.2)
        if not self.state.get('initialized') or not self.block():
            report.update(passed=False, error='no articulation state or block truth', state=self.state.get('status'))
            return report
        self.spin(2.)
        # A robot still on its way home from the spawn pose would plan from a passing pose, and a hand joint a support
        # had caught would start pushed off its target (LEAP on the FER, 2026-12-23).
        waited = 0.
        while waited < HOME_S and self._off_home() > HOME_RAD:
            self.spin(.5); waited += .5
        report['homing'] = dict(waited_s=waited, error_rad=round(self._off_home(), 4), off_home={
            c['name']: round(c['measured']-c['target'], 4) for c in self.state['channels']
            if abs(c['target']-c['measured']) > HOME_RAD})
        if self._off_home() > HOME_RAD:
            report.update(passed=False, error='the robot did not reach its home before the cycle'); return report
        # The provisioned contract, beside the description (provision_hand_arm.py).
        self.contract = json.loads((Path(self.args.description).parent/'integration.json').read_text())['articulation']
        return self._cycle(report)

    def _off_home(self):
        return max(abs(c['target']-c['measured']) for c in self.state['channels'])

    def _cycle(self, report):
        args, bench = self.args, self.bench
        home = {c['name']: c['target'] for c in self.state['channels']}
        self.args_arm = [n for n in hand_arm.ARMS[hand_arm.arm_name(bench)].joints if n in home]
        # The steady-state bias starts from the arm's residual at home, where it has stood since the launch.
        self.bias = {}
        self._correct({n: home[n] for n in self.args_arm})
        report['home_bias_rad'] = {n: round(v, 4) for n, v in self.bias.items()}
        open_fingers = {n: home[n] for n in bench.FINGER_JOINTS}
        start = self.block(); report['samples']['start'] = start
        scene, boxes = self.scene(start)
        # A support's centre: the mean of its parts' centres (one post, or a slotted support's rails).
        pick_post = np.mean([boxes[n][0] for n in self.pick], axis=0)
        place_post = np.mean([boxes[n][0] for n in self.place], axis=0)
        report['supports'] = dict(pick=list(self.pick), place=list(self.place))
        bench_root = np.add((0., 0., hand_bench.MOUNT_HEIGHT+bench.GRASP_LIFT), bench.HAND.mount_xyz)
        offset = np.array(hand_arm.adapter_offset(bench_root, bench.BENCH_BLOCK, bench.ARM_MOUNT_XYZ))
        here = np.array([start['x'], start['y'], start['z']])
        # The block keeps its place on the post: the same offset from the place post's centre as from the pick post's.
        target = here + np.subtract(place_post, pick_post)
        report['plan_inputs'] = dict(adapter_offset=offset.round(4).tolist(), place_block=target.round(4).tolist())
        t = time.monotonic()
        self.announce('plan_approach')
        try:
            plan = self.plan(hand_transport.plan_approach, scene, self.measured(), home, open_fingers, here+offset)
        except PlanningError as error:
            report.update(passed=False, error='approach: %s' % error); return report
        report['plan_seconds'] = dict(approach=round(time.monotonic()-t, 2))
        for stage in ('above_object', 'down_to_grasp'):
            self.announce(stage)
            report['phases'][stage] = self.move(plan[stage], open_fingers)
        report['samples']['at_grasp'] = self.block()
        stages = bench.grasp_stages(args.simulator) if hasattr(bench, 'grasp_stages') else bench.GRASP_STAGES
        seconds = getattr(bench, 'GRASP_SECONDS', (5., 4.))
        for number, (stage, duration) in enumerate(zip(stages, seconds)):
            self.announce('close_%d' % number)
            report['phases']['close_%d' % number] = self.hand(stage, duration)
            report['samples']['close_%d' % number] = self.block()
        closed = self.block(); report['samples']['closed'] = closed
        measured = self.measured()
        held = {n: measured[n] for n in bench.FINGER_JOINTS}
        report['closed_joints'] = {n: round(v, 3) for n, v in held.items()}
        # The lift and the hold keep every closing target (the bench grasp's squeeze). For the transfer a finger that
        # rested on the pick post beside the block at the measured grasp (hand_transport.support_fingers) targets the
        # angles it measures after the hold plus at most GRIP_SQUEEZE_RAD toward its closing targets; the others keep
        # their closing targets. At the closing targets such a finger creeps on toward them once the block leaves the
        # post: the Allegro middle finger, which opposes the thumb, curled its tip under the block and onto the place
        # post (PyBullet, 2026-12-21). 0.05 rad still saturates a 28 Nm/rad, 0.7 Nm finger servo; holding the
        # measured angles exactly took that finger's squeeze away and the block fell (Isaac).
        closing = dict(open_fingers, **{n: v for stage in stages for n, v in stage.items()})
        scene.move_object([closed['x'], closed['y'], closed['z']], closed['quat'])
        grasp = {n: measured[n] for n in self.args_arm}
        resting = hand_transport.support_fingers(scene, grasp, held, self.pick)
        report['resting_on_post'] = sorted(resting)
        # A bench's declared sideways way off and onto the supports (hand_transport), or None.
        side_exit = getattr(bench, 'SIDE_EXIT', None)
        report['side_exit_m'] = side_exit
        try:
            lift = self.plan(hand_transport.plan_lift, scene, grasp, held, self.pick, side_exit=side_exit)
        except PlanningError as error:
            report.update(passed=False, error='lift: %s' % error); return report
        self.announce('lift')
        report['phases']['lift'] = self.move(lift['lift'], closing)
        lifted = self.block(); report['samples']['lifted'] = lifted
        holds = []
        self.announce('hold')
        for _ in range(30):
            self.spin(.1); holds.append(self.block())
        held_block = self.block(); report['samples']['held'] = held_block
        measured = self.measured()
        grip = {n: measured[n]+max(-GRIP_SQUEEZE_RAD, min(GRIP_SQUEEZE_RAD, closing[n]-measured[n]))
                if n in resting and args.carry_grip == 'resting' else closing[n] for n in closing}
        report['carry_grip'] = {n: round(v, 3) for n, v in grip.items()}
        arm_now = {n: measured[n] for n in self.args_arm}
        hand_transport.regrasp(scene, arm_now, {n: measured[n] for n in bench.FINGER_JOINTS},
                               [held_block['x'], held_block['y'], held_block['z']], held_block['quat'])
        # The adapter place that sets the block, where it now sits in the hand, at its target on the place post.
        adapter_now = scene.tcp()[0]
        block_in_hand = np.array([held_block['x'], held_block['y'], held_block['z']])-adapter_now
        t = time.monotonic()
        self.announce('plan_transfer')
        try:
            carry = self.plan(hand_transport.plan_transfer, scene, arm_now, grip, target-block_in_hand, self.pick,
                              self.place, place_contact=args.place_contact, side_exit=side_exit)
        except PlanningError as error:
            report.update(passed=False, error='transfer: %s' % error); return report
        report['plan_seconds']['transfer'] = round(time.monotonic()-t, 2)
        # The set-down point the planner chose on the place post.
        report['place_offset_m'] = [round(v, 4) for v in carry['place_offset']]
        target = target + [*carry['place_offset'], 0.]
        self.announce('clear')
        report['phases']['clear'] = self.move(carry['clear'], grip)
        self.announce('carry')
        report['phases']['carry'] = self.move(carry['carry'], grip)
        carried = self.block(); report['samples']['carried'] = carried
        self.announce('lower')
        report['phases']['lower'] = self.move(carry['lower'], grip)
        placed = self.block(); report['samples']['placed'] = placed
        for number, (group, duration, hold) in enumerate(zip(getattr(bench, 'RELEASE_STAGES', (tuple(grip),)),
                                                             getattr(bench, 'RELEASE_SECONDS', (6.,)),
                                                             getattr(bench, 'RELEASE_HOLD', ((),)))):
            targets = dict({k: home[k] for k in group}, **{k: self.measured()[k] for k in hold})
            self.announce('open_%d' % number)
            report['phases']['open_%d' % number] = self.hand(targets, duration)
            report['samples']['open_%d' % number] = self.block()
        opened = self.block()
        scene.move_object([opened['x'], opened['y'], opened['z']], opened['quat'])
        measured = self.measured()
        try:
            departure = self.plan(hand_transport.plan_departure, scene, {n: measured[n] for n in self.args_arm}, home,
                                  open_fingers, self.place)
        except PlanningError as error:
            report.update(passed=False, error='departure: %s' % error); return report
        self.announce('raise')
        report['phases']['raise'] = self.move(departure['raise'], open_fingers)
        released = self.block(); report['samples']['released'] = released
        self.spin(3.); settled = self.block(); report['samples']['settled'] = settled
        self.announce('return_home')
        report['phases']['return_home'] = self.move(departure['return_home'], open_fingers)
        measured = self.measured()
        home_error = max(abs(measured[n]-home[n]) for n in self.args_arm)

        def point(b):
            return (b['x'], b['y'], b['z'])
        carried_target = here + np.subtract(target, here)*[1, 1, 0] + [*(side_exit or (0., 0.)), 0.]
        motion = [math.dist(point(b), point(lifted)) for b in holds]
        checks = dict(
            grasp=math.dist(point(closed), point(start)) < .010,
            lift=abs((lifted['z']-start['z'])-.05) < .010,
            hold=max(motion) < .010 and max(b['tilt'] for b in holds) < .15,
            carry=carried['z']-start['z'] >= .040 and math.dist(point(carried)[:2], carried_target[:2]) < .015,
            placed=abs(placed['z']-target[2]) < .005 and math.dist(point(placed)[:2], target[:2]) < .010,
            release=math.dist(point(released), point(placed)) < .005 and released['tilt'] < .15
                    and math.dist(point(settled), point(placed)) < .005 and settled['tilt'] < .15,
            home=home_error < .05)
        checks = {name: bool(value) for name, value in checks.items()}
        report.update(checks=checks, passed=all(checks.values()),
                      rise_m=round(lifted['z']-start['z'], 4), hold_motion_m=round(max(motion), 4),
                      hold_max_tilt_rad=round(max(b['tilt'] for b in holds), 4),
                      carried_lift_m=round(carried['z']-start['z'], 4),
                      carry_error_m=round(math.dist(point(carried)[:2], carried_target[:2]), 4),
                      place_error_m=round(math.dist(point(placed), target), 4),
                      release_motion_m=round(math.dist(point(released), point(placed)), 4),
                      settled_tilt_rad=round(settled['tilt'], 4), grasp_shift_m=round(math.dist(point(closed), point(start)), 4),
                      transport_m=round(math.dist(point(settled)[:2], point(start)[:2]), 4),
                      home_error_rad=round(home_error, 4),
                      faults=[p['fault'] for p in report['phases'].values() if p.get('fault')])
        return report


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bench', help='bench hand module, e.g. allegro_bench')
    parser.add_argument('--simulator', required=True, choices=('pybullet', 'isaac', 'mujoco', 'gazebo'))
    parser.add_argument('--description', required=True, help='the provisioned robot.urdf')
    parser.add_argument('--world', default=None, help='SDF world (default: the bench hand\'s <hand>_<arm>_transport)')
    parser.add_argument('--carry-grip', choices=('resting', 'closing'), default='resting',
                        help='resting: fingers on the pick post squeeze at most 0.05 rad past their measured angles '
                             'through the transfer; closing: every joint keeps its closing target (the bench cycle)')
    parser.add_argument('--place-contact', action='store_true',
                        help='let the hand touch the place support on the way down (the bench return onto its post)')
    parser.add_argument('--block', default='grasp_block')
    parser.add_argument('--trace', help='write the block and every joint at each commanded step to this JSON-lines file')
    parser.add_argument('--pick-support', default='pick_', help='name prefix of the pick support\'s world boxes')
    parser.add_argument('--place-support', default='place_', help='name prefix of the place support\'s world boxes')
    args = parser.parse_args()
    if args.world is None:
        bench = importlib.import_module('robot_lab_utils.'+args.bench)
        name = '%s_%s_transport' % (bench.HAND.label.split()[0].lower().replace('-', ''), hand_arm.arm_name(bench))
        args.world = str(ROOT/'src/robot_lab_maps/maps'/name/'worlds'/(name+'.world'))
    report = Cycle(args).run()
    print(json.dumps(report, indent=1, default=lambda value: value.item() if hasattr(value, 'item') else str(value)))
    sys.exit(0 if report.get('passed') else 2)


if __name__ == '__main__':
    main()
