"""Interlock probes require live movement and a fresh rejection."""
import importlib.util
import json
from pathlib import Path
from unittest.mock import Mock

import pytest

pytest.importorskip('rclpy')
from nav_msgs.msg import Odometry

spec = importlib.util.spec_from_file_location('arm_check', Path(__file__).with_name('arm_pick_place_check.py'))
checker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(checker)


@pytest.mark.parametrize('outcome', ['rejected', 'no_ack', 'transient_head', 'transient_base', 'stale'])
def test_probe_follows_carry_state_and_measured_travel(monkeypatch, outcome):
    now = 1.
    monkeypatch.setattr(checker.time, 'monotonic', lambda: now)
    head = dict(name='head_1_joint', measured=.2)
    arm = dict(channels=[head], plant_id='id', active=True, base_inhibited=True, state_monotonic=now)
    command = Mock()
    probe = checker.Probe(Mock(), arm, command, Mock())
    odom = Odometry()
    probe._odom(odom)
    probe.tick(dict(stage='above_object'))
    if outcome == 'transient_base':
        odom.pose.pose.position.x = .015
        probe._odom(odom)
        odom.pose.pose.position.x = 0.
    now += 2.1
    probe._odom(odom)
    probe.tick(dict(stage='close'))
    arm.update(active=False, base_inhibited=False, state_monotonic=now)
    state = dict(stage='carry', message='Carry paused while the arm settles.')
    probe.tick(state)
    state['message'] = 'Carry at waypoint 1 of 3.'
    odom.pose.pose.position.x = .12
    probe._odom(odom)
    probe.tick(state)
    command.publish.assert_not_called()
    odom.twist.twist.linear.x = .07
    probe._odom(odom)
    probe.tick(state)
    assert json.loads(command.publish.call_args.args[0].data)['targets']['head_1_joint'] == pytest.approx(.3)
    if outcome == 'transient_head':
        head['measured'] = .26
        probe.tick(state)
        head['measured'] = .2
    now += 2.1
    if outcome != 'stale':
        arm['state_monotonic'] = now
    if outcome != 'no_ack':
        arm['status'] = 'rejected: Requires current plant, fresh heartbeat and stopped base'
    probe.tick(state)
    command.publish.assert_called_once()
    assert probe.passed() is (outcome == 'rejected')
