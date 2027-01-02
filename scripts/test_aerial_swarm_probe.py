"""Measurements and verdict of the multi-drone flights."""
import copy
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import aerial_swarm_probe as probe  # noqa: E402

GOOD = dict(minimum_separation_m=2.4, steps=dict(
    {name: dict(done=True) for name in probe.STEPS},
    dispersion=dict(done=True, before=(3., 6.), after=(5.5, 5.6)),
    rendezvous=dict(done=True, before=(5.5, 5.6), after=(2.5, 2.6)),
    flocking=dict(done=True, travel_m=3.8, spread_deg=4.),
    member_loss=dict(done=True, column_m=3.)))


def _changed(step=None, **values):
    report = copy.deepcopy(GOOD)
    (report if step is None else report['steps'][step]).update(values)
    return probe.judge(report)


def test_a_complete_flight_passes():
    assert probe.judge(GOOD) == []


@pytest.mark.parametrize('step,values,start', [
    ('dispersion', dict(after=(3.5, 6.)), 'dispersion'),
    ('rendezvous', dict(after=(2.5, 3.6)), 'rendezvous'),
    ('flocking', dict(travel_m=1.), 'flocking'),
    ('flocking', dict(spread_deg=45.), 'flocking'),
    ('member_loss', dict(done=False, reason='loss noticed not within 20 s'), 'member_loss: loss noticed'),
    ('member_loss', dict(column_m=1.5), 'member_loss: 1.50 m'),
    (None, dict(minimum_separation_m=1.7), 'separation: 1.70 m'),
    (None, dict(minimum_separation_m=None), 'separation: not measured')])
def test_each_rule_can_fail_alone(step, values, start):
    failures = _changed(step, **values)
    assert len(failures) == 1 and failures[0].startswith(start)


def test_steps_after_a_failure_count_as_failed():
    report = copy.deepcopy(GOOD)
    for name in probe.STEPS[3:]:
        del report['steps'][name]
    assert probe.judge(report) == [name+': not reached' for name in probe.STEPS[3:]]


def test_measurements():
    before = {'a': (0., 0., 3.), 'b': (0., 3., 3.)}
    assert probe.distances(dict(before, c=(0., 7., 3.))) == (3., 7.)
    assert probe.slot_error(before, {'a': (0., 0., 3.), 'b': (0., 3., 3.5)}) == .5
    travel, spread = probe.flock_motion(before, {'a': (4., 0., 3.), 'b': (4., 3., 3.)})
    assert (travel, spread) == (4., 0.)
    travel, spread = probe.flock_motion(before, {'a': (2., 2., 3.), 'b': (2., 1., 3.)})
    assert travel == 2. and spread == pytest.approx(45.)
