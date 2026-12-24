"""Closing a gripper without pad contacts: stopped fingers must first have moved (R5.7)."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def pick_place():
    pytest.importorskip('rclpy')
    path = Path(__file__).resolve().parents[1]/'scripts/urdf_pick_place.py'
    spec = importlib.util.spec_from_file_location('urdf_pick_place', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _settled_at(module, name, opening, **spec):
    """First time (s) the stage settles while the fingers follow ``opening(t)``."""
    node = object.__new__(module.PickPlace)
    node.spec = SimpleNamespace(**{**dict(pad_geoms={}, pad_reach=(), finger_joints=['finger']), **spec})
    node.task, node.state = {}, {}
    stage = dict(name=name, targets=[{}], finger_goal=dict(finger=0.))
    for i in range(60):
        t = i/10
        node.measured = lambda t=t: dict(finger=opening(t))
        node._settle_clock = lambda t=t: (t, 0.)
        if node._settled(stage):
            return t


def test_close_waits_for_fingers_that_start_late(pick_place):
    # Still open for 2 s, then closes on a 40 mm part (half gap 0.02 m).
    late = lambda t: max(.02, .04 - .025*max(0., t - 2.))
    assert _settled_at(pick_place, 'close', late) >= 2.8 + pick_place.FINGER_STILL_WINDOW - .1
    assert _settled_at(pick_place, 'lift', late) < 2.
    assert _settled_at(pick_place, 'close', lambda t: .04) is None


def test_a_linkage_is_still_by_the_travel_of_its_pads(pick_place):
    # 0.11 m of gap per radian: 3 mrad of jitter is 0.3 mm at the pads, 8 mrad is 0.9 mm.
    linkage = dict(pad_reach=((0., .01), (.08, 0.)), aperture=((.8, 0.), (.4, .044), (0., .08)))
    jitter = lambda size: lambda t: .45 + size/2*(-1)**round(10*t)
    assert _settled_at(pick_place, 'lift', jitter(.003), **linkage) is not None
    assert _settled_at(pick_place, 'lift', jitter(.008), **linkage) is None
    assert _settled_at(pick_place, 'lift', jitter(.003)) is None


def test_a_slow_simulator_still_reads_resting_fingers_as_stopped(pick_place, monkeypatch):
    # Ticks every 0.1 s of simulation, at 0.4 of real time 0.25 s apart.
    node = object.__new__(pick_place.PickPlace)
    node.spec = SimpleNamespace(pad_geoms={}, pad_reach=(), finger_joints=['finger'])
    node.task, node.state = dict(stage_started=0., stage_started_sim=20.), {}
    node.measured = lambda: dict(finger=.02)
    stage = dict(name='lift', targets=[{}], finger_goal=dict(finger=0.))

    def settles_after(rate):
        node.task.pop('finger_history', None)
        for tick in range(300):
            monkeypatch.setattr(pick_place, '_now', lambda: tick*.1/rate)
            node._sim_seconds = lambda: 20. + tick*.1
            if node._settled(stage):
                return tick*.1

    assert settles_after(.3) == settles_after(1.) == pytest.approx(1.1)


def _closing_node(module, clock, monkeypatch):
    """A metered close, advanced tick by tick by ``node._advance()``."""
    monkeypatch.setattr(module, '_now', lambda: clock[0])
    node = object.__new__(module.PickPlace)
    node.spec = SimpleNamespace(pad_geoms={}, pad_reach=(), finger_joints=['finger'],
                                aperture=((.8, 0.), (0., .08)))
    node.stopping_nav, node.mobile, node.message = None, None, ''
    node.steady_command_timer, node.close_max_deflection, node.close_pad_force = False, None, None
    node.heartbeat_pub = SimpleNamespace(publish=lambda _message: None)
    node.state, node.truth = {}, dict(cube=[0.]*7)
    node.finished, node.commands = [], []
    node._finish = lambda outcome, message: node.finished.append((outcome, message))
    node._trace = lambda task: None
    node._sim_seconds = node._drive_clock = lambda: clock[0]
    node._send = lambda targets: node.commands.append(dict(targets))
    node._check = lambda task, name: node.finished.append(('settled', name))
    stage = dict(name='close', targets=[{}], finger_goal=dict(finger=.45), fingers=dict(finger=.45))
    node.task = dict(object='cube', phases=[dict(kind='arm', name='pick')], phase_index=0, stages=[stage],
                     index=0, step=0, stage_started=0., stage_started_sim=0.)
    return node


def test_a_metered_close_compares_with_the_fingers_before_its_first_command(pick_place, monkeypatch):
    # The fingers follow the metered reference and rest on the part well before it
    # reaches its goal, so nothing moves while the settle check watches them.
    clock = [0.]
    node = _closing_node(pick_place, clock, monkeypatch)
    node.measured = lambda: dict(finger=min(.40, node.commands[-1]['finger'] if node.commands else 0.))
    for tick in range(280):
        clock[0] = tick*.1
        node.state_at = node.truth_at = clock[0]
        node._advance()
        if node.finished:
            break
    assert node.finished == [('settled', 'close')]


def test_a_latched_fault_is_named_in_the_result(pick_place, monkeypatch):
    clock = [0.]
    node = _closing_node(pick_place, clock, monkeypatch)
    node.state_at = node.truth_at = 0.
    node.state = dict(fault='Measured articulation outside source bounds: finger', status='rejected: Requires current plant')
    node._advance()
    assert node.finished == [('failed', 'articulation state stale or faulted: '
                              'Measured articulation outside source bounds: finger')]
