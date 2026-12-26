"""scripts/arm_pick_place_repeat.py and arm_camera_pick_place_repeat.py: seeded targets and the per-cycle verdict."""
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest

pytest.importorskip('rclpy')
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import arm_pick_place_check  # noqa: E402
from arm_camera_pick_place_repeat import judge as judge_camera, pose_source  # noqa: E402
from arm_pick_place_repeat import judge, placement, targets  # noqa: E402


def _turned(angle):
    return [math.cos(angle / 2), 0., 0., math.sin(angle / 2)]


def _result(dx=0., turn=0., passed=True):
    return dict(passed=passed, plan=dict(place_centre=[.5, .25, .32], place_orientation=_turned(3.1)),
                stages=[dict(stage='lift'), dict(stage='retreat', final_pose=[.5 + dx, .25, .32],
                                                 final_orientation=_turned(3.1 + turn))])


def test_targets_repeat_with_the_seed_and_stay_in_range():
    drawn = targets(3, 20, .08, .7, ['a', 'b'])
    assert drawn == targets(3, 20, .08, .7, ['a', 'b']) != targets(4, 20, .08, .7, ['a', 'b'])
    assert [support for support, _, _ in drawn[:3]] == ['a', 'b', 'a']
    assert all(abs(v) <= .08 for _, offset, _ in drawn for v in offset) and all(abs(t) <= .7 for *_, t in drawn)


def test_a_cycle_is_judged_on_position_heading_and_the_nodes_own_checks():
    error, heading = placement(_result(.004, .1))        # past pi: the difference wraps
    assert error == pytest.approx(.004) and heading == pytest.approx(.1)
    assert judge(_result(.004, .05), .01, .087)
    assert not judge(_result(.011), .01, .087)
    assert not judge(_result(turn=.1), .01, .087) and judge(_result(turn=.1), .01, .087, ignore_heading=True)
    assert not judge(_result(passed=False), .01, .087)
    assert not judge(dict(passed=False, error='no plan'), .01, .087)


def test_a_camera_move_needs_its_own_request_and_ignores_equal_cube_sides():
    asked = ('pickup_cube', 'place_table', 'rgbd')
    result = dict(_result(.004, math.pi / 2 + .05), object=asked[0], support=asked[1], pose_source='rgbd')
    passed, error, heading = judge_camera(result, *asked, .01, .087, symmetry=4)
    assert passed and error == pytest.approx(.004) and heading == pytest.approx(.05)
    assert not judge_camera(result, *asked, .01, .087)[0]                              # no symmetry declared
    assert not judge_camera(dict(result, pose_source='truth'), *asked, .01, .087, 4)[0]
    assert not judge_camera(dict(result, support='pickup_table'), *asked, .01, .087, 4)[0]
    assert judge_camera(dict(passed=False, error='no plan'), *asked, .01, .087, 4) == (False, None, None)


def test_the_moves_back_use_the_camera_only_on_request():
    assert [pose_source(i) for i in range(4)] == ['rgbd', 'truth', 'rgbd', 'truth']
    assert {pose_source(i, both_ways=True) for i in range(4)} == {'rgbd'}


@pytest.mark.parametrize('obeys', (True, False))
def test_home_uses_the_current_plant_and_reports_only_a_measured_arrival(monkeypatch, obeys):
    from robot_lab_utils import installed_assets
    monkeypatch.setattr(installed_assets, 'installed_profiles',
                        lambda _kind: {'arm': dict(articulation=dict(home=dict(lift=1.)))})
    clock, sent, measured = [0.], [], [0.]
    # Three states queued while no heartbeat arrived still name the old plant.
    ids = iter(['old'] * 3)
    arm = dict(plant_id='old', channels=[dict(name='lift', measured=0.)], active=False)

    def spin(_node, timeout_sec):
        clock[0] += timeout_sec
        arm.update(plant_id=next(ids, 'new'), channels=[dict(name='lift', measured=measured[0])])

    def command(message):
        sent.append(json.loads(message.data))
        if obeys and sent[-1]['plant_id'] == 'new':
            measured[0] = sent[-1]['targets']['lift']

    monkeypatch.setattr(arm_pick_place_check.rclpy, 'spin_once', spin)
    monkeypatch.setattr(arm_pick_place_check, 'time', SimpleNamespace(monotonic=lambda: clock[0]))
    publisher = SimpleNamespace(publish=lambda _message: None)
    assert arm_pick_place_check.move_home(None, 'arm', publisher, arm, SimpleNamespace(publish=command)) is obeys
    assert [message['plant_id'] for message in sent] == ['new']
