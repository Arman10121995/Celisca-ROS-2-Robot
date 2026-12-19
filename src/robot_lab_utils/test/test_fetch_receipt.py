"""A selected navigation mode alone cannot confirm a loaded transit."""
import pytest

from robot_lab_utils.fetch_receipt import loaded_nav2_outcome, withdrawal_verified


@pytest.mark.parametrize('status, handoff, expected', [
    (4, False, 'arrived'), (5, True, 'handoff'), (5, False, None),
    (6, True, None), ('rejected', False, None),
])
def test_loaded_goal_requires_ordered_costmap_ack_and_docking(status, handoff, expected):
    ready = dict(phase='carry_footprint_ready', consumers=['global', 'local'])
    goal = dict(phase='carry_nav2', status=status, handed_over=handoff,
                goal=[.4, .8, 1.57], truth=[.3, .7, 0., 1.4])
    dock = dict(phase='carry_arrived', final_pose=[.4, 1.4, 0., 1.57], max_carry_drift_m=.01)
    result = dict(transit='nav2', stages=[ready, goal, dock])
    assert loaded_nav2_outcome(result) == expected
    assert loaded_nav2_outcome(dict(result, transit='straight')) is None
    for rows in ([ready, goal], [goal, ready, dock], [ready, goal, goal, dock],
                 [dict(ready, consumers=['local']), goal, dock], [ready, dict(goal, truth=None), dock],
                 [ready, goal, dict(dock, max_carry_drift_m=float('nan'))], [], None):
        assert loaded_nav2_outcome(dict(result, stages=rows)) is None


def test_withdrawal_rejects_duplicate_or_malformed_observations():
    clear = dict(phase='clear_arrived', passed=True, max_release_shift_m=.001,
                 max_release_rotation_rad=.01, object_final_pose=[0., 0., .575, 1., 0., 0., 0.])
    assert withdrawal_verified(dict(stages=[clear]))
    for rows in ([clear, clear], [None], None, [dict(clear, object_final_pose=[0.] * 7)],
                 [dict(clear, max_release_shift_m=.0051)]):
        assert not withdrawal_verified(dict(stages=rows))
