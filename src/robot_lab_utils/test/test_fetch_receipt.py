"""A selected navigation mode alone cannot confirm a loaded transit."""
import pytest

from robot_lab_utils.fetch_receipt import loaded_nav2_outcome, localized_fetch_verified, withdrawal_verified


@pytest.mark.parametrize('status, handoff, expected', [
    (4, False, 'arrived'), (5, True, 'handoff'), (5, False, None),
    (6, True, None), ('rejected', False, None),
])
def test_loaded_goal_requires_ordered_costmap_ack_and_docking(status, handoff, expected):
    ready = dict(phase='carry_footprint_ready', consumers=['global', 'local'])
    goal = dict(phase='carry_nav2', status=status, handed_over=handoff,
                goal=[.4, .8, 1.57], truth=[.3, .7, 1.4])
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


def test_localized_receipt_binds_camera_and_table_observations_to_the_correct_leg():
    def view(phase, start):
        return dict(phase=phase, frames_used=4, camera_frame='overhead', position=[1., 0., .54],
                    accepted_stamps_s=[start, start+1, start+2], stamp_s=start+2)

    def edge(support, stamp):
        return dict(stamp=stamp, scans=20, beams=105, span_m=.98, pose=[.5, 0., 0.], support=support)

    def dock(phase, support, stamp):
        return dict(phase=phase, approach_tf=dict(frame='base', samples=5, max_age_s=.04, stamp=stamp-1),
                    laser_alignment=edge(support, stamp), final_pose=[.5, .2, 0., 0.], max_carry_drift_m=.02)

    pickup = dock('to_object_arrived', 'source', 6)
    look = view('look', 7)
    delivery = dock('carry_arrived', 'destination', 18)
    rows = [view('survey', 1), dict(phase='survey', seconds=1.), pickup, look, dict(phase='look', seconds=1.),
            dict(phase='carry_laser_backoff', reverse_alignment=edge('source', 12)),
            dict(phase='carry_footprint_ready', consumers=['local', 'global']),
            dict(phase='carry_nav2', status=5, handed_over=True, goal=[.5, .3, 0.], truth=[.4, .2, 0.]),
            delivery, dict(phase='clear_laser_backoff', reverse_alignment=edge('destination', 20)),
            dict(phase='clear_arrived', passed=True, max_release_shift_m=.002,
                 max_release_rotation_rad=.01, object_final_pose=[.5, .2, .54, 1., 0., 0., 0.])]
    result = dict(stages=rows, pose_source='rgbd', transit='nav2', support='destination')
    assert localized_fetch_verified(result)
    from robot_lab_utils.fetch_receipt import laser_arm_plans_verified
    assert not laser_arm_plans_verified(result)
    fit = dict(edge('source', 9), reference='destination', reference_beams=20,
               reference_span_m=.6, lateral_interval_m=.01, lateral_correction_m=.003,
               edge_pose=[.5, -.003, 0.])
    plan = dict(pickup_scans=[fit], pick_base_measured=[.5, 0., -.003, 0.],
                place_base_measured=[.5, 0., -.003, 0.], pick_base_laser_stamp_s=9, place_base_laser_stamp_s=18)
    assert laser_arm_plans_verified(dict(result, plan=plan))
    z = {'pick': -.003, 'place': -.003}
    assert not laser_arm_plans_verified(dict(result, plan=plan), dock_base_z=z)
    heights = {k: dict(calibrated_m=v, observed_m=v+.0001) for k, v in z.items()}
    calibrated = dict(result, plan=dict(plan, dock_heights=heights))
    assert laser_arm_plans_verified(calibrated, dock_base_z=z)
    assert not laser_arm_plans_verified(calibrated, dock_base_z=dict(z, pick=-.002))
    heights['place']['observed_m'] = -.005
    assert not laser_arm_plans_verified(calibrated, dock_base_z=z)
    for fault in [dict(reference_beams=11), dict(stamp=7), dict(reference='source'),
                  dict(lateral_correction_m=.004), dict(edge_pose=[.5, -.003, 1.])]:
        assert not laser_arm_plans_verified(dict(result, plan=dict(plan, pickup_scans=[dict(fit, **fault)])))
    for fault in [dict(pick_base_measured=[.5, .001, -.003, 0.]), dict(place_base_laser_stamp_s=17),
                  dict(pickup_scans=[fit, fit])]:
        assert not laser_arm_plans_verified(dict(result, plan=dict(plan, **fault)))
    no_images = [s for s in rows if s['phase'] not in ('survey', 'look')]
    assert localized_fetch_verified(dict(result, stages=no_images, pose_source='truth'))
    assert not localized_fetch_verified(dict(result, stages=no_images))
    for index, replacement in [
        (2, dict(pickup, approach_tf=None)),
        (3, view('look', 6)),
        (3, dict(look, accepted_stamps_s=[7, 7, 9])),
        (3, dict(look, camera_frame='another')),
        (5, dict(rows[5], reverse_alignment=edge('destination', 12))),
        (8, dict(delivery, approach_tf=dict(delivery['approach_tf'], max_age_s=.46))),
        (8, dict(delivery, laser_alignment=edge('destination', float('nan')))),
        (9, dict(rows[9], reverse_alignment=edge('destination', 17))),
    ]:
        broken = rows.copy()
        broken[index] = replacement
        assert not localized_fetch_verified(dict(result, stages=broken))
