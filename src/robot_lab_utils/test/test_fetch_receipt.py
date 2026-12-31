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


def test_load_follows_tool_rotation_and_reserves_the_entire_diagonal():
    import math
    import numpy as np
    from robot_lab_utils.carried_payload import covers_payload, payload_envelope

    close = ([0., 0., .55], np.eye(3))
    lifted = ([.5, 0., .6], [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
    params = (close, lifted, [0., 0., 0., 0.], [.04, .04, .09])
    envelope = payload_envelope([.02, 0., .54], .009, *params)
    assert envelope['center_base_m'] == pytest.approx([.5, .02, .59])
    assert envelope['rise_m'] == pytest.approx(.05)
    assert envelope['radius_m'] == pytest.approx(.5 * math.hypot(.04, .04, .09) + .018 + .03)
    ring = envelope['bounds_xy_m']
    assert covers_payload(ring, [.5, .02], envelope['radius_m'])
    assert not covers_payload(ring, [.5, .02], envelope['radius_m'] + .001)
    for invalid in [ring[::-1], ring[:2], ring[::2] + ring[1::2], ring + [ring[0]]]:
        assert not covers_payload(invalid, [.5, .02], envelope['radius_m'])
    for uncertainty in [float('nan'), -.001, .013, True]:
        with pytest.raises(ValueError):
            payload_envelope([.02, 0., .54], uncertainty, *params)
    with pytest.raises(ValueError, match='rotation'):
        payload_envelope([.02, 0., .54], .009, (close[0], -np.eye(3)), *params[1:])


def test_load_receipt_reconstructs_camera_center_and_two_oriented_costmaps():
    import numpy as np
    from robot_lab_utils.carried_payload import payload_envelope
    from robot_lab_utils.fetch_receipt import camera_footprint_verified
    from robot_lab_utils.footprint_receipts import FootprintReceipts

    close = [[.45, 0., .57], np.eye(3).tolist()]
    lifted = [[.45, 0., .62], np.eye(3).tolist()]
    base, size = [0., 0., 0., 0.], [.04, .04, .09]
    point = [.45, 0., .54]
    envelope = payload_envelope(point, .007, close, lifted, base, size)
    envelope.update(close_tcp=close, lift_tcp=lifted, pickup_base=base, size_m=size,
                    check_base_m=[.45, 0., .59], check_error_m=0., requested_lift_m=.05)
    receipts = FootprintReceipts()
    receipts.expect([[-.3, -.3], [.6, -.3], [.6, .3], [-.3, .3]], 4., 'can')
    for consumer, frame in [('global', 'map'), ('local', 'odom')]:
        actual = receipts.expected @ np.array([[0., -1.], [1., 0.]]) + [2., 4.]
        assert receipts.observe(consumer, frame, 4.1, actual, 4.2)
    ready = dict(phase='carry_footprint_ready', sim_s=4.2, consumers=sorted(receipts.received),
                 observed=receipts.observed, requested_xy_m=receipts.requested.tolist(), payload='can',
                 generation_s=4., padding_m=receipts.padding)
    look = dict(phase='look', frames_used=3, position=point, position_std_bound_m=.007)
    result = dict(object='can', pose_source='rgbd', transit='nav2',
                  plan=dict(payload_envelope=envelope, pick_base_measured=base),
                  stages=[look, dict(stage='close', passed=True, tcp_estimate=close[0]),
                          dict(stage='lift', passed=True, tcp_estimate=lifted[0]), ready,
                          dict(phase='carry_nav2', status=4, handed_over=False,
                               goal=[.4, .8, 1.57], truth=[.3, .7, 1.4]),
                          dict(phase='carry_arrived', final_pose=[.4, 1.4, 0., 1.57], max_carry_drift_m=.01)])
    assert camera_footprint_verified(result)
    from robot_lab_utils.fetch_receipt import encoder_carry_verified
    assert not encoder_carry_verified(result)  # previous receipts establish only the lift footprint
    motion = result['stages'][-1]['encoder_motion'] = dict(
        samples=3, first_stamp_s=11., peak_stamp_s=12., last_stamp_s=13.,
        center_base_m=[.451, 0., .59], peak_center_base_m=[.453, 0., .59], peak_m=.003,
        peak_tcp=[[.453, 0., .62], lifted[1]])
    assert encoder_carry_verified(result)
    for key, value in [('peak_m', .004), ('peak_tcp', lifted), ('peak_stamp_s', 14.), ('samples', 1),
                       ('center_base_m', [.48, 0., .59]), ('peak_center_base_m', [.44, 0., .59])]:
        previous = motion[key]
        motion[key] = value
        assert not encoder_carry_verified(result)
        motion[key] = previous
    for source, key, value in [(look, 'position', [.49, 0., .54]), (envelope, 'radius_m', .005),
                               (ready, 'sim_s', 7.), (ready, 'payload', 'box'), (ready, 'observed', {}),
                               (ready, 'requested_xy_m', [[0., 0.]]), (receipts.observed['local'], 'frame', 'map'),
                               (receipts.observed['global'], 'xy_m', [[1., 2.]] * 4)]:
        previous = source[key]
        source[key] = value
        assert not camera_footprint_verified(result)
        source[key] = previous
    receipts.expect(receipts.requested, 5., 'other')
    assert not receipts.observed


def test_doorway_handoff_requires_both_actions_and_both_costmaps_at_each_end():
    from copy import deepcopy
    from robot_lab_utils.footprint_receipts import FootprintReceipts

    receipts = FootprintReceipts(padding=.03)
    shape = [[-.3, -.3], [.6, -.3], [.6, .3], [-.3, .3]]
    receipts.expect(shape, 4., 'block')
    stages = []
    for side, stamp, y, action in [('entry', 5., 1.05, 'NavigateToPose'), ('exit', 9., 3.15, 'FollowPath')]:
        for consumer, frame in [('global', 'map'), ('local', 'odom')]:
            assert receipts.observe(consumer, frame, stamp, receipts.expected, stamp)
        stages.append(dict(phase=f'passage_{side}_footprint_ready', sim_s=stamp,
                           observed=deepcopy(receipts.observed), consumers=['global', 'local'],
                           requested_xy_m=shape, generation_s=4., padding_m=.03, payload='block'))
        stages.append(dict(phase=f'passage_{side}_nav2', action=action, goal=[-.4, y, 1.57],
                           truth=[-.39, y, 1.58], status=4, handed_over=False))
    stages.extend([dict(phase='carry_footprint_ready', consumers=['global', 'local']),
                   dict(phase='carry_nav2', status=5, handed_over=True, goal=[.4, 3.5, 1.57], truth=[.3, 3.4, 1.4]),
                   dict(phase='carry_arrived', final_pose=[.4, 4., 0., 1.57], max_carry_drift_m=.01)])
    result = dict(object='block', transit='nav2', stages=stages)
    assert loaded_nav2_outcome(result) == 'handoff'
    for index, key, value in [(0, 'observed', {}), (1, 'status', 6), (2, 'sim_s', 14.),
                              (3, 'action', 'NavigateToPose'), (3, 'handed_over', True)]:
        bad = deepcopy(result)
        bad['stages'][index][key] = value
        assert loaded_nav2_outcome(bad) is None


def test_room_delivery_badges_have_matching_loaded_passage_receipts():
    import json
    from pathlib import Path
    import yaml

    root = Path(__file__).resolve().parents[3]
    overlays = root / 'src/robot_lab_robots/config/installed_overlays.yaml'
    robots = yaml.safe_load(overlays.read_text())['robots']
    for robot in ('asset_pal_tiago', 'asset_hello_stretch3'):
        screens = [row for row in robots[robot]['runtime_screens']
                   if 'mobile_fetch_lab_rooms' in row['maps'] and row['mode'] == 'nav']
        assert screens
        for row in screens:
            assert row['reports']
            for path in row['reports']:
                receipt = json.loads((root / path).read_text())
                result = receipt['result']
                assert receipt['passed'] and receipt['robot'] == robot
                assert receipt['mode'] == row['mode'] and receipt['map'] in row['maps']
                assert receipt['simulator'] == row['backend']
                assert result['model_sha256'] == row['model_sha256']
                assert result['pose_source'] == 'rgbd'
                assert loaded_nav2_outcome(result) == 'handoff'
                assert withdrawal_verified(result)
                assert {'passage_entry_nav2', 'passage_exit_nav2'} <= {
                    stage.get('phase') for stage in result['stages'] if stage.get('status') == 4}
