"""Interpret a mobile manipulation result without requiring a running ROS graph."""
import math


def _stages(result):
    rows = result.get('stages')
    return [s for s in rows if isinstance(s, dict)] if isinstance(rows, list) else []


def _finite(value):
    return type(value) in (float, int) and math.isfinite(value)


def _pose(value, size):
    return isinstance(value, list) and len(value) == size and all(_finite(v) for v in value)


def withdrawal_verified(result):
    """Require a measured object pose and peak drift through the final base stop."""
    clears = [s for s in _stages(result) if s.get('phase') == 'clear_arrived']
    if len(clears) != 1 or clears[0].get('passed') is not True:
        return False
    clear = clears[0]
    pose = clear.get('object_final_pose')
    # The executor checks the strict limits before rounding to five decimals.
    shift, rotation = clear.get('max_release_shift_m'), clear.get('max_release_rotation_rad')
    return (_pose(pose, 7) and abs(math.hypot(*pose[3:]) - 1.) < .001
            and _finite(shift) and 0 <= shift <= .005
            and _finite(rotation) and 0 <= rotation <= round(math.radians(3), 5))


def _confirmed_shape(ready):
    """Both costmaps saw this generation of the requested polygon."""
    import numpy as np
    from .footprint_receipts import matching_shape

    try:
        polygon = np.asarray(ready['requested_xy_m'], dtype=float)
        stamp, generation, padding = ready['sim_s'], ready['generation_s'], ready['padding_m']
        if (not all(_finite(v) for v in (stamp, generation, padding)) or not 0 <= generation <= stamp
                or padding < 0 or polygon.ndim != 2 or polygon.shape[1] != 2 or len(polygon) < 3):
            return False
        padded = polygon + np.sign(polygon) * padding
        for channel, frame in [('global', 'map'), ('local', 'odom')]:
            obs = ready['observed'][channel]
            if (obs['frame'] != frame or not _finite(obs['stamp_s'])
                    or not max(stamp - 2.5, generation) <= obs['stamp_s'] <= stamp
                    or not matching_shape(padded, obs['xy_m'])):
                return False
    except (KeyError, ValueError, TypeError, IndexError, OverflowError, np.linalg.LinAlgError):
        return False
    return True


def _passage_verified(result, carry_phases):
    expected = ('passage_entry_footprint_ready', 'passage_entry_nav2',
                'passage_exit_footprint_ready', 'passage_exit_nav2')
    rows = [s for s in _stages(result) if s.get('phase') in expected + carry_phases]
    if tuple(s['phase'] for s in rows) != expected + carry_phases:
        return False
    for ready, action, kind in ((rows[0], rows[1], 'NavigateToPose'), (rows[2], rows[3], 'FollowPath')):
        if (not result.get('object') or ready.get('payload') != result['object']
                or ready.get('consumers') != ['global', 'local'] or not _confirmed_shape(ready)
                or action.get('status') != 4 or action.get('handed_over') is not False
                or action.get('action') != kind or not _pose(action.get('goal'), 3)
                or not _pose(action.get('truth'), 3)):
            return False
    start, end = rows[1]['goal'], rows[3]['goal']
    return (rows[0]['sim_s'] < rows[2]['sim_s'] and rows[0]['requested_xy_m'] == rows[2]['requested_xy_m']
            and start[0] == end[0] and start[2] == end[2] and (end[1] - start[1]) * math.sin(start[2]) > 0.)


def loaded_nav2_outcome(result):
    """Return 'handoff' or 'arrived' only for a documented loaded Nav2 leg.

    Short legs can stay on direct drive even with Nav2 selected. A canceled
    action counts only if the fetch requested control for final docking.
    """
    if result.get('transit') != 'nav2':
        return None
    phases = ('carry_footprint_ready', 'carry_nav2', 'carry_arrived')
    if any(str(s.get('phase', '')).startswith('passage_') for s in _stages(result)):
        if not _passage_verified(result, phases):
            return None
    rows = [s for s in _stages(result) if s.get('phase') in phases]
    if tuple(s['phase'] for s in rows) != phases:
        return None
    ready, goal, dock = rows
    consumers = ready.get('consumers')
    if not isinstance(consumers, list) or 'local' not in consumers or 'global' not in consumers:
        return None
    # Nav2 logs planar x, y, yaw. The later dock pose also records z.
    if not (_pose(goal.get('goal'), 3) and _pose(goal.get('truth'), 3)
            and _pose(dock.get('final_pose'), 4) and _finite(dock.get('max_carry_drift_m'))
            and dock['max_carry_drift_m'] >= 0):
        return None
    # action_msgs/GoalStatus. Keep receipt inspection usable outside ROS.
    if goal.get('status') == 4:
        return 'arrived'
    if goal.get('status') == 5 and goal.get('handed_over') is True:
        return 'handoff'
    return None


def _laser_stamp(scan, support):
    if (isinstance(scan, dict) and scan.get('support') == support and _pose(scan.get('pose'), 3)
            and type(scan.get('scans')) is int and scan['scans'] >= 2
            and type(scan.get('beams')) is int and scan['beams'] >= 30
            and _finite(scan.get('span_m')) and scan['span_m'] > 0
            and _finite(scan.get('stamp')) and scan['stamp'] > 0):
        return scan['stamp']
    return None


def _camera_window(row, after, before):
    stamps = row.get('accepted_stamps_s')
    return (_pose(stamps, 3) and after < stamps[0] < stamps[1] < stamps[2] < before
            and stamps[-1] == row.get('stamp_s') and _pose(row.get('position'), 3)
            and type(row.get('frames_used')) is int and row['frames_used'] >= len(stamps))


def localized_fetch_verified(result):
    """Check current table-guided Navigation receipts, including both departures.

    Intended for the two-table workflow with an approach in map coordinates.
    Earlier reports omit the individual image stamps and cannot show freshness.
    """
    rgbd = result.get('pose_source') == 'rgbd'
    phases = ['to_object_arrived', 'carry_laser_backoff', 'carry_nav2',
              'carry_arrived', 'clear_laser_backoff', 'clear_arrived']
    if rgbd:
        phases[:1] = ['survey', 'to_object_arrived', 'look']
    # Camera phases also write a duration-only row when the phase ends.
    rows = [s for s in _stages(result) if s.get('phase') in phases
            and (s['phase'] not in ('survey', 'look') or 'frames_used' in s)]
    if [s['phase'] for s in rows] != phases or not loaded_nav2_outcome(result) or not withdrawal_verified(result):
        return False
    by_name = dict(zip(phases, rows))
    pickup = by_name['to_object_arrived'].get('laser_alignment')
    source = pickup.get('support') if isinstance(pickup, dict) else None
    target = result.get('support')
    if not source or not target or source == target:
        return False
    end = 0.
    for arrival, backoff, support in [('to_object_arrived', 'carry_laser_backoff', source),
                                      ('carry_arrived', 'clear_laser_backoff', target)]:
        dock = by_name[arrival]
        tf = dock.get('approach_tf')
        stop = _laser_stamp(dock.get('laser_alignment'), support)
        retreat = _laser_stamp(by_name[backoff].get('reverse_alignment'), support)
        if not (isinstance(tf, dict) and tf.get('frame') and type(tf.get('samples')) is int
                and tf['samples'] > 0 and _finite(tf.get('max_age_s')) and 0 <= tf['max_age_s'] <= .45
                and _finite(tf.get('stamp')) and stop and retreat and end < tf['stamp'] < stop < retreat):
            return False
        if rgbd and support == source:
            survey, look = by_name['survey'], by_name['look']
            if not (survey.get('camera_frame') and survey['camera_frame'] == look.get('camera_frame')
                    and _camera_window(survey, 0., tf['stamp']) and _camera_window(look, stop, retreat)):
                return False
        end = retreat
    return True


def laser_arm_plans_verified(result, *, dock_base_z=None):
    """Check that the pickup and delivery plans really used the recorded scans."""
    if result.get('pose_source') != 'rgbd' or not localized_fetch_verified(result):
        return False
    plan = result.get('plan')
    if not isinstance(plan, dict):
        return False
    fits = plan.get('pickup_scans')
    if not isinstance(fits, list) or not fits:
        return False
    rows = {r.get('phase'): r for r in _stages(result) if r.get('phase') != 'look' or 'frames_used' in r}
    first = rows['look']['accepted_stamps_s'][0]
    end = rows['carry_laser_backoff']['reverse_alignment']['stamp']
    source = rows['to_object_arrived']['laser_alignment']['support']
    for fit in fits:
        if (not isinstance(fit, dict) or fit.get('support') != source
                or fit.get('reference') != result['support']
                or not _finite(fit.get('stamp')) or not first < fit['stamp'] < end
                or not _pose(fit.get('pose'), 3) or not _pose(fit.get('edge_pose'), 3)
                or type(fit.get('beams')) is not int or fit['beams'] < 30
                or type(fit.get('reference_beams')) is not int or fit['reference_beams'] < 12
                or not _finite(fit.get('reference_span_m')) or fit['reference_span_m'] < .25
                or not _finite(fit.get('lateral_interval_m')) or not 0 <= fit['lateral_interval_m'] <= .018
                or not _finite(fit.get('lateral_correction_m'))
                or abs(fit['lateral_correction_m']) > fit['lateral_interval_m']/2 + .003
                or abs(math.dist(fit['pose'][:2], fit['edge_pose'][:2]) - abs(fit['lateral_correction_m'])) > 1e-6
                or fit['pose'][2] != fit['edge_pose'][2]):
            return False
        first = fit['stamp']
    for phase, fit in [('pick', fits[-1]), ('place', rows['carry_arrived']['laser_alignment'])]:
        base = plan.get(phase + '_base_measured')
        if (not _pose(base, 4) or plan.get(phase + '_base_laser_stamp_s') != fit['stamp']
                or [base[0], base[1], base[3]] != [round(v, 4) for v in fit['pose']]):
            return False
        heights = plan.get('dock_heights')
        if dock_base_z is not None or heights is not None:
            item = heights.get(phase) if isinstance(heights, dict) else None
            if not isinstance(item, dict):
                return False
            z, observed = item.get('calibrated_m'), item.get('observed_m')
            if (not _finite(z) or not _finite(observed) or not -.02 <= z <= .02
                    or abs(z - observed) > .001 or base[2] != round(z, 4)):
                return False
            if dock_base_z is not None and (
                    not isinstance(dock_base_z, dict) or dock_base_z.get(phase) != z):
                return False
    return True


def camera_footprint_verified(result):
    """Reconstruct the projected load and compare the two stamped costmap observations.

    This is additional evidence for overhead camera missions. Earlier
    loaded_nav2_outcome and laser_arm_plans_verified records remain readable.
    """
    import numpy as np
    from .carried_payload import covers_payload, payload_envelope

    if result.get('pose_source') != 'rgbd' or not loaded_nav2_outcome(result):
        return False
    try:
        plan = result['plan']
        record = plan['payload_envelope']
        stages = _stages(result)
        rows = [s for s in stages if (s.get('phase') == 'look' and 'frames_used' in s)
                or s.get('stage') in ('close', 'lift') or s.get('phase') == 'carry_footprint_ready']
        look, close, lift, ready = rows
        if (look.get('phase') != 'look' or ready.get('phase') != 'carry_footprint_ready'
                or not result.get('object') or ready['payload'] != result['object']
                or not _pose(record['pickup_base'], 4)
                or [round(v, 4) for v in record['pickup_base']] != plan['pick_base_measured']):
            return False
        for row, key, label in [(close, 'close_tcp', 'close'), (lift, 'lift_tcp', 'lift')]:
            if (row.get('stage') != label or row.get('passed') is not True
                    or not _pose(row.get('tcp_estimate'), 3) or not _pose(record[key][0], 3)
                    or math.dist(row['tcp_estimate'], record[key][0]) > .0001):
                return False
        expected = payload_envelope(look['position'], look['position_std_bound_m'], record['close_tcp'],
                                    record['lift_tcp'], record['pickup_base'], record['size_m'])
        for key in ('rise_m', 'margin_m', 'radius_m', 'transport_m'):
            if not _finite(record[key]) or abs(record[key]-expected[key]) > 1e-8:
                return False
        center = expected['center_base_m']
        if (not _pose(record['center_base_m'], 3) or math.dist(record['center_base_m'], center) > 1e-8
                or not _pose(record['check_base_m'], 3) or not _finite(record['check_error_m'])
                or abs(math.dist(record['check_base_m'][:2], center[:2]) - record['check_error_m']) > 1e-8
                or record['check_error_m'] > expected['margin_m'] or not _finite(record['requested_lift_m'])
                or not 0. < .8 * record['requested_lift_m'] < expected['rise_m']):
            return False
        polygon = np.asarray(ready['requested_xy_m'], dtype=float)
        if not _confirmed_shape(ready) or not covers_payload(polygon, center[:2], expected['radius_m']):
            return False
    except (KeyError, ValueError, TypeError, IndexError, OverflowError, np.linalg.LinAlgError):
        return False
    return True


def encoder_carry_verified(result):
    """Reconstruct peak encoder excursion relative to the verified lift pose."""
    from .carried_payload import TRANSPORT_M, encoder_center

    if not camera_footprint_verified(result):
        return False
    try:
        envelope = result['plan']['payload_envelope']
        look, = [s for s in _stages(result) if s.get('phase') == 'look' and 'frames_used' in s]
        arrival, = [s for s in _stages(result) if s.get('phase') == 'carry_arrived']
        motion = arrival['encoder_motion']
        first, peak, last = (motion[k + '_stamp_s'] for k in ('first', 'peak', 'last'))
        if (type(motion['samples']) is not int or motion['samples'] < 2
                or not all(_finite(v) for v in (first, peak, last, motion['peak_m']))
                or not 0 <= first <= peak <= last or first == last
                or not 0 <= motion['peak_m'] <= TRANSPORT_M
                or not _pose(motion['center_base_m'], 3) or not _pose(motion['peak_center_base_m'], 3)):
            return False
        computed = encoder_center(look['position'], envelope['close_tcp'], motion['peak_tcp'],
                                  envelope['pickup_base'])
        origin = envelope['center_base_m']
        return (math.dist(computed, motion['peak_center_base_m']) <= 1e-8
                and abs(math.dist(origin, computed) - motion['peak_m']) <= 1e-8
                and math.dist(origin, motion['center_base_m']) <= motion['peak_m'] + 1e-8)
    except (KeyError, ValueError, TypeError, IndexError, OverflowError):
        return False
