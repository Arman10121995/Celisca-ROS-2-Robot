"""Common checks on a completed pick/place request from the GUI or ROS CLI."""
import math


def withdrawal_verified(result):
    """Require the final mobile stage and its measured object, including peak drift."""
    clears = [s for s in result.get('stages', []) if s.get('phase') == 'clear_arrived']
    if len(clears) != 1 or clears[0].get('passed') is not True:
        return False
    clear = clears[0]
    pose = clear.get('object_final_pose')
    # The executor applies the strict 5 mm limit before rounding to 5 decimals.
    try:
        return (len(pose) == 7 and all(math.isfinite(v) for v in pose)
                and abs(math.hypot(*pose[3:]) - 1.) < .001
                and 0 <= clear['max_release_shift_m'] <= .005
                and 0 <= clear['max_release_rotation_rad'] <= round(math.radians(3), 5))
    except (TypeError, KeyError):
        return False


def matches_request(result, obj, support, pose_source):
    return bool(result and result.get('passed') is True
                and result.get('object') == obj and result.get('support') == support
                and result.get('pose_source', 'truth') == pose_source)
