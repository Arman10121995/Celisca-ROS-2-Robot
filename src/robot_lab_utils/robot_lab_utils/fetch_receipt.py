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


def loaded_nav2_outcome(result):
    """Return 'handoff' or 'arrived' only for a documented loaded Nav2 leg.

    Short legs can stay on direct drive even with Nav2 selected. A canceled
    action counts only if the fetch requested control for final docking.
    """
    if result.get('transit') != 'nav2':
        return None
    phases = ('carry_footprint_ready', 'carry_nav2', 'carry_arrived')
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
