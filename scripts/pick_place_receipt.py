"""Common checks on a completed pick/place request from the GUI or ROS CLI."""
from robot_lab_utils.fetch_receipt import laser_arm_plans_verified, loaded_nav2_outcome, localized_fetch_verified, withdrawal_verified

__all__ = ['laser_arm_plans_verified', 'loaded_nav2_outcome', 'localized_fetch_verified', 'matches_request', 'withdrawal_verified']


def matches_request(result, obj, support, pose_source):
    return bool(result and result.get('passed') is True
                and result.get('object') == obj and result.get('support') == support
                and result.get('pose_source', 'truth') == pose_source)
