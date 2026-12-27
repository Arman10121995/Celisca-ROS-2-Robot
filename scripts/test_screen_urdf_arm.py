"""Direction of the arm screen's first test move."""
import pytest

pytest.importorskip('rclpy')
from screen_urdf_arm import starts_at_stop, travel_targets  # noqa: E402


@pytest.mark.parametrize('home, low, high, at_stop', [
    (0.040, 0.0045, 0.0405, True),    # TIAGo's finger, 5 mm from its upper limit
    (0.0, -1.5, 1.5, False),
    (1.4, -1.5, 1.5, True),
    (-1.4, -1.5, 1.5, False),
    (1.3, -1.5, 1.5, False),          # 0.2 of 0.3 rad left: the usual direction stays
])
def test_joint_at_its_upper_limit_moves_down_first(home, low, high, at_stop):
    step = min(0.3, 0.5 * (high - low))
    room = (home, step, low, high)
    assert starts_at_stop(*room) is at_stop
    first, _ = travel_targets(*room, prefer_travel=starts_at_stop(*room))
    assert abs(first - home) >= 0.5 * step
    assert (first < home) is at_stop
