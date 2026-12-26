from types import SimpleNamespace as Record

import pytest

from nav_clock_window import measure


def cmd(t, v):
    return '/cmd_vel', int(t*1e9), Record(linear=Record(x=v, y=0.), angular=Record(z=0.))


def clock(t, seconds):
    return '/clock', int(t*1e9), Record(clock=Record(sec=seconds, nanosec=0))


def test_includes_stop_but_excludes_startup_and_shutdown():
    result = measure([clock(0, 0), cmd(1, 0), cmd(2, 1), clock(2.1, 2), cmd(3, 0),
                      clock(4, 3), clock(6.1, 4), cmd(6.2, -1), clock(7, 9), cmd(8, 0)])
    assert result['rtf'] == .5
    assert (result['clock_messages'], result['commands']) == (3, 2)


@pytest.mark.parametrize('bad', [
    [cmd(0, 0), clock(1, 1), clock(2, 2), cmd(3, 0)],
    [cmd(0, 1), clock(1, 1), cmd(3, 1)],
    [cmd(0, 1), clock(1, 1), clock(2, 0), clock(3, 2), cmd(4, 1)],
    [cmd(0, 1), clock(2, 1), clock(1, 2), cmd(3, 1)],
    [cmd(0, 1), clock(1, 1), clock(2, 1), cmd(3, 1)],
    [cmd(0, 1), clock(1, 1), clock(2, 2), cmd(3, float('nan'))],
])
def test_no_valid_window(bad):
    with pytest.raises(ValueError):
        measure(bad)
