"""Offline localization comparisons cannot certify a delivery."""
import math

import pytest

from observe_fetch_localization import compare


def test_scan_time_truth_interpolation_and_phase_counts():
    result = compare([
        ['scan', 1., 640, 138, 'startup'],
        ['truth', 1., .1, .2, math.pi - .1, 'carry'],
        ['amcl', 1.05, .16, .2, -math.pi, 'carry'],
        ['truth', 1.1, .2, .2, -math.pi + .1, 'carry'],
        ['scan', 1.12, 640, 639, 'carry'],
        ['scan', 1.15, 640, 640, 'carry'],
        ['amcl', 1.1, .2, .22, -math.pi + .1, 'carry'],
    ])
    assert result['observations'] == dict(truth=2, amcl=2, matched=2)
    assert result['matched'][0]['yaw_error_rad'] == pytest.approx(0.)
    assert result['phases']['carry']['median_returns'] == 639.5
    assert result['phases']['carry']['median_error_m'] == pytest.approx(.015)
    assert 'median_error_m' not in result['phases']['startup']


def test_never_extrapolate_or_interpolate_across_missing_feedback():
    result = compare([
        ['truth', 1., 0., 0., 0., 'carry'],
        ['truth', 1.2, 0., 0., 0., 'carry'],
        *[['amcl', stamp, 0., 0., 0., 'carry'] for stamp in (.9, 1.1, 1.3)],
    ])
    assert result['observations']['amcl'] == 3 and not result['matched']
    assert not result['phases']


def test_reject_restarted_simulation():
    with pytest.raises(ValueError, match='clock reset'):
        compare([['truth', stamp, 0., 0., 0., 'idle'] for stamp in (10., .1)])


def test_panel_comparison_counts_only_matching_scan_times():
    rows = [['nav2_scan', 1., .021, .04], ['nav2_scan', 1., .021, .16],
            ['nav2_scan', 2., .016, .12]]
    assert compare(rows)['panel'] == dict(readings=2, matched=0)
    report = compare(rows + [['amcl', 1., .02104, 0., 0., 'carry'],
                             ['truth', 1., 0., 0., 0., 'carry']])
    assert report['panel'] == dict(readings=2, matched=1, max_difference_m=pytest.approx(.00004))
    assert report['matched'][0]['panel_age_s'] == .04
