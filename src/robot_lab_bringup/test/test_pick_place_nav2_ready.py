"""The pick node offers Nav2 transit only once the navigation nodes are active (R5.9)."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import pytest


@pytest.fixture
def pick_place():
    pytest.importorskip('rclpy')
    path = Path(__file__).resolve().parents[1]/'scripts/urdf_pick_place.py'
    spec = importlib.util.spec_from_file_location('urdf_pick_place', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Call:
    def __init__(self, success=None):
        self.success = success

    def done(self):
        return self.success is not None

    def result(self):
        return SimpleNamespace(success=self.success)


def test_inactive_navigator_is_not_ready_until_the_manager_reports_active(pick_place):
    calls = []
    node = object.__new__(pick_place.PickPlace)
    node.nav_client = SimpleNamespace(server_is_ready=lambda: True)
    node.nav_active_client = SimpleNamespace(service_is_ready=lambda: True,
                                             call_async=lambda request: calls.append(Call()) or calls[-1])
    node.nav_active, node.nav_active_call = False, None
    assert not node._nav2_ready() and len(calls) == 1
    assert not node._nav2_ready() and len(calls) == 1      # one query in flight
    calls[-1].success = False
    assert not node._nav2_ready()
    assert not node._nav2_ready() and len(calls) == 2      # asks again
    calls[-1].success = True
    assert node._nav2_ready() and node._nav2_ready() and len(calls) == 2


def test_missing_action_server_is_never_ready(pick_place):
    node = object.__new__(pick_place.PickPlace)
    node.nav_client = SimpleNamespace(server_is_ready=lambda: False)
    node.nav_active, node.nav_active_call = True, None
    assert not node._nav2_ready()
