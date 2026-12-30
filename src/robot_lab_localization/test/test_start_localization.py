"""Probe reads may retry. A transition with a missing response must never be replayed."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip('nav2_msgs')
from lifecycle_msgs.msg import State
from nav2_msgs.srv import ManageLifecycleNodes
from robot_lab_localization import start_localization as startup


def response(payload=None):
    return SimpleNamespace(done=lambda: payload is not None, result=lambda: payload)


@pytest.mark.parametrize('active,ack', [(False, True), (False, False), (True, True)])
def test_start_once_after_both_servers_answer(monkeypatch, active, ack):
    node = Mock()
    manager, grid, amcl = Mock(), Mock(), Mock()
    manager.srv_name = "lifecycle_manager_localization/manage_nodes"
    grid.srv_name = "map_server/get_state"
    amcl.srv_name = "amcl/get_state"
    node.create_client.side_effect = [manager, grid, amcl]
    manager.call_async.return_value = response(SimpleNamespace(success=True) if ack else None)
    ready = response(SimpleNamespace(current_state=State(id=State.PRIMARY_STATE_UNCONFIGURED)))
    dropped = response()
    grid.call_async.side_effect = [dropped, ready]
    amcl.call_async.return_value = (response(SimpleNamespace(current_state=State(id=State.PRIMARY_STATE_ACTIVE)))
                                    if active else ready)
    monkeypatch.setattr(startup, 'time', SimpleNamespace(monotonic=iter(range(80)).__next__))
    monkeypatch.setattr(startup.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(startup.rclpy, 'spin_until_future_complete', Mock())
    monkeypatch.setattr(startup.rclpy, 'spin_once', Mock())
    if active or not ack:
        with pytest.raises(RuntimeError):
            startup.start(node)
    else:
        startup.start(node)
    grid.remove_pending_request.assert_called_once_with(dropped)
    if active:
        manager.call_async.assert_not_called()
    else:
        manager.call_async.assert_called_once_with(
            ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP))
