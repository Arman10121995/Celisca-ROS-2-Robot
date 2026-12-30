#!/usr/bin/env python3
"""Start a discoverable localization manager once, using wall time before /clock is ready."""
import time

import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes


def start(node, timeout=75.):
    deadline = time.monotonic() + timeout
    manager = node.create_client(ManageLifecycleNodes, 'lifecycle_manager_localization/manage_nodes')
    clients = [node.create_client(GetState, name + '/get_state') for name in ('map_server', 'amcl')]
    for client in (manager, *clients):
        if not client.wait_for_service(timeout_sec=max(0., deadline - time.monotonic())):
            raise TimeoutError('Not discovered: ' + client.srv_name)

    # A discoverable service can still miss its first response during
    # participant discovery. Retry read-only probes, never a transition.
    until = time.monotonic() + 2.
    for client in clients:
        while rclpy.ok():
            pending = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, pending, timeout_sec=2.)
            if pending.done():
                if pending.result().current_state.id != State.PRIMARY_STATE_UNCONFIGURED:
                    raise RuntimeError('Unexpected state before startup: ' + client.srv_name)
                break
            client.remove_pending_request(pending)
            if time.monotonic() >= deadline:
                raise TimeoutError('No state response from ' + client.srv_name)
    while rclpy.ok() and time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.1)
    if not rclpy.ok():
        return
    pending = manager.call_async(ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP))
    rclpy.spin_until_future_complete(node, pending, timeout_sec=max(0., deadline - time.monotonic()))
    if not pending.done() or not pending.result().success:
        raise RuntimeError('Localization startup was not confirmed')
    node.get_logger().info('Localization manager confirmed map server and AMCL startup')


def main():
    rclpy.init()
    node = rclpy.create_node('start_localization')
    try:
        start(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
