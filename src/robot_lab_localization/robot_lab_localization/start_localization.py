#!/usr/bin/env python3
"""Start a discoverable Nav2 manager once, using wall time before /clock is ready."""
import time

import rclpy
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import ManageLifecycleNodes


def start(node, timeout=75., *, group='localization', servers=('map_server', 'amcl')):
    deadline = time.monotonic() + timeout
    manager = node.create_client(ManageLifecycleNodes, f'lifecycle_manager_{group}/manage_nodes')
    clients = [node.create_client(GetState, name + '/get_state') for name in servers]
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
        raise RuntimeError(f'{group} startup was not confirmed')
    node.get_logger().info(f'{group} manager confirmed startup of {servers}')


def main():
    rclpy.init()
    node = rclpy.create_node('start_localization')
    try:
        group = node.declare_parameter('manager_group', 'localization').value
        servers = node.declare_parameter('servers', ['map_server', 'amcl']).value
        start(node, group=group, servers=servers)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
