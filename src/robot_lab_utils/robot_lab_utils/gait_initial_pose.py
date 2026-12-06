#!/usr/bin/env python3
"""Start AMCL at the gait robot's current pose, not its spawn pose (V7, 2026-12-06).

AMCL's configured initial pose is the map pose of the odometry origin (the
spawn pose, or a saved map's recorded map -> odom). A gait robot can move
before AMCL starts: lab_snake crept 0.10 m backwards while its wave settled,
AMCL started 0.10 m ahead of truth, nav_empty's far walls never corrected
the along-track offset, and Nav2 stopped 0.12-0.21 m short of saved-map
goals. When AMCL first reports a pose, this node sends it the origin composed
with the current odom -> base transform on /initialpose, then exits.
"""
import math


def compose(origin, relative):
    """(x, y, yaw) of ``relative`` expressed in the frame placed at ``origin``."""
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return (origin[0] + c * relative[0] - s * relative[1], origin[1] + s * relative[0] + c * relative[1],
            math.atan2(math.sin(origin[2] + relative[2]), math.cos(origin[2] + relative[2])))


def main(args=None):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    class GaitInitialPose(Node):
        def __init__(self):
            super().__init__('gait_initial_pose')
            for name, value in dict(origin_x=0., origin_y=0., origin_yaw=0., global_frame='map',
                                    odom_frame='gait/odom', base_frame='gait/base_footprint',
                                    amcl_pose='/gait/amcl_pose', initial_pose='/gait/initialpose').items():
                self.declare_parameter(name, value)
            g = lambda name: self.get_parameter(name).value  # noqa: E731
            self.origin = (float(g('origin_x')), float(g('origin_y')), float(g('origin_yaw')))
            self.frames = (g('global_frame'), g('odom_frame'), g('base_frame'))
            self.buffer = Buffer()
            self.listener = TransformListener(self.buffer, self)
            self.pub = self.create_publisher(PoseWithCovarianceStamped, g('initial_pose'), 1)
            self.create_subscription(PoseWithCovarianceStamped, g('amcl_pose'), self.on_amcl, 1)
            self.done = False

        def on_amcl(self, _msg):
            if self.done:
                return
            try:
                t = self.buffer.lookup_transform(self.frames[1], self.frames[2], Time())
            except Exception as exc:
                self.get_logger().warn('No odometry pose yet: %s' % exc, throttle_duration_sec=5.)
                return
            q, p = t.transform.rotation, t.transform.translation
            relative = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            x, y, yaw = compose(self.origin, relative)
            pose = PoseWithCovarianceStamped()
            pose.header.frame_id, pose.header.stamp = self.frames[0], t.header.stamp
            pose.pose.pose.position.x, pose.pose.pose.position.y = x, y
            pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            pose.pose.covariance[0] = pose.pose.covariance[7] = .02 ** 2
            pose.pose.covariance[35] = math.radians(2.) ** 2
            self.pub.publish(pose)
            self.done = True
            self.get_logger().info('AMCL started at the current pose: odometry had moved %.3f m, %.1f deg' % (
                math.hypot(relative[0], relative[1]), math.degrees(relative[2])))

    rclpy.init(args=args)
    node = GaitInitialPose()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=.5)
        # Keep the publisher alive briefly so AMCL receives the pose.
        for _ in range(4):
            rclpy.spin_once(node, timeout_sec=.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
