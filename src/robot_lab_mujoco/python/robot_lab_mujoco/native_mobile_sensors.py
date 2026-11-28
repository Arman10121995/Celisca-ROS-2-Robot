"""Native Stretch sensors and dynamic full-body navigation footprint.

RGB-D uses the authored camera and its fovy; lidar originates at the authored
laser body with an explicit lab mount offset. Odometry/IMU are simulator-state
measurements, the same truth-bootstrap contract as alternate wheel backends.
They do not establish independent state-estimator accuracy.
"""
import math

import numpy as np
from geometry_msgs.msg import Point32, Polygon, PolygonStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
from std_msgs.msg import Bool

from robot_lab_utils.camera_msgs import camera_info_msg, image_msg
from robot_lab_utils.camera_model import NATIVE_CAMERA_OPTICAL_FRAME, NATIVE_CAMERA_SCENE_OPTICAL_FRAME
from robot_lab_utils.native_mjcf_assets import body_frame


class NativeMobileSensors:
    def __init__(self, node, task):
        self.node, self.model, self.data, self.mj = node, node.model, node.data, node.mujoco
        self.task = task
        self.base = node.mobile.base
        self.laser = self.mj.mj_name2id(self.model, self.mj.mjtObj.mjOBJ_BODY, 'laser')
        self.camera = self.mj.mj_name2id(self.model, self.mj.mjtObj.mjOBJ_CAMERA,
            'd435i_camera_rgb' if node.mobile.variant == 'stretch_3' else 'camera_rgb')
        if self.laser < 0 or self.camera < 0:
            raise ValueError('Native Stretch sensor mounting/camera missing')
        self.frame = body_frame(self.base)
        self.scan_pub = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.odom_pub = node.create_publisher(Odometry, '/odom/ground_truth', 10)
        self.imu_pub = node.create_publisher(Imu, '/imu/out', 10)
        self.rgb_pub = node.create_publisher(Image, '/oakd/rgb/image_raw', qos_profile_sensor_data)
        self.depth_pub = node.create_publisher(Image, '/oakd/depth/image_raw', qos_profile_sensor_data)
        self.info_pub = node.create_publisher(CameraInfo, '/oakd/rgb/camera_info', qos_profile_sensor_data)
        self.ready_pub = node.create_publisher(Bool, '/robot_lab/native_sensors_ready',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.footprints = [node.create_publisher(Polygon, topic, 10) for topic in
                          ('/local_costmap/footprint', '/global_costmap/footprint')]
        from robot_lab_utils.footprint_receipts import FootprintReceipts
        self.footprint_receipts = FootprintReceipts(padding=.01)
        for consumer in ('local','global'):
            node.create_subscription(PolygonStamped,'/'+consumer+'_costmap/published_footprint',
                lambda message,name=consumer:self.receive_footprint(name,message),10)
        self.last_scan, self.last_camera, self.last_footprint = -math.inf, -math.inf, -math.inf
        self.scan_count, self.camera_count = 0, 0
        self.width=int(node.get_parameter('native_camera_width').value)
        self.height=int(node.get_parameter('native_camera_height').value)
        if not 160<=self.width<=1280 or not 120<=self.height<=960:
            raise ValueError('Native camera dimensions must be 160–1280 by 120–960')
        self.renderer = None
        self.camera_error = ''
        angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        self.directions = np.stack((np.cos(angles), np.sin(angles), np.zeros(360)), axis=1)

    def receive_footprint(self,consumer,message):
        stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        self.footprint_receipts.observe(consumer,message.header.frame_id,stamp,
            [[p.x,p.y] for p in message.polygon.points],float(self.data.time))

    def static_mounts(self, stamp):
        laser = TransformStamped()
        laser.header.stamp, laser.header.frame_id = stamp, body_frame(self.laser)
        laser.child_frame_id = 'native_laser_frame'
        laser.transform.translation.z = .035
        laser.transform.rotation.w = 1.
        camera = TransformStamped()
        camera.header.stamp, camera.header.frame_id = stamp, body_frame(int(self.model.cam_bodyid[self.camera]))
        camera.child_frame_id = NATIVE_CAMERA_OPTICAL_FRAME
        camera.transform.translation.x, camera.transform.translation.y, camera.transform.translation.z = map(float, self.model.cam_pos[self.camera])
        quaternion = np.zeros(4)
        self.mj.mju_mulQuat(quaternion, self.model.cam_quat[self.camera], np.array([0., 1., 0., 0.]))
        camera.transform.rotation.w, camera.transform.rotation.x, camera.transform.rotation.y, camera.transform.rotation.z = map(float, quaternion)
        transforms = [laser, camera]
        if self.task != 'display':
            # Nav2 owns odom -> base. The detector still needs camera poses
            # in the simulator scene for exact collision-aware reach targets.
            scene_camera = TransformStamped()
            scene_camera.header.stamp, scene_camera.header.frame_id = stamp, body_frame(0)
            scene_camera.child_frame_id = NATIVE_CAMERA_SCENE_OPTICAL_FRAME
            scene_camera.transform.translation.x, scene_camera.transform.translation.y, scene_camera.transform.translation.z = map(
                float, self.data.cam_xpos[self.camera])
            world_camera = np.zeros(4)
            self.mj.mju_mat2Quat(world_camera, self.data.cam_xmat[self.camera])
            self.mj.mju_mulQuat(quaternion, world_camera, np.array([0., 1., 0., 0.]))
            scene_camera.transform.rotation.w, scene_camera.transform.rotation.x, scene_camera.transform.rotation.y, scene_camera.transform.rotation.z = map(
                float, quaternion)
            transforms.append(scene_camera)
        self.node.tf.sendTransform(transforms)

    def publish(self, stamp):
        self.static_mounts(stamp)
        velocity = self.node.mobile.measured_twist()
        odometry = Odometry()
        odometry.header.stamp, odometry.header.frame_id, odometry.child_frame_id = stamp, 'odom', self.frame
        p, q = odometry.pose.pose.position, odometry.pose.pose.orientation
        p.x, p.y, p.z = map(float, self.data.xpos[self.base])
        q.w, q.x, q.y, q.z = map(float, self.data.xquat[self.base])
        odometry.twist.twist.angular.x, odometry.twist.twist.angular.y, odometry.twist.twist.angular.z = map(float, velocity[:3])
        odometry.twist.twist.linear.x, odometry.twist.twist.linear.y, odometry.twist.twist.linear.z = map(float, velocity[3:])
        for index in (0, 7, 14, 21, 28, 35):
            odometry.pose.covariance[index] = 1e-4
            odometry.twist.covariance[index] = 1e-3
        self.odom_pub.publish(odometry)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, self.frame
        imu.orientation, imu.angular_velocity = odometry.pose.pose.orientation, odometry.twist.twist.angular
        imu.orientation_covariance = [1e-4, 0., 0., 0., 1e-4, 0., 0., 0., 1e-4]
        imu.angular_velocity_covariance = [1e-3, 0., 0., 0., 1e-3, 0., 0., 0., 1e-3]
        imu.linear_acceleration_covariance[0] = -1.
        self.imu_pub.publish(imu)
        if self.data.time-self.last_scan >= .2-1e-9:
            self.last_scan = self.data.time
            self.scan(stamp)
        if self.data.time-self.last_camera >= .2-1e-9:
            self.last_camera = self.data.time
            try:
                self.rgbd(stamp)
                self.camera_error = ''
            except Exception as exc:
                # Keep lidar/Drive alive while a camera installation fault is
                # visible and the 3D workflow remains unready.
                self.camera_error = str(exc)
                self.node.get_logger().error('Native camera unavailable: '+str(exc), throttle_duration_sec=5.)
        if self.data.time-self.last_footprint >= .5-1e-9:
            self.last_footprint = self.data.time
            self.footprint()
        self.ready_pub.publish(Bool(data=self.scan_count >= 2 and
            (self.task != '3d_slam' or self.camera_count >= 1 and not self.camera_error)))

    def scan(self, stamp):
        rotation = self.data.xmat[self.laser].reshape(3, 3)
        origin = self.data.xpos[self.laser]+rotation @ [0., 0., .035]
        directions = np.ascontiguousarray(self.directions @ rotation.T).ravel()
        hits, distances = np.empty(360, dtype=np.int32), np.empty(360)
        self.mj.mj_multiRay(self.model, self.data, origin, directions,
            np.array([1, 1, 0, 1, 0, 0], dtype=np.uint8), True, self.laser,
            hits, distances, None, 360, 15.)
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = stamp, 'native_laser_frame'
        scan.angle_min, scan.angle_increment = -math.pi, 2*math.pi/360
        scan.angle_max = scan.angle_min+359*scan.angle_increment
        scan.range_min, scan.range_max, scan.scan_time = .08, 15., .2
        hit_rays = np.flatnonzero(hits >= 0)
        hit_bodies = self.model.geom_bodyid[hits[hit_rays]]
        occluded = (hit_bodies > 0) & (hit_bodies < self.node.robot_bodies)
        tasks = self.node.mobile_tasks
        if tasks and tasks.payload_confirmed and tasks.payload_body is not None:
            occluded |= self.model.body_rootid[hit_bodies] == tasks.payload_body
        self.scan_robot_returns = int(np.count_nonzero(occluded))
        ranges = np.where((distances >= scan.range_min) & (distances < scan.range_max),
                          distances, math.inf)
        # Self hits are blocked beams. Nav2 must not mark them as obstacles
        # or treat the space behind them as clear. AMCL also skips short hits.
        ranges[hit_rays[occluded | (distances[hit_rays] < scan.range_min)]] = -math.inf
        scan.ranges = ranges.tolist()
        self.scan_pub.publish(scan)
        self.scan_count += 1

    def rgbd(self, stamp):
        if self.renderer is None:
            from robot_lab_mujoco.camera_render import single_sample_renderer
            self.renderer = self.mj.Renderer(self.model, height=self.height, width=self.width)
            # Depth without multisampling, centred on the pixels (camera_render.py).
            self.depth_renderer = single_sample_renderer(self.mj, self.model, self.height, self.width)
            self.depth_renderer.enable_depth_rendering()
        self.renderer.update_scene(self.data, camera=self.camera)
        rgb = self.renderer.render().copy()
        self.depth_renderer.update_scene(self.data, camera=self.camera)
        depth = self.depth_renderer.render().astype(np.float32)
        depth[~np.isfinite(depth) | (depth <= 0.) | (depth > 30.)] = np.nan
        fov = 2*math.atan(math.tan(math.radians(float(self.model.cam_fovy[self.camera]))/2)*self.width/self.height)
        frame = NATIVE_CAMERA_OPTICAL_FRAME
        self.rgb_pub.publish(image_msg(stamp, frame, rgb, 'rgb8'))
        self.depth_pub.publish(image_msg(stamp, frame, depth, '32FC1'))
        self.info_pub.publish(camera_info_msg(stamp, frame, self.width, self.height, fov))
        self.camera_count += 1

    def footprint(self):
        from robot_lab_utils.native_footprint import collision_footprint, loaded_navigation_footprint
        tasks = self.node.mobile_tasks
        payload = tasks.payload_body if tasks else None
        try:
            points = collision_footprint(self.model, self.data, self.base,
                                         self.node.robot_bodies, payload)
            mobile = self.node.mobile
            if payload is not None:
                previous = mobile.footprint_points if mobile.footprint_payload == payload else []
                points = loaded_navigation_footprint(points, previous)
            self.footprint_receipts.expect(points,float(self.data.time),payload)
            polygon = Polygon(points=[Point32(x=x, y=y, z=0.) for x, y in points])
            for publisher in self.footprints:
                publisher.publish(polygon)
            mobile.footprint_time = float(self.data.time)
            mobile.footprint_payload = payload
            mobile.footprint_points = points
            mobile.footprint_error = ''
        except (ValueError, TypeError, IndexError) as exc:
            self.node.mobile.footprint_error = str(exc)
            self.node.get_logger().error('Native payload footprint unavailable: '+str(exc), throttle_duration_sec=5.)

    def close(self):
        if self.renderer:
            self.renderer.close()
