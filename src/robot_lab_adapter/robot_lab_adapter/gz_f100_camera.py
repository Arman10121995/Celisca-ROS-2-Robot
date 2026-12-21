"""Relay the isolated Harmonic pickup camera without loading Fortress bindings."""
from array import array
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

from robot_lab_utils.camera_model import OAKD, PICKUP_RGBD, WORKCELL_RGBD_FRAME, camera_info_fields


def ros_image(sample, *, depth):
    """Preserve native simulation time and metric depth, rejecting mismatched optics."""
    from gz.msgs10.image_pb2 import RGB_INT8, R_FLOAT32

    width, height = OAKD['width'], OAKD['height']
    encoding, fmt, step = ('32FC1', R_FLOAT32, 4 * width) if depth else ('rgb8', RGB_INT8, 3 * width)
    if ((sample.width, sample.height, sample.pixel_format_type, sample.step) != (width, height, fmt, step)
            or len(sample.data) != height * step):
        raise ValueError(f'Unexpected Harmonic {encoding} frame geometry or format')
    header = Header(frame_id=WORKCELL_RGBD_FRAME)
    header.stamp.sec = sample.header.stamp.sec
    header.stamp.nanosec = sample.header.stamp.nsec
    return Image(header=header, width=width, height=height, step=step, encoding=encoding,
                 is_bigendian=int(sys.byteorder == 'big'), data=array('B', sample.data))


class PickupCamera(Node):
    def __init__(self):
        super().__init__('harmonic_f100_camera')
        # Import protobuf descriptors before loading libgz-transport.
        from gz.msgs10.image_pb2 import Image as GzImage
        from gz.transport13 import Node as GzNode

        self.gz = GzNode()
        self.image_type = GzImage
        self.rgb = self.create_publisher(Image, PICKUP_RGBD['rgb_topic'], qos_profile_sensor_data)
        self.depth = self.create_publisher(Image, PICKUP_RGBD['depth_topic'], qos_profile_sensor_data)
        self.info = self.create_publisher(CameraInfo, PICKUP_RGBD['info_topic'], qos_profile_sensor_data)
        self.calibration = camera_info_fields(OAKD['width'], OAKD['height'], OAKD['horizontal_fov'])
        self.streams = {'/robot_lab/workcell/image': self.on_rgb,
                        '/robot_lab/workcell/depth_image': self.on_depth}
        self.active = set()
        self.create_timer(.2, self.update_demand)

    def update_demand(self):
        if not any(pub.get_subscription_count() for pub in (self.rgb, self.depth, self.info)):
            self.disconnect()
            return
        for topic, callback in self.streams.items():
            if topic not in self.active:
                if not self.gz.subscribe(self.image_type, topic, callback):
                    raise RuntimeError(f'Cannot subscribe to Harmonic camera topic {topic}')
                self.active.add(topic)

    def disconnect(self):
        for topic in self.active:
            self.gz.unsubscribe(topic)
        self.active.clear()

    def on_rgb(self, sample):
        if rclpy.ok():
            image = ros_image(sample, depth=False)
            self.rgb.publish(image)
            self.info.publish(CameraInfo(header=image.header, **self.calibration))

    def on_depth(self, sample):
        if rclpy.ok():
            self.depth.publish(ros_image(sample, depth=True))


def main():
    rclpy.init()
    node = PickupCamera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.disconnect()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
