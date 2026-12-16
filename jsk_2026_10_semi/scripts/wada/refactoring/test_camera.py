#!/usr/bin/env python3
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image


class CameraTest(Node):
    def __init__(self):
        super().__init__("camera_test")

        self.rgb_sub = self.create_subscription(
            CompressedImage,
            "/head_camera/d435/color/image_raw/compressed",
            self.rgb_callback,
            qos_profile_sensor_data
        )
        self.depth_sub = self.create_subscription(
            CompressedImage,
            "/head_camera/d435/depth/image_rect_raw/compressedDepth",
            self.depth_callback,
            qos_profile_sensor_data
        )

    def rgb_callback(self, msg):
        self.get_logger().info(
            f"RGB: {len(msg.data)} bytes",
            throttle_duration_sec=1.0
        )

    def depth_callback(self, msg):
        self.get_logger().info(
            f"Depth: {len(msg.data)} bytes",
            throttle_duration_sec=1.0
        )


def main():
    rclpy.init()
    node = CameraTest()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()