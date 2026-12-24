
#!/usr/bin/env python3

import time
import rclpy
import cv2
import numpy as np

from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy
)

from sensor_msgs.msg import (
    Image as ROSImage,
    CameraInfo,
    CompressedImage
)

from module.recognition import Recognition
from module.config import (
    RobotStatus,
    RealRobotConfig,
    RecogRobotConfig
)


class RecognitionDebugNode(Node):

    def __init__(self):
        super().__init__("recognition_debug")

        # ========================================
        # Debug parameters
        # ========================================
        self.target = "Gift"
        self.interval = 0.2
        self.camera_timeout = 2.0

        self.status = RobotStatus.SEARCH

        self.sim = RealRobotConfig.sim
        self.camera_id = RealRobotConfig.debug_camera_id

        self.cap = None

        # SIM時はGUIによる疑似距離を使用
        RealRobotConfig.debug_mode = self.sim

        self.recognition = Recognition(
            self.show_log,
            self.status
        )

        # ========================================
        # Camera data
        # ========================================
        self.image_msg = None
        self.depth_image_msg = None
        self.image_info_msg = None

        self.last_image_time = None
        self.last_depth_time = None
        self.last_processed_time = None

        # ========================================
        # Camera initialization
        # ========================================
        if self.sim:
            self.init_sim_camera()
        else:
            self.init_real_camera()

        # ========================================
        # Timer
        # ========================================
        self.timer = self.create_timer(
            self.interval,
            self.debug_callback
        )

        self.get_logger().info(
            "Recognition Debug Node started"
        )

        self.get_logger().info(
            f"SIM: {self.sim}"
        )

        self.get_logger().info(
            "G: Gift / B: Bag / Q: Quit"
        )

    # ============================================
    # SIM Camera
    # ============================================
    def init_sim_camera(self):

        self.cap = cv2.VideoCapture(self.camera_id)

        if not self.cap.isOpened():
            self.cap.release()
            raise RuntimeError(
                f"Camera {self.camera_id} open failed"
            )

        self.get_logger().info(
            f"USB Camera started: ID={self.camera_id}"
        )

    # ============================================
    # Real Camera
    # ============================================
    def init_real_camera(self):

        camera_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST
        )

        self.subscriptions_image = self.create_subscription(
            CompressedImage,
            RecogRobotConfig.camera_image_topic,
            self.get_image,
            camera_qos
        )

        self.subscriptions_depth = self.create_subscription(
            CompressedImage,
            RecogRobotConfig.camera_depth_topic,
            self.get_depth_image,
            camera_qos
        )

        self.subscriptions_info = self.create_subscription(
            CameraInfo,
            RecogRobotConfig.camera_image_info_topic,
            self.get_image_info,
            camera_qos
        )

        self.get_logger().info(
            "RealSense ROS topics subscribed"
        )

    # ============================================
    # Logger
    # ============================================
    def show_log(self, message, level="debug"):

        logger = self.get_logger()

        if level == "info":
            logger.info(message)

        elif level == "warn":
            logger.warning(message)

        elif level == "error":
            logger.error(message)

        else:
            logger.debug(message)

    # ============================================
    # SIM Image
    # ============================================
    def get_sim_image(self):

        if self.cap is None:
            return False

        ret, image = self.cap.read()

        if not ret or image is None:

            self.show_log(
                "USB Camera read failed",
                "warn"
            )
            return False

        height, width = image.shape[:2]

        # OpenCV画像をJPEGに圧縮
        success, encoded = cv2.imencode(
            ".jpg",
            image,
            [cv2.IMWRITE_JPEG_QUALITY, 95]
        )

        if not success:
            return False

        stamp = self.get_clock().now().to_msg()

        # ========================================
        # CompressedImage生成
        # ========================================
        image_msg = CompressedImage()

        image_msg.header.stamp = stamp
        image_msg.header.frame_id = "debug_camera"
        image_msg.format = "jpeg"
        image_msg.data = encoded.tobytes()

        self.image_msg = image_msg

        # ========================================
        # CameraInfo生成
        # ========================================
        image_info_msg = CameraInfo()

        image_info_msg.header = image_msg.header
        image_info_msg.width = width
        image_info_msg.height = height

        self.image_info_msg = image_info_msg

        # SIM時はDepth画像不要
        self.depth_image_msg = None

        self.last_image_time = time.monotonic()

        return True

    # ============================================
    # RGB Topic
    # ============================================
    def get_image(self, msg):

        self.image_msg = msg
        self.last_image_time = time.monotonic()

    # ============================================
    # CameraInfo Topic
    # ============================================
    def get_image_info(self, msg):

        self.image_info_msg = msg

    # ============================================
    # Depth Topic
    # ============================================
    def get_depth_image(self, msg):

        if (
            "16UC1" not in msg.format
            or "rvl" in msg.format.lower()
        ):
            self.show_log(
                f"Unsupported Depth: {msg.format}",
                "error"
            )
            return

        compressed = np.frombuffer(
            bytes(msg.data)[12:],
            dtype=np.uint8
        )

        depth = cv2.imdecode(
            compressed,
            cv2.IMREAD_UNCHANGED
        )

        if (
            depth is None
            or depth.dtype != np.uint16
            or depth.ndim != 2
        ):
            self.show_log(
                "Depth decode failed",
                "error"
            )
            return

        depth_msg = ROSImage()

        depth_msg.header = msg.header
        depth_msg.height = depth.shape[0]
        depth_msg.width = depth.shape[1]
        depth_msg.encoding = "16UC1"
        depth_msg.is_bigendian = 0
        depth_msg.step = depth.shape[1] * 2

        depth_msg.data = depth.astype(
            "<u2",
            copy=False
        ).tobytes()

        self.depth_image_msg = depth_msg
        self.last_depth_time = time.monotonic()

    # ============================================
    # Camera check
    # ============================================
    def check_camera(self):

        if self.image_msg is None:
            return False

        if self.image_info_msg is None:
            return False

        if self.last_image_time is None:
            return False

        now = time.monotonic()

        if now - self.last_image_time > self.camera_timeout:
            return False

        # SIMではDepthを確認しない
        if self.sim:
            return True

        if self.depth_image_msg is None:
            return False

        if self.last_depth_time is None:
            return False

        if now - self.last_depth_time > self.camera_timeout:
            return False

        return True

    # ============================================
    # Recognition
    # ============================================
    def debug_callback(self):

        # SIMの場合はUSBカメラから取得
        if self.sim:

            if not self.get_sim_image():
                self.handle_keyboard()
                return

        if not self.check_camera():

            self.get_logger().warning(
                "Waiting for camera data...",
                throttle_duration_sec=2.0
            )

            self.handle_keyboard()
            return

        # 同一画像の重複推論を防ぐ
        if self.last_processed_time == self.last_image_time:
            self.handle_keyboard()
            return

        self.last_processed_time = self.last_image_time

        start = time.perf_counter()

        result = self.recognition.recog_processor(
            self.image_info_msg,
            self.image_msg,
            self.depth_image_msg,
            self.status,
            target=self.target,
            process_keyboard=False
        )

        elapsed = time.perf_counter() - start

        if result is not None:

            distance = (
                result.gift_position
                if self.target == "Gift"
                else result.bag_position
            )

            self.get_logger().info(
                f"Target: {self.target}, "
                f"Distance: {distance}, "
                f"Time: {elapsed * 1000:.1f} ms, "
                f"Processing FPS: {1.0 / max(elapsed, 1e-9):.1f}"
            )

        self.handle_keyboard()

    # ============================================
    # Keyboard
    # ============================================
    def handle_keyboard(self):

        key = cv2.waitKey(1) & 0xFF

        if key == ord("g"):

            self.target = "Gift"
            self.get_logger().info(
                "Target changed: Gift"
            )

        elif key == ord("b"):

            self.target = "Bag"
            self.get_logger().info(
                "Target changed: Bag"
            )

        elif key == ord("q"):

            self.timer.cancel()

            if rclpy.ok():
                rclpy.shutdown()

    # ============================================
    # Cleanup
    # ============================================
    def cleanup(self):

        if self.cap is not None:

            self.cap.release()
            self.cap = None

        cv2.destroyAllWindows()


def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = RecognitionDebugNode()
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    except rclpy.executors.ExternalShutdownException:
        pass

    finally:

        if node is not None:
            node.cleanup()
            node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
