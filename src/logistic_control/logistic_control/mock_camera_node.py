"""Synthetic downward-camera publisher for standalone testing without Gazebo."""

import math

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class MockCameraNode(Node):
    """Publish synthetic floor images with line, intersections, and column markers."""

    def __init__(self) -> None:
        super().__init__('mock_camera')

        self.declare_parameter('camera_topic', '/downward_camera/image_raw')
        self.declare_parameter('publish_rate_hz', 15.0)
        self.declare_parameter('image_width', 320)
        self.declare_parameter('image_height', 240)
        self.declare_parameter('intersection_period_sec', 6.0)
        self.declare_parameter('marker_period_sec', 9.0)

        topic = str(self.get_parameter('camera_topic').value)
        rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self._width = int(self.get_parameter('image_width').value)
        self._height = int(self.get_parameter('image_height').value)
        self._intersection_period = float(
            self.get_parameter('intersection_period_sec').value
        )
        self._marker_period = float(self.get_parameter('marker_period_sec').value)

        self._bridge = CvBridge()
        self._pub = self.create_publisher(Image, topic, qos_profile_sensor_data)
        self._start_time = self.get_clock().now().nanoseconds * 1e-9

        period = 1.0 / max(rate_hz, 1.0)
        self.create_timer(period, self._publish_frame)

        self.get_logger().info(
            f'MockCameraNode publishing {self._width}x{self._height} frames to {topic}'
        )

    def _publish_frame(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        elapsed = now - self._start_time

        # Light concrete floor background
        frame = np.full((self._height, self._width, 3), 215, dtype=np.uint8)

        # Gently drifting dark guide line
        center_x = int(self._width / 2 + 55.0 * math.sin(0.8 * elapsed))
        line_half_w = 14
        cv2.rectangle(
            frame,
            (max(0, center_x - line_half_w), 0),
            (min(self._width - 1, center_x + line_half_w), self._height - 1),
            (20, 20, 20),
            -1,
        )

        # Periodic horizontal cross-bar to simulate an intersection
        if (elapsed % self._intersection_period) < 0.7:
            bar_y = int(self._height * 0.72)
            cv2.rectangle(
                frame,
                (0, bar_y - 16),
                (self._width - 1, bar_y + 16),
                (20, 20, 20),
                -1,
            )

        # Periodic blue column marker beside the line
        if (elapsed % self._marker_period) < 0.7:
            marker_y = int(self._height * 0.72)
            cv2.rectangle(
                frame,
                (20, marker_y - 18),
                (68, marker_y + 18),
                (220, 50, 20),  # BGR -> vivid blue (H ~ 115 in OpenCV HSV)
                -1,
            )

        msg = self._bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'downward_camera_optical_frame'
        self._pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MockCameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
