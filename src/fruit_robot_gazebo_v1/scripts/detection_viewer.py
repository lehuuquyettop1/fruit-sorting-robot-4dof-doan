#!/usr/bin/env python3
"""Lightweight OpenCV viewer for /ai_sort/annotated_image (confidence + RGB-D XYZ)."""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image


class DetectionViewer(Node):
    def __init__(self):
        super().__init__('detection_viewer')
        self.latest = None
        self.create_subscription(Image, '/ai_sort/annotated_image', self.on_image, 5)
        self.get_logger().info('Subscribed to /ai_sort/annotated_image')

    def on_image(self, msg: Image):
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        self.latest = img[:, :, ::-1].copy() if msg.encoding == 'rgb8' else img.copy()


def main():
    rclpy.init()
    node = DetectionViewer()
    win = 'FRUIT ROBOT V2.5 - YOLOv8n + RGB-D XYZ'
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
            if node.latest is not None:
                cv2.imshow(win, node.latest)
            if cv2.waitKey(30) & 0xFF == ord('q'):
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
