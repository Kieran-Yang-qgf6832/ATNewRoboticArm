"""独立显示识别节点发布的叠加画面。"""

import cv2
from cv_bridge import CvBridge, CvBridgeError
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


WINDOW = "R1 Block Detection"


class PreviewViewer(Node):
    def __init__(self):
        super().__init__("r1_block_preview")
        self.bridge = CvBridge()
        self.create_subscription(
            Image, "/r1/blocks/preview", self.show_frame, qos_profile_sensor_data,
        )

    def show_frame(self, msg):
        try:
            image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as exc:
            self.get_logger().warning(f"预览图像转换失败：{exc}", throttle_duration_sec=2.0)
            return
        cv2.imshow(WINDOW, image)


def main():
    rclpy.init()
    executor = SingleThreadedExecutor()
    node = None
    try:
        cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
        waiting = np.zeros((360, 640, 3), dtype=np.uint8)
        cv2.putText(waiting, "Waiting for camera preview", (32, 64),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (230, 230, 230), 2, cv2.LINE_AA)
        cv2.imshow(WINDOW, waiting)
        window_property = cv2.WND_PROP_VISIBLE
        minimum_value = 1.0
        if cv2.getWindowProperty(WINDOW, window_property) < 0.0:
            # GTK does not expose WND_PROP_VISIBLE. AUTOSIZE is zero for an open resizable window.
            window_property = cv2.WND_PROP_AUTOSIZE
            minimum_value = 0.0
        node = PreviewViewer()
        executor.add_node(node)
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.03)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            try:
                if cv2.getWindowProperty(WINDOW, window_property) < minimum_value:
                    break
            except cv2.error:
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        cv2.destroyAllWindows()
