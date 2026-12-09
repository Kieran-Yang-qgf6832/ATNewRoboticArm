#!/usr/bin/env python3
"""usb_stereo 检测器：两路 RGB 图像 -> usb_view 双目识别 -> TargetFace/TF。

仿真从两路 CameraInfo 与光学帧 TF 构造无畸变双目配置；实机可用 OpenCV
双目标定 JSON 做去畸变/校正。天空块发布顶面，大地块发布最正对相机的可见面；
pose 的 +Z 一律指向箱内。原始多目标结果同时以 JSON 发到诊断话题。
"""

from __future__ import annotations

import json
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point, Quaternion, TransformStamped, Vector3
from message_filters import ApproximateTimeSynchronizer, Subscriber
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from robot_msgs.msg import TargetFace
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from usb_view.real_camera import load_stereo_calibration
from usb_view.vision import StereoRig, recognize
from view.usb_stereo import rig as rig_module
from view.usb_stereo import target as target_module

ISSUE_TEXT = {
    'no-pair': '还没收到时间对齐的左右目图像',
    'no-intrinsics': '还没收到两路 CameraInfo',
    'intrinsics-size': '内参分辨率与图像不一致',
    'tf-missing': '找不到 base_link 到相机光学帧的 TF',
    'no-target': '双目没有识别到目标',
    'calibration-error': '双目标定文件不可用',
}


def _qos(name: str):
    if str(name).strip().lower() == 'reliable':
        return QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                          history=HistoryPolicy.KEEP_LAST)
    return qos_profile_sensor_data


def _json_ranges(text: str, name: str):
    if not text.strip():
        return None
    value = json.loads(text)
    if not isinstance(value, list) or not value:
        raise ValueError('%s 必须是非空 JSON 数组' % name)
    return [tuple(item) for item in value]


def _transform_matrix(transform) -> np.ndarray:
    """tf2 TransformStamped -> 4x4 齐次矩阵（光学系到世界系）。"""
    rotation = transform.transform.rotation
    translation = transform.transform.translation
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_quat(
        [rotation.x, rotation.y, rotation.z, rotation.w]).as_matrix()
    matrix[:3, 3] = [translation.x, translation.y, translation.z]
    return matrix


def _position(transform) -> np.ndarray:
    value = transform.transform.translation
    return np.array([value.x, value.y, value.z], dtype=np.float64)


class UsbStereoDetector(Node):

    def __init__(self):
        super().__init__('usb_stereo_detector')

        for name, default in (
                ('left_color_topic', '/cam_left/color'),
                ('right_color_topic', '/cam_right/color'),
                ('left_info_topic', '/cam_left/camera_info'),
                ('right_info_topic', '/cam_right/camera_info'),
                ('left_optical_frame', 'cam_left_optical_frame'),
                ('right_optical_frame', 'cam_right_optical_frame'),
                ('world_frame', 'base_link'),
                ('child_frame_id', 'target_face'),
                ('target_topic', 'target_face'),
                ('detection_topic', '/usb_stereo/detections'),
                ('image_qos', 'reliable'),
                ('target_kind', 'big'),
                ('calibration_file', ''),
                ('red_ranges', ''),
                ('blue_ranges', '')):
            self.declare_parameter(name, default)
        for name, default in (
                ('max_frame_skew_ms', 100.0),
                ('max_stamp_age_s', 1.0),
                ('tf_timeout_s', 0.2),
                ('zone_center_x', 0.75),
                ('zone_center_y', 0.0),
                ('sgbm_num_disparities', 48),
                ('sgbm_block_size', 7)):
            self.declare_parameter(name, default)
        self.declare_parameter('publish_target', True)
        self.declare_parameter('publish_detections', True)
        self.declare_parameter('stamp_from_image', False)
        self.declare_parameter('detection_rate_hz', 2.0)

        self._left_topic = str(self.get_parameter('left_color_topic').value)
        self._right_topic = str(self.get_parameter('right_color_topic').value)
        self._left_frame = str(self.get_parameter('left_optical_frame').value)
        self._right_frame = str(self.get_parameter('right_optical_frame').value)
        self._world_frame = str(self.get_parameter('world_frame').value)
        self._child_frame = str(self.get_parameter('child_frame_id').value)
        self._target_kind = str(self.get_parameter('target_kind').value)
        target_module.select_detection([], self._target_kind)
        self._publish_target_enabled = bool(self.get_parameter('publish_target').value)
        self._publish_detections_enabled = bool(
            self.get_parameter('publish_detections').value)
        self._stamp_from_image = bool(self.get_parameter('stamp_from_image').value)
        rate = float(self.get_parameter('detection_rate_hz').value)
        self._interval = 1.0 / rate if rate > 0.0 else 0.0
        self._last_detect = 0.0
        self._max_age = float(self.get_parameter('max_stamp_age_s').value)
        self._tf_timeout = Duration(seconds=float(self.get_parameter('tf_timeout_s').value))
        self._skew = float(self.get_parameter('max_frame_skew_ms').value) / 1000.0
        self._calibration_path = str(self.get_parameter('calibration_file').value).strip()
        self._issues: set[str] = set()
        self._previous_issues: set[str] = set()
        self._calibration = None

        self._det_params: dict = {}
        red = _json_ranges(str(self.get_parameter('red_ranges').value), 'red_ranges')
        blue = _json_ranges(str(self.get_parameter('blue_ranges').value), 'blue_ranges')
        if red is not None or blue is not None:
            self._det_params['color'] = {}
            if red is not None:
                self._det_params['color']['red_ranges'] = red
            if blue is not None:
                self._det_params['color']['blue_ranges'] = blue
        self._det_params['zone_center'] = [
            float(self.get_parameter('zone_center_x').value),
            float(self.get_parameter('zone_center_y').value),
            0.0,
        ]
        self._det_params['sgbm'] = {
            'num_disparities': int(self.get_parameter('sgbm_num_disparities').value),
            'block_size': int(self.get_parameter('sgbm_block_size').value),
        }

        self._bridge = CvBridge()
        self._left_info: CameraInfo | None = None
        self._right_info: CameraInfo | None = None
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._tf_broadcaster = TransformBroadcaster(self)
        self._target_pub = self.create_publisher(
            TargetFace, str(self.get_parameter('target_topic').value), 10)
        self._detection_pub = self.create_publisher(
            String, str(self.get_parameter('detection_topic').value), 10)

        qos = _qos(str(self.get_parameter('image_qos').value))
        left_info_topic = str(self.get_parameter('left_info_topic').value)
        right_info_topic = str(self.get_parameter('right_info_topic').value)
        self.create_subscription(CameraInfo, left_info_topic, self._on_left_info, 10)
        self.create_subscription(CameraInfo, right_info_topic, self._on_right_info, 10)
        left_sub = Subscriber(self, Image, self._left_topic, qos_profile=qos)
        right_sub = Subscriber(self, Image, self._right_topic, qos_profile=qos)
        self._sync = ApproximateTimeSynchronizer([left_sub, right_sub], 10, self._skew)
        self._sync.registerCallback(self._on_pair)
        self.get_logger().info(
            'detector=usb_stereo 左右目=%s/%s target_kind=%s 标定=%s'
            % (self._left_topic, self._right_topic, self._target_kind,
               '文件' if self._calibration_path else 'CameraInfo+TF'))

    def _on_left_info(self, msg: CameraInfo) -> None:
        self._left_info = msg

    def _on_right_info(self, msg: CameraInfo) -> None:
        self._right_info = msg

    def _lookup(self, source_frame: str, stamp):
        frame = source_frame or self._left_frame
        try:
            return self._tf_buffer.lookup_transform(
                self._world_frame, frame, Time.from_msg(stamp), timeout=self._tf_timeout)
        except (TransformException, RuntimeError):
            try:
                return self._tf_buffer.lookup_transform(
                    self._world_frame, frame, Time())
            except (TransformException, RuntimeError):
                self._issues.add('tf-missing')
                return None

    def _report_issues(self) -> None:
        for issue in sorted(self._issues - self._previous_issues):
            self.get_logger().warning(ISSUE_TEXT.get(issue, issue))
        for issue in sorted(self._previous_issues - self._issues):
            self.get_logger().info('已恢复: ' + ISSUE_TEXT.get(issue, issue))
        self._previous_issues = set(self._issues)
        self._issues.clear()

    def _publish_detections(self, stamp, frame: str, detections, issues) -> None:
        if not self._publish_detections_enabled:
            return
        payload = {
            'stamp': stamp.sec + stamp.nanosec * 1e-9,
            'frame_id': frame,
            'target_kind': self._target_kind,
            'detections': [{
                'category': item.category,
                'position': np.asarray(item.position, dtype=float).tolist(),
                'quaternion_wxyz': [float(value) for value in item.quaternion],
                'size': np.asarray(item.size, dtype=float).tolist(),
                'visible_pixels': int(np.asarray(item.mask).sum()),
            } for item in detections],
            'issues': sorted(issues),
        }
        self._detection_pub.publish(String(data=json.dumps(payload)))

    def _publish_invalid(self, stamp, frame: str, issues) -> None:
        if not self._publish_target_enabled:
            return
        msg = TargetFace()
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        msg.child_frame_id = self._child_frame
        msg.valid = False
        msg.mode = TargetFace.MODE_NONE
        msg.position_source = TargetFace.POS_BOX_TOP
        msg.issues = sorted(issues)
        self._target_pub.publish(msg)

    def _publish_target(self, stamp, frame: str, t_world_opt, face, det) -> None:
        if not self._publish_target_enabled:
            return
        t_opt_world = np.linalg.inv(t_world_opt)
        r_opt_world = t_opt_world[:3, :3]
        center = r_opt_world @ face.center + t_opt_world[:3, 3]
        normal = r_opt_world @ face.normal
        rotation = r_opt_world @ face.rotation
        quaternion = Rotation.from_matrix(rotation).as_quat()
        block_center = (r_opt_world @ np.asarray(det.position, dtype=np.float64)
                        + t_opt_world[:3, 3])
        view = -center / max(float(np.linalg.norm(center)), 1e-9)
        incidence = float(np.degrees(np.arccos(
            np.clip(float(normal @ view), -1.0, 1.0))))

        msg = TargetFace()
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        msg.child_frame_id = self._child_frame
        msg.valid = True
        msg.mode = TargetFace.MODE_SINGLE
        msg.pose.position = Point(x=float(center[0]), y=float(center[1]),
                                  z=float(center[2]))
        msg.pose.orientation = Quaternion(
            x=float(quaternion[0]), y=float(quaternion[1]),
            z=float(quaternion[2]), w=float(quaternion[3]))
        msg.normal = Vector3(x=float(normal[0]), y=float(normal[1]),
                             z=float(normal[2]))
        msg.size = Vector3(x=float(face.face_size[0]),
                           y=float(face.face_size[1]), z=0.0)
        msg.position_source = face.position_source
        msg.hysteresis_count = 0
        msg.incidence_deg = incidence
        msg.has_box = True
        msg.box_center = Point(x=float(block_center[0]),
                               y=float(block_center[1]),
                               z=float(block_center[2]))
        msg.box_size = Vector3(x=float(det.size[0]), y=float(det.size[1]),
                               z=float(det.size[2]))
        self._target_pub.publish(msg)

        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = msg.child_frame_id
        transform.transform.translation.x = msg.pose.position.x
        transform.transform.translation.y = msg.pose.position.y
        transform.transform.translation.z = msg.pose.position.z
        transform.transform.rotation = msg.pose.orientation
        self._tf_broadcaster.sendTransform(transform)

    def _on_pair(self, left_msg: Image, right_msg: Image) -> None:
        stamp = left_msg.header.stamp
        frame = left_msg.header.frame_id or self._left_frame
        issues: set[str] = set()
        detections = []
        now = time.monotonic()
        if now - self._last_detect < self._interval:
            return
        self._last_detect = now
        try:
            if not self._stamp_from_image and \
                    abs((self.get_clock().now() - Time.from_msg(stamp)).nanoseconds) \
                    * 1e-9 > self._max_age:
                return
            left = self._bridge.imgmsg_to_cv2(left_msg, 'rgb8')
            right = self._bridge.imgmsg_to_cv2(right_msg, 'rgb8')
            if self._left_info is None or self._right_info is None:
                issues.add('no-intrinsics')
                raise RuntimeError('no-intrinsics')
            size = (int(self._left_info.width), int(self._left_info.height))
            if left.shape[1] != size[0] or left.shape[0] != size[1] \
                    or right.shape[1] != size[0] or right.shape[0] != size[1]:
                issues.add('intrinsics-size')
                raise RuntimeError('intrinsics-size')
            if self._calibration_path and self._calibration is None:
                self._calibration = load_stereo_calibration(self._calibration_path, size)
                self.get_logger().info('已加载双目标定: %s' % self._calibration_path)
            if self._calibration is not None:
                left, right = self._calibration.rectify(left, right)

            left_tf = self._lookup('', stamp)
            right_tf = self._lookup(self._right_frame, stamp)
            if left_tf is None or right_tf is None:
                raise RuntimeError('tf-missing')
            t_world_opt = _transform_matrix(left_tf)

            if self._calibration is not None:
                config = rig_module.build_calibrated_config(
                    self._calibration, size, t_world_opt)
            else:
                config = rig_module.build_sim_config(
                    self._left_info.k, self._right_info.k, size,
                    t_world_opt, _position(right_tf))

            rig = StereoRig(config)
            detections, _, _ = recognize(None, None, rig, images=(left, right),
                                         params=self._det_params)
            chosen = target_module.select_detection(detections, self._target_kind)
            if chosen is None:
                issues.add('no-target')
                self._publish_invalid(stamp, frame, issues)
            else:
                face = target_module.face_from_detection(
                    chosen, _position(left_tf),
                    TargetFace.POS_BOX_TOP, TargetFace.POS_DEPTH_CLOUD)
                self._publish_target(stamp, frame, t_world_opt, face, chosen)
        except (CvBridgeError, ValueError, RuntimeError, TypeError) as exc:
            self.get_logger().warning('usb_stereo 处理失败: %s' % exc,
                                      throttle_duration_sec=2.0)
            if not issues:
                issues.add('calibration-error')
            self._publish_invalid(stamp, frame, issues)
        finally:
            self._publish_detections(stamp, frame, detections, issues)
            self._issues.update(issues)
            self._report_issues()


def main(args=None):
    rclpy.init(args=args)
    node = UsbStereoDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
