#!/usr/bin/env python3
"""usb_stereo 检测器：两路 RGB 图像 -> usb_view 双目识别 -> TargetFace/TF。

仿真从两路 CameraInfo 与光学帧 TF 构造无畸变双目配置；实机可用 OpenCV
双目标定 JSON 做去畸变/校正。检测模式分两类：

- 交接区 ``handover``：只发 ``target_face_big`` + ``target_face_sky``；大地块
  固定 layered（底层顶面、上层朝基座侧面），天空块发顶面。
- 堆塔 ``stack``：只发 ``target_face_stack``。绿色 0.5m 方形为塔区，塔成员按
  z 降序取最高：最高是天空块发 invalid + ``stack-full``；是大地块发它的顶面；
  没有成员发绿色中心。绿心不可见时回退最近一次有效中心（TTL 2s）。
- 旧的 ``all`` / ``ground`` / ``big_top`` / ``idle`` 保留：``all`` 四路全发，
  其中 ``target_face_big_top`` 对同一次选中的大地块始终发顶面。

原始多目标结果同时以 JSON 发到诊断话题。
"""

from __future__ import annotations

import json
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point, Quaternion, TransformStamped, Vector3
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from robot_msgs.msg import TargetFace
from robot_msgs.srv import SetDetectionMode
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from usb_view.ordering import assign_labels
from usb_view.real_camera import load_stereo_calibration
from usb_view.vision import StereoRig, recognize
from usb_view.vision import ground as ground_module
from view.usb_stereo import rig as rig_module
from view.usb_stereo import target as target_module
from view.usb_stereo.latest_pair import LatestStereoPairBuffer, StereoPair

DETECTION_MODES = ('all', 'ground', 'big_top', 'idle', 'handover', 'stack')

ISSUE_TEXT = {
    'no-pair': '还没收到时间对齐的左右目图像',
    'no-intrinsics': '还没收到两路 CameraInfo',
    'intrinsics-size': '内参分辨率与图像不一致',
    'tf-missing': '找不到 base_link 到相机光学帧的 TF',
    'no-target': '双目没有识别到目标',
    'calibration-error': '双目标定文件不可用',
    'no-ground': '堆塔模式下没有可用的绿色区域中心',
    'stack-full': '堆塔区最高处是天空块，已无位置',
    'stack-overflow': '堆塔区大地块超过两层，场景异常',
}


def _qos(name: str):
    if str(name).strip().lower() == 'reliable':
        return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                          history=HistoryPolicy.KEEP_LAST)
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                      history=HistoryPolicy.KEEP_LAST)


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
                ('big_child_frame_id', 'target_face_big'),
                ('big_top_child_frame_id', 'target_face_big_top'),
                ('sky_child_frame_id', 'target_face_sky'),
                ('ground_child_frame_id', 'target_face_ground'),
                ('stack_child_frame_id', 'target_face_stack'),
                ('big_target_topic', 'target_face_big'),
                ('big_top_target_topic', 'target_face_big_top'),
                ('sky_target_topic', 'target_face_sky'),
                ('ground_target_topic', 'target_face_ground'),
                ('stack_target_topic', 'target_face_stack'),
                ('detection_topic', '/usb_stereo/detections'),
                ('image_qos', 'reliable'),
                ('big_face_mode', 'layered'),
                ('detection_mode', 'all'),
                ('calibration_file', ''),
                ('red_ranges', ''),
                ('blue_ranges', ''),
                ('green_ranges', '')):
            self.declare_parameter(name, default)
        for name, default in (
                ('max_frame_skew_ms', 100.0),
                ('max_stamp_age_s', 1.0),
                ('tf_timeout_s', 0.2),
                ('zone_center_x', 0.75),
                ('zone_center_y', 0.0),
                ('sgbm_num_disparities', 48),
                ('sgbm_block_size', 7),
                ('ground_center_ttl_s', 2.0),
                ('stack_area_half_size', 0.25),
                ('stack_max_big_layers', 2)):
            self.declare_parameter(name, default)
        self.declare_parameter('publish_target', True)
        self.declare_parameter('publish_detections', True)
        self.declare_parameter('stamp_from_image', False)
        self.declare_parameter('detection_rate_hz', 5.0)
        self.declare_parameter('display', False)
        self.declare_parameter('ground_min_area_px', 500)

        self._left_topic = str(self.get_parameter('left_color_topic').value)
        self._right_topic = str(self.get_parameter('right_color_topic').value)
        self._left_frame = str(self.get_parameter('left_optical_frame').value)
        self._right_frame = str(self.get_parameter('right_optical_frame').value)
        self._world_frame = str(self.get_parameter('world_frame').value)
        self._big_child_frame = str(self.get_parameter('big_child_frame_id').value)
        self._big_top_child_frame = str(self.get_parameter('big_top_child_frame_id').value)
        self._sky_child_frame = str(self.get_parameter('sky_child_frame_id').value)
        self._ground_child_frame = str(self.get_parameter('ground_child_frame_id').value)
        self._stack_child_frame = str(self.get_parameter('stack_child_frame_id').value)
        self._big_topic = str(self.get_parameter('big_target_topic').value)
        self._big_top_topic = str(self.get_parameter('big_top_target_topic').value)
        self._sky_topic = str(self.get_parameter('sky_target_topic').value)
        self._ground_topic = str(self.get_parameter('ground_target_topic').value)
        self._stack_topic = str(self.get_parameter('stack_target_topic').value)
        self._big_face_mode = str(self.get_parameter('big_face_mode').value).strip().lower()
        if self._big_face_mode not in target_module.BIG_FACE_MODES:
            raise ValueError('big_face_mode 只支持 %s（收到 %r）'
                             % (', '.join(target_module.BIG_FACE_MODES),
                                self._big_face_mode))
        self._detection_mode = str(self.get_parameter('detection_mode').value).strip().lower()
        if self._detection_mode not in DETECTION_MODES:
            raise ValueError('detection_mode 只支持 %s（收到 %r）'
                             % (', '.join(DETECTION_MODES), self._detection_mode))
        self._publish_target_enabled = bool(self.get_parameter('publish_target').value)
        self._publish_detections_enabled = bool(
            self.get_parameter('publish_detections').value)
        self._stamp_from_image = bool(self.get_parameter('stamp_from_image').value)
        self._display = bool(self.get_parameter('display').value)
        self._display_warned = False
        rate = float(self.get_parameter('detection_rate_hz').value)
        self._period = 1.0 / rate if rate > 0.0 else 0.2
        self._max_age = float(self.get_parameter('max_stamp_age_s').value)
        self._tf_timeout = Duration(seconds=float(self.get_parameter('tf_timeout_s').value))
        self._skew = float(self.get_parameter('max_frame_skew_ms').value) / 1000.0
        self._calibration_path = str(self.get_parameter('calibration_file').value).strip()
        self._ground_ttl = float(self.get_parameter('ground_center_ttl_s').value)
        self._stack_half = float(self.get_parameter('stack_area_half_size').value)
        self._stack_max_layers = int(self.get_parameter('stack_max_big_layers').value)
        self._ground_cache = None
        self._ground_cache_time = 0.0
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
        self._ground_params: dict = {
            'min_area_px': int(self.get_parameter('ground_min_area_px').value),
        }
        green = _json_ranges(str(self.get_parameter('green_ranges').value), 'green_ranges')
        if green is not None:
            self._ground_params['green_ranges'] = green

        cv2.setNumThreads(1)
        self._bridge = CvBridge()
        self._left_info: CameraInfo | None = None
        self._right_info: CameraInfo | None = None
        self._pair_buffer = LatestStereoPairBuffer()
        self._detect_busy = False
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._tf_broadcaster = TransformBroadcaster(self)
        self._big_pub = self.create_publisher(TargetFace, self._big_topic, 10)
        self._big_top_pub = self.create_publisher(TargetFace, self._big_top_topic, 10)
        self._sky_pub = self.create_publisher(TargetFace, self._sky_topic, 10)
        self._ground_pub = self.create_publisher(TargetFace, self._ground_topic, 10)
        self._stack_pub = self.create_publisher(TargetFace, self._stack_topic, 10)
        self._detection_pub = self.create_publisher(
            String, str(self.get_parameter('detection_topic').value), 10)
        self._mode_service = self.create_service(
            SetDetectionMode, '~/set_detection_mode', self._on_set_detection_mode)

        qos = _qos(str(self.get_parameter('image_qos').value))
        left_info_topic = str(self.get_parameter('left_info_topic').value)
        right_info_topic = str(self.get_parameter('right_info_topic').value)
        self.create_subscription(CameraInfo, left_info_topic, self._on_left_info, 10)
        self.create_subscription(CameraInfo, right_info_topic, self._on_right_info, 10)
        self.create_subscription(Image, self._left_topic, self._on_left_image, qos)
        self.create_subscription(Image, self._right_topic, self._on_right_image, qos)
        self.create_timer(self._period, self._on_detect_timer)
        self.get_logger().info(
            'detector=usb_stereo 左右目=%s/%s 目标=%s|%s|%s|%s|%s 标定=%s 大地块选面=%s 模式=%s'
            % (self._left_topic, self._right_topic,
               self._big_child_frame, self._big_top_child_frame, self._sky_child_frame,
               self._ground_child_frame, self._stack_child_frame,
               '文件' if self._calibration_path else 'CameraInfo+TF',
               self._big_face_mode, self._detection_mode))

    def _on_set_detection_mode(self, request, response):
        mode = str(request.mode).strip().lower()
        if mode not in DETECTION_MODES:
            response.success = False
            response.message = ('unsupported detection mode %r; expected one of %s'
                                % (request.mode, ', '.join(DETECTION_MODES)))
            self.get_logger().warning(response.message)
            return response
        self._detection_mode = mode
        response.success = True
        response.message = 'detection mode switched to %s' % mode
        self.get_logger().info(response.message)
        return response

    def _on_left_info(self, msg: CameraInfo) -> None:
        self._left_info = msg

    def _on_right_info(self, msg: CameraInfo) -> None:
        self._right_info = msg

    def _on_left_image(self, msg: Image) -> None:
        self._pair_buffer.update_left(msg)

    def _on_right_image(self, msg: Image) -> None:
        self._pair_buffer.update_right(msg)

    def _on_detect_timer(self) -> None:
        if self._detect_busy:
            return
        self._detect_busy = True
        try:
            pair = self._pair_buffer.take(
                max_skew_s=self._skew,
                max_age_s=self._max_age if self._stamp_from_image else None)
            if pair is None:
                return
            if not self._stamp_from_image:
                age_s = abs(
                    (self.get_clock().now() - Time.from_msg(pair.left.header.stamp)).nanoseconds
                ) * 1e-9
                if age_s > self._max_age:
                    self._pair_buffer.note_drop('clock-age')
                    return
            self._process_pair(pair)
        finally:
            self._detect_busy = False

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

    def _publish_detections(self, stamp, frame: str, detections, issues,
                            selected: dict, pair: StereoPair, process_ms: float,
                            timings: dict | None = None, ground_center=None,
                            stack_state=None) -> None:
        if not self._publish_detections_enabled:
            return
        timings = timings or {}
        latest_ns = self._pair_buffer.latest_left_stamp_ns()
        stamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        frame_age_s = (
            max(0.0, (latest_ns - stamp_ns) / 1e9)
            if latest_ns is not None else pair.frame_age_s
        )
        payload = {
            'stamp': stamp.sec + stamp.nanosec * 1e-9,
            'frame_id': frame,
            'frame_age_s': round(frame_age_s, 4),
            'dropped_pairs': self._pair_buffer.dropped_pairs,
            'process_ms': round(process_ms, 2),
            'decode_ms': round(float(timings.get('decode_ms', 0.0)), 2),
            'tf_ms': round(float(timings.get('tf_ms', 0.0)), 2),
            'recognize_ms': round(float(timings.get('recognize_ms', 0.0)), 2),
            'selected': {
                category: None if det is None else {
                    'position': np.asarray(det.position, dtype=float).tolist(),
                    'visible_pixels': det.visible_pixels,
                }
                for category, det in selected.items()
            },
            'ground': None if ground_center is None else {
                'position': np.asarray(ground_center.center, dtype=float).tolist(),
                'pixel': list(ground_center.pixel),
                'area_px': ground_center.area_px,
                'depth_error_m': ground_center.depth_error_m,
            },
            'stack': stack_state,
            'detections': [{
                'category': item.category,
                'position': np.asarray(item.position, dtype=float).tolist(),
                'quaternion_wxyz': [float(value) for value in item.quaternion],
                'size': np.asarray(item.size, dtype=float).tolist(),
                'visible_pixels': item.visible_pixels,
            } for item in detections],
            'issues': sorted(issues),
        }
        self._detection_pub.publish(String(data=json.dumps(payload)))

    def _publish_invalid(self, pub, stamp, frame: str, child_frame: str,
                         issues, position_source: int = TargetFace.POS_BOX_TOP) -> None:
        if not self._publish_target_enabled:
            return
        msg = TargetFace()
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        msg.child_frame_id = child_frame
        msg.valid = False
        msg.mode = TargetFace.MODE_NONE
        msg.position_source = position_source
        msg.issues = sorted(issues)
        pub.publish(msg)

    def _publish_ground_target(self, stamp, frame: str, t_world_opt, ground_center,
                               pub=None, child_frame: str | None = None) -> None:
        """发布绿色区域中心：pose 为相机光学系，TF 子帧名默认 target_face_ground。"""
        if not self._publish_target_enabled:
            return
        pub = self._ground_pub if pub is None else pub
        child_frame = self._ground_child_frame if child_frame is None else child_frame
        t_opt_world = np.linalg.inv(t_world_opt)
        r_opt_world = t_opt_world[:3, :3]
        center = (r_opt_world @ np.asarray(ground_center.center, dtype=np.float64)
                  + t_opt_world[:3, 3])
        normal = r_opt_world @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
        rotation_world = np.column_stack([
            np.array([1.0, 0.0, 0.0]),
            np.array([0.0, -1.0, 0.0]),
            np.array([0.0, 0.0, -1.0]),
        ])
        quaternion = Rotation.from_matrix(r_opt_world @ rotation_world).as_quat()

        msg = TargetFace()
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        msg.child_frame_id = child_frame
        msg.valid = True
        msg.mode = TargetFace.MODE_SINGLE
        msg.pose.position = Point(x=float(center[0]), y=float(center[1]),
                                  z=float(center[2]))
        msg.pose.orientation = Quaternion(
            x=float(quaternion[0]), y=float(quaternion[1]),
            z=float(quaternion[2]), w=float(quaternion[3]))
        msg.normal = Vector3(x=float(normal[0]), y=float(normal[1]),
                             z=float(normal[2]))
        msg.size = Vector3(x=0.5, y=0.5, z=0.0)
        msg.position_source = TargetFace.POS_GROUND_CENTER
        msg.hysteresis_count = 0
        msg.incidence_deg = 0.0
        msg.has_box = False
        pub.publish(msg)

        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = msg.child_frame_id
        transform.transform.translation.x = msg.pose.position.x
        transform.transform.translation.y = msg.pose.position.y
        transform.transform.translation.z = msg.pose.position.z
        transform.transform.rotation = msg.pose.orientation
        self._tf_broadcaster.sendTransform(transform)

    def _stack_center(self, ground_center):
        """当前堆塔区中心：本帧绿心优先，否则用 TTL 内的最近一次有效中心。"""
        if ground_center is not None:
            return ground_center
        if self._ground_cache is None:
            return None
        if time.monotonic() - self._ground_cache_time > self._ground_ttl:
            return None
        return self._ground_cache

    def _select_stack_target(self, detections, ground_center):
        """按 z 降序选塔内最高成员；返回 (kind, det, ground_center)。

        kind: ground=发绿心，big=发大地块顶面，stack-full=满塔，
        stack-overflow=大地块超过配置层数，no-ground=没有可用绿心。
        """
        center = self._stack_center(ground_center)
        if center is None:
            return 'no-ground', None, None
        half = self._stack_half
        members = [
            det for det in detections
            if det.category in ('big', 'sky')
            and abs(float(det.position[0]) - float(center.center[0])) <= half
            and abs(float(det.position[1]) - float(center.center[1])) <= half
        ]
        if not members:
            return 'ground', None, center
        top = max(members, key=lambda det: (float(det.position[2]), det.visible_pixels))
        if top.category == 'sky':
            return 'stack-full', top, center
        if target_module.layer_index(top) >= self._stack_max_layers:
            return 'stack-overflow', top, center
        return 'big', top, center

    def _publish_stack(self, stamp, frame: str, t_world_opt, detections,
                       ground_center):
        """堆塔模式只发一路 target_face_stack。"""
        if not self._publish_target_enabled:
            return None
        kind, det, center = self._select_stack_target(detections, ground_center)
        state = {'state': kind, 'layer_key': None}
        if kind == 'big' and det is not None:
            state['layer_key'] = target_module.layer_index(det) + 1
            face = target_module.big_top_face(det, TargetFace.POS_BOX_TOP)
            self._publish_target(self._stack_pub, stamp, frame,
                                 self._stack_child_frame, t_world_opt, face, det)
        elif kind == 'ground' and center is not None:
            state['layer_key'] = 0
            self._publish_ground_target(stamp, frame, t_world_opt, center,
                                        self._stack_pub, self._stack_child_frame)
        else:
            self._publish_invalid(self._stack_pub, stamp, frame,
                                  self._stack_child_frame, {kind})
        return state

    def _publish_target(self, pub, stamp, frame: str, child_frame: str,
                        t_world_opt, face, det) -> None:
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
        msg.child_frame_id = child_frame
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
        pub.publish(msg)

        transform = TransformStamped()
        transform.header = msg.header
        transform.child_frame_id = msg.child_frame_id
        transform.transform.translation.x = msg.pose.position.x
        transform.transform.translation.y = msg.pose.position.y
        transform.transform.translation.z = msg.pose.position.z
        transform.transform.rotation = msg.pose.orientation
        self._tf_broadcaster.sendTransform(transform)

    def _show_detections(self, left, right, detections) -> None:
        """可选 OpenCV 预览：左图叠加 bbox + 类别序号，右图显示原图。"""
        if not self._display:
            return
        try:
            canvas = cv2.cvtColor(left, cv2.COLOR_RGB2BGR)
            for det in detections:
                mask = getattr(det, 'mask', None)
                if mask is not None:
                    x, y, w, h = cv2.boundingRect(np.asarray(mask))
                else:
                    x = y = 0
                    w = h = 0
                color = (0, 255, 0) if det.category == 'big' else (255, 255, 0)
                cv2.rectangle(canvas, (x, y), (x + w, y + h), color, 2)
                name = getattr(det, 'label', '') or det.category
                cv2.putText(
                    canvas,
                    '%s (%.2f,%.2f,%.2f)' % (
                        name, det.position[0], det.position[1], det.position[2]),
                    (x, max(14, y - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    color,
                    1,
                    cv2.LINE_AA,
                )
            cv2.imshow('usb_stereo left', canvas)
            cv2.imshow('usb_stereo right', cv2.cvtColor(right, cv2.COLOR_RGB2BGR))
            cv2.waitKey(1)
        except cv2.error as exc:
            if not self._display_warned:
                self.get_logger().warning('OpenCV 预览不可用，已关闭 display: %s' % exc)
                self._display_warned = True
            self._display = False

    def _process_pair(self, pair: StereoPair) -> None:
        left_msg = pair.left
        right_msg = pair.right
        stamp = left_msg.header.stamp
        frame = left_msg.header.frame_id or self._left_frame
        issues: set[str] = set()
        detections = []
        selected: dict = {'big': None, 'sky': None}
        ground_center = None
        stack_state = None
        timings = {'decode_ms': 0.0, 'tf_ms': 0.0, 'recognize_ms': 0.0}
        started = time.perf_counter()
        try:
            decode_started = time.perf_counter()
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
            timings['decode_ms'] = (time.perf_counter() - decode_started) * 1000.0

            tf_started = time.perf_counter()
            left_tf = self._lookup('', stamp)
            right_tf = self._lookup(self._right_frame, stamp)
            timings['tf_ms'] = (time.perf_counter() - tf_started) * 1000.0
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
            detect_params = dict(self._det_params)
            detect_params['stack_mode'] = self._detection_mode == 'stack'
            recognize_started = time.perf_counter()
            detections, left, disparity = recognize(None, None, rig, images=(left, right),
                                                    params=detect_params)
            timings['recognize_ms'] = (time.perf_counter() - recognize_started) * 1000.0
            mode = self._detection_mode
            if mode in ('all', 'ground', 'stack'):
                ground_center = ground_module.detect_ground_center(
                    left, rig, disparity, self._ground_params)
                if ground_center is not None:
                    self._ground_cache = ground_center
                    self._ground_cache_time = time.monotonic()
            camera_position = _position(left_tf)
            zone_center = self._det_params['zone_center']
            assign_labels(detections, zone_center)
            selected['big'] = target_module.select_by_order(
                detections, 'big', zone_center)
            selected['sky'] = target_module.select_by_order(
                detections, 'sky', zone_center)
            missing = {name for name, det in selected.items() if det is None}
            if len(missing) == len(selected):
                issues.add('no-target')
            publish_big = mode in ('all', 'handover')
            publish_sky = mode in ('all', 'handover')
            publish_big_top = mode in ('all', 'big_top')
            publish_ground = mode in ('all', 'ground')
            for category, pub, child_frame, enabled in (
                    ('big', self._big_pub, self._big_child_frame, publish_big),
                    ('sky', self._sky_pub, self._sky_child_frame, publish_sky)):
                chosen = selected[category]
                if not enabled or chosen is None:
                    topic_issues = set(issues)
                    if chosen is None:
                        topic_issues.add('no-target')
                    self._publish_invalid(pub, stamp, frame, child_frame, topic_issues)
                else:
                    # 交接区固定 layered：底层顶面、上层朝基座侧面。
                    face_mode = 'layered' if mode == 'handover' else self._big_face_mode
                    face = target_module.face_from_detection(
                        chosen, _position(left_tf), np.zeros(3),
                        TargetFace.POS_BOX_TOP, TargetFace.POS_DEPTH_CLOUD,
                        face_mode)
                    self._publish_target(pub, stamp, frame, child_frame,
                                         t_world_opt, face, chosen)
            chosen_big = selected['big']
            if not publish_big_top or chosen_big is None:
                topic_issues = set(issues)
                if chosen_big is None:
                    topic_issues.add('no-target')
                self._publish_invalid(self._big_top_pub, stamp, frame,
                                      self._big_top_child_frame, topic_issues)
            else:
                big_top = target_module.big_top_face(
                    chosen_big, TargetFace.POS_BOX_TOP)
                self._publish_target(self._big_top_pub, stamp, frame,
                                     self._big_top_child_frame,
                                     t_world_opt, big_top, chosen_big)
            if publish_ground and ground_center is not None:
                self._publish_ground_target(stamp, frame, t_world_opt, ground_center)
            else:
                self._publish_invalid(self._ground_pub, stamp, frame,
                                      self._ground_child_frame, issues,
                                      TargetFace.POS_GROUND_CENTER)
            if mode == 'stack':
                stack_state = self._publish_stack(
                    stamp, frame, t_world_opt, detections, ground_center)
            else:
                self._publish_invalid(self._stack_pub, stamp, frame,
                                      self._stack_child_frame, issues)
            self._show_detections(left, right, detections)
        except (CvBridgeError, OSError, ValueError, RuntimeError, TypeError) as exc:
            self.get_logger().warning('usb_stereo 处理失败: %s' % exc,
                                      throttle_duration_sec=2.0)
            if not issues:
                issues.add('calibration-error')
            for pub, child_frame in ((self._big_pub, self._big_child_frame),
                                     (self._big_top_pub, self._big_top_child_frame),
                                     (self._sky_pub, self._sky_child_frame),
                                     (self._stack_pub, self._stack_child_frame)):
                self._publish_invalid(pub, stamp, frame, child_frame, issues)
            self._publish_invalid(self._ground_pub, stamp, frame,
                                  self._ground_child_frame, issues,
                                  TargetFace.POS_GROUND_CENTER)
        finally:
            self._publish_detections(
                stamp, frame, detections, issues, selected, pair,
                (time.perf_counter() - started) * 1000.0, timings, ground_center,
                stack_state)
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
