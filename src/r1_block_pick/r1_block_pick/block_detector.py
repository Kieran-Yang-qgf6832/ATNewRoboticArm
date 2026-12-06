"""从对齐的 RGB-D 帧发布箱体顶面的 TargetFace 与 target_face TF。

输出约定与 view/red_quad_detector 相同：
- TF 父帧 = 彩色消息的 header.frame_id（相机光学系），子帧 = child_frame_id；
- TargetFace.header.stamp 与 TF stamp 完全一致，都是图像时间戳；
- pose 是顶面中心、+Z 指向箱内，normal 是朝相机的顶面外法线。

检测本身沿用 r1_block_pick 的 RGB-D 分面流程，坐标不再换到基座系：
相机外参只用于把世界 +Z 变到相机系（up_cam），目标位姿直接留在光学系，
由 TF 链把它串到 base_link。
"""

from collections import deque
from concurrent.futures import ThreadPoolExecutor
import math
import time

import numpy as np
import cv2
import message_filters
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Pose, PoseArray
from rclpy.node import Node
from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from robot_msgs.msg import TargetFace
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import (Buffer, TransformBroadcaster, TransformException,
                     TransformListener)

from .geometry import rotation
from .target_face import (invalid_target, target_face_from_grasp,
                          transform_from_target, up_cam_from_world_rotation)
from .vision.config import load_config
from .vision.geometry import Frame
from .vision.grasp import build_targets
from .vision.pipeline import run
from .vision.preview import draw_preview, label
from .vision.rules import EARTH, SKY, UNKNOWN

MAX_FUTURE_S = 0.025


def parse_camera_roi(value):
    if not value.strip():
        return None
    try:
        x, y, width, height = map(int, value.split(","))
        if x >= 0 and y >= 0 and width > 0 and height > 0:
            return x, y, width, height
    except ValueError:
        pass
    raise ValueError("camera_roi 必须是空字符串或 x,y,width,height 四个像素整数")


class BlockDetector(Node):
    def __init__(self):
        super().__init__("block_detector")
        color = self.declare_parameter(
            "color_topic", "/camera/camera/color/image_raw").value
        depth = self.declare_parameter(
            "depth_topic",
            "/camera/camera/aligned_depth_to_color/image_raw").value
        info = self.declare_parameter(
            "info_topic", "/camera/camera/color/camera_info").value
        self.camera_only = bool(
            self.declare_parameter("camera_only", False).value)
        self.world_frame = str(
            self.declare_parameter("world_frame", "base_link").value).strip()
        self.child_frame_id = str(
            self.declare_parameter("child_frame_id", "target_face").value).strip()
        target_topic = str(
            self.declare_parameter("target_topic", "target_face").value).strip()
        self.parent_frame_fallback = str(
            self.declare_parameter(
                "parent_frame_fallback", "camera_color_optical_frame").value).strip()
        self.camera_axis = str(
            self.declare_parameter("camera_axis", "optical").value).strip().lower()
        self.publish_target = bool(
            self.declare_parameter("publish_target", True).value)
        self.publish_pose_array = bool(
            self.declare_parameter("publish_pose_array", False).value)
        self._publish_preview = bool(
            self.declare_parameter("publish_preview", True).value)
        self.log_sky_faces = bool(
            self.declare_parameter("log_sky_faces", False).value)
        config = self.declare_parameter("vision_config", "").value
        self.max_age = float(
            self.declare_parameter("max_input_age", 0.35).value)
        if not 0.05 <= self.max_age <= 1.0:
            raise ValueError("max_input_age 必须在 0.05 至 1.0 秒之间")
        self.rectified = bool(
            self.declare_parameter("rectified_input", False).value)
        self.camera_roi = parse_camera_roi(
            str(self.declare_parameter("camera_roi", "").value))
        # 仿真图像的 stamp 是 MuJoCo 仿真时间，而节点时钟（use_sim_time=false）
        # 是墙钟；两者相差极大时 frame_age_error() 会把每一帧都判过期。这个开关让
        # 节点直接信任图像时间戳，与 view/red_quad_detector 的 stamp_from_image 同义。
        self.stamp_from_image = bool(
            self.declare_parameter("stamp_from_image", False).value)
        qos_name = str(
            self.declare_parameter("image_qos", "sensor").value).strip().lower()
        if qos_name == "reliable":
            self._image_qos = QoSProfile(
                depth=10, reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST)
        else:
            self._image_qos = qos_profile_sensor_data

        self.rectification = (None, None)

        self.config = load_config(config, overrides={
            "grasp.tool_type": "suction",
            "grasp.include_unknown": False,
            "robot.T_base_cam_path": None,
            "robot.T_base_cam": None,
            "robot.up_cam": None,
            "robot.up_in_base": [0.0, 0.0, 1.0],
        })
        self.preview_up = None
        if self.camera_only:
            pitch = float(
                self.declare_parameter("camera_pitch_deg", 35.0).value)
            if not 0.0 <= pitch <= 90.0:
                raise ValueError("camera_pitch_deg 必须在 0 至 90 度之间")
            angle = math.radians(pitch)
            self.preview_up = [0.0, -math.cos(angle), -math.sin(angle)]
            self.config["robot"]["up_cam"] = self.preview_up
        if not self.world_frame:
            raise ValueError("world_frame 不能为空")
        if self.config.rules.min_sky_faces not in (2, 3):
            raise ValueError("min_sky_faces 必须为 2 或 3")
        center_tolerance = float(self.config.grasp.sky_face_center_tolerance_m)
        if not math.isfinite(center_tolerance) or center_tolerance <= 0.0:
            raise ValueError("sky_face_center_tolerance_m 必须是有限正数")

        self.bridge = CvBridge()

        self.pose_pubs = {}
        if not self.camera_only:
            self.tf = Buffer(node=self)
            self.listener = TransformListener(self.tf, self)
            if self.publish_target:
                self._target_pub = self.create_publisher(
                    TargetFace, target_topic, 10)
                self._tf_broadcaster = TransformBroadcaster(self)
            if self.publish_pose_array:
                for kind in (EARTH, SKY):
                    self.pose_pubs[kind] = self.create_publisher(
                        PoseArray, f"/r1/blocks/{kind}", 1)
        self.preview = None
        if self._publish_preview:
            self.preview = self.create_publisher(
                Image, "/r1/blocks/preview", 1)
        self.last_preview = 0.0
        self.latest_color = None
        self._valid: bool | None = None
        self.pending = deque(maxlen=16)
        self.inputs = [
            message_filters.Subscriber(
                self, Image, color, qos_profile=self._image_qos),
            message_filters.Subscriber(
                self, Image, depth, qos_profile=self._image_qos),
            message_filters.Subscriber(
                self, CameraInfo, info, qos_profile=self._image_qos),
        ]
        self.sync = message_filters.ApproximateTimeSynchronizer(
            self.inputs, 4, 0.025)
        self.sync.registerCallback(self.queue_frame)
        self.inputs[0].registerCallback(self.remember_color)
        self.cluster_workers = ThreadPoolExecutor(
            max_workers=4, thread_name_prefix="r1-vision")
        self.timer = self.create_timer(0.02, self.process_frame)

    def destroy_node(self):
        self.cluster_workers.shutdown()
        return super().destroy_node()

    def remember_color(self, color):
        self.latest_color = color

    def queue_frame(self, color, depth, info):
        error = self.frame_age_error(color, depth, self.get_clock().now())
        if error:
            self.get_logger().warning(
                f"收到同步帧时，{error}", throttle_duration_sec=2.0)
            return
        self.pending.append((color, depth, info))

    def process_frame(self):
        """取最新一帧未过期的图像处理；TF 查询在 publish_frame 里做。"""
        now = self.get_clock().now()
        for index in range(len(self.pending) - 1, -1, -1):
            color, depth, info = self.pending[index]
            if self.frame_age_error(color, depth, now):
                continue
            for _ in range(index + 1):
                self.pending.popleft()
            self.publish_frame(color, depth, info)
            return
        if (self.latest_color is None or not self.preview
                or not self.preview.get_subscription_count()
                or time.monotonic() - self.last_preview < 0.2):
            return
        self.publish_preview(
            self.latest_color, None, {},
            "Waiting for fresh synchronized RGB-D")

    def frame_age_error(self, color, depth, now):
        """RGB-D 双时间戳都新鲜才返回 None；仿真直接信任图像时间戳。"""
        color_stamp = Time.from_msg(color.header.stamp)
        depth_stamp = Time.from_msg(depth.header.stamp)
        if not color_stamp.nanoseconds or not depth_stamp.nanoseconds:
            return "RGB-D 含零时间戳"
        if self.stamp_from_image:
            return None
        color_age = (now - color_stamp).nanoseconds / 1e9
        depth_age = (now - depth_stamp).nanoseconds / 1e9
        if all(-MAX_FUTURE_S <= age <= self.max_age
               for age in (color_age, depth_age)):
            return None
        return (f"RGB-D 帧龄超限（彩色 {color_age * 1000:+.1f} ms，"
                f"深度 {depth_age * 1000:+.1f} ms，"
                f"允许 {-MAX_FUTURE_S * 1000:.0f} 到 "
                f"{self.max_age * 1000:.0f} ms）")

    def publish_frame(self, color, depth, info):
        stamp = color.header.stamp
        parent = color.header.frame_id or self.parent_frame_fallback
        issues = []
        up_cam = None
        tf_error = ""
        if not self.camera_only:
            if self.camera_axis != "optical":
                issues.append("camera-axis")
            elif not parent:
                issues.append("parent-frame")
            elif self.world_frame:
                try:
                    transform = self.tf.lookup_transform(
                        self.world_frame, parent, Time.from_msg(stamp))
                except TransformException:
                    # 仿真里 robot_state_publisher 的 TF 可能比图像晚一帧，
                    # up 方向只需要相机的当前姿态，退回最新可用变换即可。
                    try:
                        transform = self.tf.lookup_transform(
                            self.world_frame, parent, Time())
                    except TransformException as exc:
                        tf_error = str(exc)
                if not tf_error:
                    up_cam = up_cam_from_world_rotation(
                        rotation(transform.transform.rotation))
            else:
                issues.append("no-world-up")

        self.config["robot"]["up_cam"] = (
            None if up_cam is None else [float(value) for value in up_cam])
        analysis = None
        targets = []
        try:
            analysis = run(self.decode_frame(color, depth, info),
                           self.config, executor=self.cluster_workers)
            targets = build_targets(analysis, self.config)
        except (cv2.error, CvBridgeError, TransformException,
                ValueError) as exc:
            issues.append("rgbd-error")
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)
        accepted = {target.block_index: target for target in targets}
        pick = targets[0] if targets else None

        if not self.camera_only and self.publish_target:
            valid = bool(pick is not None and up_cam is not None
                         and self.camera_axis == "optical" and parent)
            if valid:
                block = analysis.blocks[pick.block_index]
                msg = target_face_from_grasp(
                    pick, block, stamp, parent, self.child_frame_id)
            else:
                if not parent:
                    issues.append("parent-frame")
                if tf_error:
                    issues.append("tf-missing")
                elif up_cam is None and self.camera_axis == "optical":
                    issues.append("no-world-up")
                if pick is None:
                    issues.append("no-target")
                    if analysis is not None:
                        notes = " / ".join(analysis.notes[:3])
                        blocks = "，".join(
                            f"{block.decision.label} edge={block.edge_est * 100:.1f}cm"
                            f" dual={block.dual_color}"
                            for block in analysis.blocks)
                        reasons = " / ".join(
                            block.decision.reasons[-1]
                            for block in analysis.blocks if block.decision.reasons)
                        boundary = " / ".join(
                            "；".join(block.boundary.reasons)
                            for block in analysis.blocks if block.boundary.reasons)
                        face_info = "；".join(
                            f"#{block.index} faces={len(block.faces)}"
                            f"(fill={[round(float(f.fill_ratio), 2) for f in block.faces]}"
                            f" wh={[round(float(f.wh_ratio), 2) for f in block.faces]})"
                            for block in analysis.blocks)
                        self.get_logger().info(
                            f"无目标：{notes}；物块[{blocks}]；原因[{reasons}]；"
                            f"边界[{boundary}]；{face_info}",
                            throttle_duration_sec=2.0)
                seen = set()
                issues = [item for item in issues
                          if not (item in seen or seen.add(item))]
                msg = invalid_target(stamp, parent, self.child_frame_id, issues)
                self.get_logger().warning(
                    "目标无效: " + ", ".join(issues),
                    throttle_duration_sec=2.0)
            if valid:
                self._tf_broadcaster.sendTransform(
                    transform_from_target(msg))
            self._target_pub.publish(msg)
            self._report_target_state(msg.valid)

        if not self.camera_only and self.publish_pose_array:
            self.publish_pose_arrays(targets, parent, stamp)

        status = ""
        if analysis is not None:
            sky_count = sum(target.label == SKY for target in targets)
            earth_count = sum(target.label == EARTH for target in targets)
            status = f"Sky: {sky_count} | Earth: {earth_count}"
            if self.log_sky_faces:
                faces = [target.support_faces for target in targets
                         if target.label == SKY]
                self.get_logger().info(
                    f"天空块输出 {len(faces)} 个位姿，支持面数 {faces}",
                    throttle_duration_sec=1.0)
            rejected = [block for block in analysis.blocks
                        if block.decision.label == UNKNOWN]
            if rejected and self.camera_only:
                sizes = (self.config.rules.sky_edge_m,
                         self.config.rules.earth_edge_m)
                candidate = min(
                    rejected,
                    key=lambda block: min(abs(block.edge_est - size)
                                          for size in sizes))
                reasons = (candidate.decision.reasons
                           + candidate.boundary.reasons)
                self.get_logger().info(
                    "Rejected candidate: " + " / ".join(reasons),
                    throttle_duration_sec=3.0)
        elif tf_error:
            status = "Waiting for camera TF"
        if self.preview and self.preview.get_subscription_count():
            self.publish_preview(color, analysis, accepted, status, up_cam)

    def publish_pose_arrays(self, targets, parent, stamp):
        results = {kind: PoseArray() for kind in self.pose_pubs}
        for result in results.values():
            result.header.frame_id = parent
            result.header.stamp = stamp
        for target in targets:
            kind = target.label.lower()
            if kind not in results:
                continue
            pose = Pose()
            (pose.position.x, pose.position.y,
             pose.position.z) = map(float, target.grasp_position)
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w) = map(
                 float, target.quaternion)
            results[kind].poses.append(pose)
        for kind, result in results.items():
            self.pose_pubs[kind].publish(result)

    def _report_target_state(self, valid: bool) -> None:
        if self._valid == valid:
            return
        self._valid = valid
        if valid:
            self.get_logger().info(f"目标 {self.child_frame_id} 已有效")
        else:
            self.get_logger().warning(
                f"目标 {self.child_frame_id} 已失效（valid=false）")

    def publish_preview(self, color, analysis, accepted, status, up_cam=None):
        self.last_preview = time.monotonic()
        try:
            if analysis is None:
                image = self.bridge.imgmsg_to_cv2(color, "bgr8").copy()
                label(image, status, (10, 21), (250, 250, 250))
            else:
                image = draw_preview(
                    analysis, accepted, status,
                    up_cam=up_cam if up_cam is not None else self.preview_up,
                    show_reasons=True)
            msg = self.bridge.cv2_to_imgmsg(image, encoding="bgr8")
            msg.header = color.header
            self.preview.publish(msg)
        except (cv2.error, CvBridgeError, ValueError) as exc:
            self.get_logger().warning(
                f"预览图像失败：{exc}", throttle_duration_sec=2.0)

    def decode_frame(self, color, depth, info):
        frame_id = color.header.frame_id
        error = self.frame_age_error(color, depth, self.get_clock().now())
        if error:
            raise ValueError(f"开始识别时，{error}")
        if not frame_id or any(msg.header.frame_id != frame_id
                               for msg in (depth, info)):
            raise ValueError("彩色、对齐深度与内参必须使用同一光学坐标系")
        if (color.width, color.height) != (info.width, info.height):
            raise ValueError("图像与相机内参分辨率不一致")
        if self.rectified:
            intrinsics = np.asarray(info.p).reshape(3, 4)[:, :3]
        else:
            intrinsics = np.asarray(info.k).reshape(3, 3)
        if not np.isfinite(intrinsics).all() or min(
                intrinsics[0, 0], intrinsics[1, 1]) <= 0.0:
            raise ValueError("相机缺少有效内参")
        if self.camera_roi is not None:
            x, y, w, h = self.camera_roi
            if x + w > info.width or y + h > info.height:
                raise ValueError("camera_roi 超出相机画幅")
            rows, cols = slice(y, y + h), slice(x, x + w)
        else:
            rows, cols = slice(None), slice(None)
        bgr = self.bridge.imgmsg_to_cv2(color, "bgr8")
        depth_image = self.bridge.imgmsg_to_cv2(depth, "passthrough")
        if depth.encoding not in ("16UC1", "32FC1") or (
                depth_image.shape != bgr.shape[:2]):
            raise ValueError("需要与彩色对齐的 16UC1 或 32FC1 深度")
        if not self.rectified and any(info.d):
            if info.distortion_model not in (
                    "plumb_bob", "rational_polynomial"):
                raise ValueError(
                    f"不支持的彩色畸变模型：{info.distortion_model}")
            if not np.isfinite(info.d).all():
                raise ValueError("彩色畸变系数无效")
            key = (tuple(info.k), tuple(info.d), info.width, info.height)
            cached, maps = self.rectification
            if cached != key:
                maps = cv2.initUndistortRectifyMap(
                    intrinsics, np.asarray(info.d), None, intrinsics,
                    (info.width, info.height), cv2.CV_32FC1)
                self.rectification = key, maps
            roi_maps = tuple(rect[rows, cols] for rect in maps)
            bgr = cv2.remap(bgr, *roi_maps, cv2.INTER_LINEAR)
            depth_image = cv2.remap(
                depth_image, *roi_maps, cv2.INTER_NEAREST)
        else:
            bgr, depth_image = bgr[rows, cols], depth_image[rows, cols]
        if self.camera_roi is not None:
            intrinsics = intrinsics.copy()
            intrinsics[0, 2] -= x
            intrinsics[1, 2] -= y
        scale = 0.001 if depth.encoding == "16UC1" else 1.0
        return Frame(color=bgr,
                     depth=depth_image.astype(np.float32) * scale,
                     K=intrinsics)


def main():
    rclpy.init()
    node = None
    try:
        node = BlockDetector()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()