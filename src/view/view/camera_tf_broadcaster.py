"""统一相机 TF 发布节点。

一个可执行文件覆盖仿真和实机的相机链路，避免多处 static_transform_publisher
抢同一子帧：

``source:=mjcf``
    从 MuJoCo 场景（含 include）解析 ``<camera name=...>``，发布
    ``父 body -> camera_link -> camera_color_optical_frame`` 两段静态 TF。
    父帧取相机所在 body 的 name，worldbody 取 ``base_link``。

``source:=manual``
    从实机外参 YAML 读取 ``position_m`` 与 ``rpy_deg``，语义与 MJCF 的
    ``pos`` / ``xyaxes`` 一致（MuJoCo 相机机体），只发布
    ``parent_frame -> camera_link``；光学段由 RealSense 驱动提供。

``source:=handeye``
    从 easy_handeye2 的 ``.calib`` 读取 ``camera_link`` 位姿，只发布
    ``parent_frame -> camera_link``；父帧按标定类型选 ``robot_effector_frame``
    （eye_on_hand）或 ``robot_base_frame``（eye_on_base）。

缺文件、找不到相机或参数非法时直接抛错退出（fail fast），不静默发布错误 TF。
"""

from __future__ import annotations

from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from view import camera_geometry as geom


def _default_calib_file(name: str) -> Path | None:
    """工作区根目录下的 ``.ros/easy_handeye2/<name>.calib``。"""
    candidates = []
    try:
        # <ws>/install/view -> <ws>
        candidates.append(Path(get_package_prefix("view")).parents[1])
    except Exception:
        pass
    candidates.append(Path.cwd())
    for root in candidates:
        path = root / ".ros" / "easy_handeye2" / (name + ".calib")
        if path.is_file():
            return path
    return None


class CameraTfBroadcaster(Node):

    def __init__(self):
        super().__init__("camera_tf_broadcaster")
        self.declare_parameter("source", "manual")
        self.declare_parameter("scene_path", "")
        self.declare_parameter("camera_name", "vision_camera")
        self.declare_parameter("camera_names", "")
        self.declare_parameter("extrinsics_file", "")
        self.declare_parameter("arm_type", "")
        self.declare_parameter("calib_file", "")
        self.declare_parameter("handeye_name", "arm5dof_realsense")
        self.declare_parameter("parent_frame", "")
        self.declare_parameter("child_frame", "")
        self.declare_parameter("optical_frame", geom.DEFAULT_OPTICAL_FRAME)

        self._source = str(self.get_parameter("source").value).strip().lower()
        if self._source not in ("mjcf", "manual", "handeye"):
            raise ValueError(
                "source 只支持 mjcf / manual / handeye（收到 %r）" % self._source)

        self._broadcaster = StaticTransformBroadcaster(self)
        transforms = self._build_transforms()
        self._broadcaster.sendTransform(transforms)
        for transform in transforms:
            self.get_logger().info(
                "camera_tf[%s]: %s -> %s xyz=[%.6f %.6f %.6f] "
                "quat=[%.6f %.6f %.6f %.6f]"
                % (self._source, transform.header.frame_id,
                   transform.child_frame_id,
                   transform.transform.translation.x,
                   transform.transform.translation.y,
                   transform.transform.translation.z,
                   transform.transform.rotation.x,
                   transform.transform.rotation.y,
                   transform.transform.rotation.z,
                   transform.transform.rotation.w))

    # ------------------------------------------------------------------
    # 参数辅助
    # ------------------------------------------------------------------

    def _string(self, name: str) -> str:
        return str(self.get_parameter(name).value or "").strip()

    def _transform(self, parent: str, child: str, position, quat):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.x = float(position[0])
        transform.transform.translation.y = float(position[1])
        transform.transform.translation.z = float(position[2])
        transform.transform.rotation.x = float(quat[0])
        transform.transform.rotation.y = float(quat[1])
        transform.transform.rotation.z = float(quat[2])
        transform.transform.rotation.w = float(quat[3])
        return transform

    # ------------------------------------------------------------------
    # 三种数据源
    # ------------------------------------------------------------------

    def _build_transforms(self):
        if self._source == "mjcf":
            return self._build_mjcf()
        if self._source == "manual":
            return self._build_manual()
        return self._build_handeye()

    def _build_mjcf(self):
        scene_path = self._string("scene_path")
        if not scene_path:
            raise ValueError("source=mjcf 时必须提供 scene_path")
        names = [name.strip() for name in self._string("camera_names").split(",")
                 if name.strip()]
        if not names:
            names = [self._string("camera_name")]
        transforms = []
        for name in names:
            camera = geom.find_camera(scene_path, name)
            parent = self._string("parent_frame") or camera.parent_frame
            if len(names) == 1:
                child = self._string("child_frame") or geom.DEFAULT_CHILD_FRAME
                optical = self._string("optical_frame") or geom.DEFAULT_OPTICAL_FRAME
            else:
                child = name + "_link"
                optical = name + "_optical_frame"
            quat_link = geom.camera_link_from_mujoco_body(camera.quat)
            transforms.extend([
                self._transform(parent, child, camera.position, quat_link),
                # 仿真没有 RealSense 驱动，光学段由本节点补上。
                self._transform(child, optical, (0.0, 0.0, 0.0),
                                geom.OPTICAL_FROM_LINK_QUAT),
            ])
        return transforms

    def _build_manual(self):
        extrinsics_file = self._string("extrinsics_file")
        if not extrinsics_file:
            raise ValueError("source=manual 时必须提供 extrinsics_file")
        config = geom.load_manual_extrinsics(extrinsics_file, self._string("arm_type") or None)
        parent = self._string("parent_frame") or config.parent_frame
        child = self._string("child_frame") or config.child_frame
        optical = self._string("optical_frame") or config.optical_frame
        quat_mujoco = geom.quat_from_rpy_deg(*config.rpy_deg)
        quat_link = geom.camera_link_from_mujoco_body(quat_mujoco)
        self.get_logger().info(
            "manual 外参: %s parent=%s child=%s optical=%s "
            "position_m=[%.6f %.6f %.6f] rpy_deg=[%.3f %.3f %.3f]"
            % (extrinsics_file, parent, child, optical,
               config.position[0], config.position[1], config.position[2],
               config.rpy_deg[0], config.rpy_deg[1], config.rpy_deg[2]))
        return [self._transform(parent, child, config.position, quat_link)]

    def _build_handeye(self):
        calib_file = self._string("calib_file")
        if calib_file:
            path = Path(calib_file)
        else:
            path = _default_calib_file(self._string("handeye_name"))
        if path is None or not path.is_file():
            raise FileNotFoundError(
                "没找到手眼标定文件；请传 calib_file:=/abs/path/xxx.calib，"
                "或把 <name>.calib 放到 <工作区>/.ros/easy_handeye2/")
        calibration = geom.load_handeye_calibration(str(path))
        parent = self._string("parent_frame") or calibration.parent_frame
        child = self._string("child_frame") or calibration.child_frame
        self.get_logger().info(
            "handeye 外参: %s type=%s parent=%s child=%s"
            % (path, calibration.calibration_type or "未知",
               parent, child))
        return [self._transform(parent, child, calibration.position,
                                calibration.quat)]


def main(args=None):
    rclpy.init(args=args)
    node = CameraTfBroadcaster()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
