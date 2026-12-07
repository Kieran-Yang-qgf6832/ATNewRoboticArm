"""相机 TF 的共享几何、MJCF 解析与外参配置加载。

约定（仿真和实机共用同一套语义）：

* MuJoCo 相机机体帧：X 右、Y 上、光轴沿 -Z；
* ROS 光学帧：X 右、Y 下、光轴沿 +Z，两者只差绕 X 轴 180°；
* RealSense ``camera_link`` 到 ``camera_color_optical_frame`` 的固定旋转为
  ``OPTICAL_FROM_LINK_QUAT``；
* 实机 YAML 的 ``rpy_deg`` 描述 MuJoCo 相机机体相对父帧的姿态，按父帧固定轴
  依次绕 X、Y、Z 旋转（``R = Rz(yaw) · Ry(pitch) · Rx(roll)``），单位为度；
* ``position_m`` 是相机机体原点（光心）相对父帧的位置，与 MJCF ``<camera pos>``
  同语义。

本模块不依赖 ROS，便于单元测试；节点只负责把解析结果发成静态 TF。
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import yaml

# MuJoCo 相机机体帧 -> ROS 光学帧：绕 X 轴 180°。
MUJOCO_CAMERA_TO_OPTICAL_QUAT = (1.0, 0.0, 0.0, 0.0)

# RealSense camera_link -> camera_color_optical_frame 的固定旋转。
# 等价于绕 X -90° 再绕 Z -90°，与 realsense2_camera 驱动发布的一致。
OPTICAL_FROM_LINK_QUAT = (-0.5, 0.5, -0.5, 0.5)

DEFAULT_CHILD_FRAME = "camera_link"
DEFAULT_OPTICAL_FRAME = "camera_color_optical_frame"
DEFAULT_PARENT_FRAME = "link4"


class CameraNotFound(RuntimeError):
    """MJCF（含 include）里没有找到指定相机。"""


@dataclass(frozen=True)
class CameraDefinition:
    """MJCF 里的一台相机。"""

    name: str
    parent_frame: str
    position: tuple[float, float, float]
    quat: tuple[float, float, float, float]


@dataclass(frozen=True)
class ManualExtrinsics:
    """实机手动外参（YAML）。"""

    parent_frame: str
    child_frame: str
    optical_frame: str
    position: tuple[float, float, float]
    rpy_deg: tuple[float, float, float]


@dataclass(frozen=True)
class HandeyeCalibration:
    """easy_handeye2 标定文件。"""

    path: str
    calibration_type: str
    parent_frame: str
    child_frame: str
    position: tuple[float, float, float]
    quat: tuple[float, float, float, float]


# ---------------------------------------------------------------------------
# 四元数与旋转
# ---------------------------------------------------------------------------

def normalized(vector) -> list[float]:
    norm = math.sqrt(sum(value * value for value in vector))
    if norm < 1e-12:
        raise ValueError("零向量无法归一化")
    return [float(value) / norm for value in vector]


def cross(first, second) -> list[float]:
    return [
        first[1] * second[2] - first[2] * second[1],
        first[2] * second[0] - first[0] * second[2],
        first[0] * second[1] - first[1] * second[0],
    ]


def canonical(quat):
    """统一到 w >= 0，打印出来的 TF 数值更直观。"""
    if quat[3] < 0.0 or (abs(quat[3]) < 1e-12 and quat[0] < 0.0):
        return [-value for value in quat]
    return list(quat)


def quat_from_matrix(matrix) -> list[float]:
    """旋转矩阵 -> (x, y, z, w)。"""
    m00, m01, m02 = matrix[0]
    m10, m11, m12 = matrix[1]
    m20, m21, m22 = matrix[2]
    trace = m00 + m11 + m22
    if trace > 0.0:
        scale = 2.0 * math.sqrt(trace + 1.0)
        quat = [(m21 - m12) / scale, (m02 - m20) / scale,
                (m10 - m01) / scale, 0.25 * scale]
    elif m00 > m11 and m00 > m22:
        scale = 2.0 * math.sqrt(1.0 + m00 - m11 - m22)
        quat = [0.25 * scale, (m01 + m10) / scale,
                (m02 + m20) / scale, (m21 - m12) / scale]
    elif m11 > m22:
        scale = 2.0 * math.sqrt(1.0 + m11 - m00 - m22)
        quat = [(m01 + m10) / scale, 0.25 * scale,
                (m12 + m21) / scale, (m02 - m20) / scale]
    else:
        scale = 2.0 * math.sqrt(1.0 + m22 - m00 - m11)
        quat = [(m02 + m20) / scale, (m12 + m21) / scale,
                0.25 * scale, (m10 - m01) / scale]
    return canonical(normalized(quat))


def quat_from_xyaxes(x_axis, y_axis) -> list[float]:
    """MuJoCo ``xyaxes`` -> 相机机体帧四元数（X 右、Y 上、Z 后）。"""
    x_axis = normalized(x_axis)
    z_axis = normalized(cross(x_axis, y_axis))
    y_axis = cross(z_axis, x_axis)
    matrix = [[x_axis[0], y_axis[0], z_axis[0]],
              [x_axis[1], y_axis[1], z_axis[1]],
              [x_axis[2], y_axis[2], z_axis[2]]]
    return quat_from_matrix(matrix)


def quat_multiply(lhs, rhs) -> list[float]:
    lx, ly, lz, lw = lhs
    rx, ry, rz, rw = rhs
    return normalized([
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    ])


def quat_inverse(quat) -> list[float]:
    norm_square = sum(value * value for value in quat)
    if norm_square < 1e-12:
        raise ValueError("零四元数没有逆")
    return [-quat[0] / norm_square, -quat[1] / norm_square,
            -quat[2] / norm_square, quat[3] / norm_square]


def quat_from_rpy_deg(roll_deg: float, pitch_deg: float,
                      yaw_deg: float) -> list[float]:
    """父帧固定轴 RPY（度）-> 四元数：R = Rz(yaw) · Ry(pitch) · Rx(roll)。"""
    half_roll = math.radians(roll_deg) / 2.0
    half_pitch = math.radians(pitch_deg) / 2.0
    half_yaw = math.radians(yaw_deg) / 2.0
    q_roll = (math.sin(half_roll), 0.0, 0.0, math.cos(half_roll))
    q_pitch = (0.0, math.sin(half_pitch), 0.0, math.cos(half_pitch))
    q_yaw = (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))
    return canonical(quat_multiply(q_yaw, quat_multiply(q_pitch, q_roll)))


def camera_link_from_mujoco_body(quat_mujoco):
    """MuJoCo 相机机体姿态 -> RealSense ``camera_link`` 姿态。

    MuJoCo 机体先转成 ROS 光学帧（绕 X 180°），再乘 ``camera_link`` 到光学帧
    规范旋转的逆，得到要发布的 ``camera_link``。
    """
    quat_optical = quat_multiply(quat_mujoco, MUJOCO_CAMERA_TO_OPTICAL_QUAT)
    quat_link = quat_multiply(quat_optical, quat_inverse(OPTICAL_FROM_LINK_QUAT))
    return canonical(quat_link)


# ---------------------------------------------------------------------------
# MJCF 相机解析
# ---------------------------------------------------------------------------

def _floats(text: str, count: int, what: str) -> tuple[float, ...]:
    values = [float(value) for value in text.split()]
    if len(values) != count:
        raise ValueError("%s 需要 %d 个数，实际 %r" % (what, count, text))
    return tuple(values)


def _camera_in_root(root, name: str) -> CameraDefinition | None:
    def find_parent(node):
        for child in list(node):
            if child.tag == "camera" and child.get("name") == name:
                return node
            found = find_parent(child)
            if found is not None:
                return found
        return None

    parent = find_parent(root)
    if parent is None:
        return None
    if parent.tag == "worldbody":
        parent_frame = "base_link"
    else:
        parent_frame = parent.get("name")
        if not parent_frame:
            raise ValueError(
                "camera %s 的父 body 没有 name，无法生成 TF 父帧" % name)

    camera = next(child for child in parent
                  if child.tag == "camera" and child.get("name") == name)
    position = _floats(camera.get("pos", "0 0 0"), 3, "camera pos")
    if camera.get("quat") is not None:
        quat = _floats(camera.get("quat"), 4, "camera quat")
    elif camera.get("xyaxes") is not None:
        axes = _floats(camera.get("xyaxes"), 6, "camera xyaxes")
        quat = quat_from_xyaxes(axes[:3], axes[3:])
    else:
        raise ValueError(
            "camera %s 需要显式写 quat 或 xyaxes；euler/axisangle/zaxis 未被支持，"
            "避免静默按单位朝向处理而发布错误的 TF" % name)
    return CameraDefinition(name=name, parent_frame=parent_frame,
                            position=position, quat=tuple(quat))


def find_camera(scene_path: str, name: str = "vision_camera",
                _seen=None) -> CameraDefinition:
    """在 MJCF 场景及其 include 文件里找相机，返回位姿与父帧。

    相机可以定义在被 include 的机械臂文件里（眼在手上就是这种结构），
    因此这里递归展开 include。父帧取相机所在 body 的 name，worldbody 取
    ``base_link``。
    """
    path = os.path.abspath(scene_path)
    seen = set() if _seen is None else _seen
    if path in seen:
        raise RuntimeError("MJCF include 出现循环：%s" % path)
    seen.add(path)

    root = ET.parse(path).getroot()
    found = _camera_in_root(root, name)
    if found is not None:
        return found

    for include in root.iter("include"):
        relative = include.get("file")
        if not relative:
            continue
        child = os.path.join(os.path.dirname(path), relative)
        if not os.path.isfile(child):
            continue
        try:
            return find_camera(child, name, seen)
        except CameraNotFound:
            continue
    raise CameraNotFound(
        "在 %s 及其 include 里找不到 camera name=%r" % (scene_path, name))


# ---------------------------------------------------------------------------
# 外参文件
# ---------------------------------------------------------------------------

def _load_yaml(path: str):
    resolved = Path(path)
    if not resolved.is_file():
        raise FileNotFoundError("外参文件不存在：%s" % resolved)
    with open(resolved, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle.read())
    if not isinstance(data, dict):
        raise ValueError("外参文件 %s 顶层必须是映射" % resolved)
    return data


def _vector(data, key: str, count: int, name: str) -> tuple[float, ...]:
    value = data.get(key)
    if not isinstance(value, (list, tuple)) or len(value) != count:
        raise ValueError("%s 的 %s 需要 %d 个数，实际 %r"
                         % (name, key, count, value))
    numbers = tuple(float(item) for item in value)
    if not all(math.isfinite(item) for item in numbers):
        raise ValueError("%s 的 %s 含非有限值" % (name, key))
    return numbers


def load_manual_extrinsics(path: str, arm_type: str | None = None) -> ManualExtrinsics:
    """读取臂型总配置里的 camera 段（XYZ + RPY 度）。"""
    data = _load_yaml(path)
    if "camera" in data:
        data = data["camera"]
        if arm_type:
            config_arm = str(data.get("arm_type") or "").strip()
            # camera 段不含 arm_type 时，用顶层字段校验，防止传错臂型文件。
            if not config_arm:
                root = _load_yaml(path)
                config_arm = str(root.get("arm_type") or "").strip()
            if config_arm and config_arm != arm_type:
                raise ValueError("相机外参文件 %s 属于 %s，不是 %s" % (path, config_arm, arm_type))
    name = str(data.get("parent_frame") or "").strip()
    if not name:
        raise ValueError("外参文件 %s 缺少 parent_frame" % path)
    child = str(data.get("child_frame") or DEFAULT_CHILD_FRAME).strip()
    optical = str(data.get("optical_frame") or DEFAULT_OPTICAL_FRAME).strip()
    position = _vector(data, "position_m", 3, path)
    rpy = _vector(data, "rpy_deg", 3, path)
    return ManualExtrinsics(parent_frame=name, child_frame=child,
                            optical_frame=optical, position=position,
                            rpy_deg=rpy)


def load_handeye_calibration(path: str) -> HandeyeCalibration:
    """读取 easy_handeye2 的 ``.calib`` 文件。

    ``eye_on_hand`` 的变换父帧是 ``robot_effector_frame``（如 link4），
    ``eye_on_base`` 的父帧是 ``robot_base_frame``（如 base_link）；子帧都是
    ``tracking_base_frame``（camera_link）。
    """
    data = _load_yaml(path)
    transform = data.get("transform") or {}
    translation = transform.get("translation") or {}
    rotation = transform.get("rotation") or {}
    for axis in ("x", "y", "z"):
        if axis not in translation:
            raise ValueError("%s 的 transform.translation 缺 %s" % (path, axis))
    for axis in ("x", "y", "z", "w"):
        if axis not in rotation:
            raise ValueError("%s 的 transform.rotation 缺 %s" % (path, axis))

    parameters = data.get("parameters") or {}
    calibration_type = str(parameters.get("calibration_type") or "").strip()
    child = str(parameters.get("tracking_base_frame")
                or DEFAULT_CHILD_FRAME).strip()
    if calibration_type == "eye_on_hand":
        parent = str(parameters.get("robot_effector_frame")
                     or DEFAULT_PARENT_FRAME).strip()
    else:
        parent = str(parameters.get("robot_base_frame") or "base_link").strip()

    position = (float(translation["x"]), float(translation["y"]),
                float(translation["z"]))
    quat = (float(rotation["x"]), float(rotation["y"]),
            float(rotation["z"]), float(rotation["w"]))
    if not all(math.isfinite(value) for value in position + quat):
        raise ValueError("%s 的 transform 含非有限值" % path)
    return HandeyeCalibration(path=str(path), calibration_type=calibration_type,
                              parent_frame=parent, child_frame=child,
                              position=position, quat=quat)
