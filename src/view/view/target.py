"""视觉目标面的纯算法：选面/反算顶面、法线姿态、深度校正与锁定滞回。

不 import rclpy 或任何 ROS 消息，节点只把这里的结果编组成 TF 与 TargetFace。
约定：
- 所有坐标都在相机光学系（X 右、Y 下、Z 沿光轴朝前），单位米。
- normal 是面外单位法线，朝相机（normal·center < 0）；
  目标帧的 +Z = -normal，即指向箱内、远离相机，供末端工具对齐。
- 面上坐标系的 Y 取图像竖直向上在面内的投影，X = Y×Z，退化时用 X_cam 投影回退。

两种发布模式（节点参数 target_face_mode）：
- frontal：在可见面里选最正对相机的那个，沿用上面「图像向上」的定轴；
- top：不管顶面可不可见，一律发布箱体顶面。顶面由可见面 + 箱体模型反算，
  「上」是世界 +Z 经 TF 变到相机系后的向量（调用方传入），目标帧 X 取
  世界 X 在顶面内的投影，因此输出与相机装在哪、箱子转多少度都无关。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

from view import planes
from view.vision import Detection

# 光学系里图像竖直向上是 -Y；法线与它接近平行时改用图像右方向
CAMERA_UP = np.array([0.0, -1.0, 0.0])
CAMERA_RIGHT = np.array([1.0, 0.0, 0.0])
MIN_PROJECTION = 1e-6
MIN_NORM = 1e-9


@dataclass(frozen=True)
class TargetSample:
    """一帧选出的目标面，节点据此发布 TF 与消息。"""

    center: np.ndarray           # (3,) 面心，相机系
    normal: np.ndarray           # (3,) 单位法线，朝相机
    rotation: np.ndarray         # (3, 3) 列向量为 X/Y/Z，Z = -normal
    width: float
    height: float
    mode: str                    # single / dual / triple
    reprojection_error_px: float
    plane_rms_m: float
    incidence_deg: float
    position_source: str         # pnp / depth / cloud
    face_index: int              # 分面模式选中的面序号；单面为 -1
    box_center: np.ndarray | None
    box_size: np.ndarray | None
    issues: tuple[str, ...]


@dataclass(frozen=True)
class TrackerState:
    """节点每帧的发布决策。"""

    sample: TargetSample | None  # 用于 TF 与消息的位姿；None 表示完全失效
    valid: bool                  # 下游门禁
    hysteresis_count: int
    publish_tf: bool


def _unit(vector: np.ndarray) -> np.ndarray:
    vector = np.asarray(vector, dtype=np.float64).reshape(3)
    norm = float(np.linalg.norm(vector))
    return vector / norm if norm > MIN_NORM else np.array([0.0, 0.0, 1.0])


def _any_perp(axis: np.ndarray) -> np.ndarray:
    """取一个与 axis 垂直的单位向量。"""
    helper = CAMERA_UP if abs(float(axis[1])) < 0.9 else CAMERA_RIGHT
    return _unit(np.cross(axis, helper))


def rotation_from_normal(normal: np.ndarray) -> np.ndarray:
    """由朝相机的法线构造面上坐标系，列向量为 X/Y/Z。

    X = Y×Z，故 X×Y = Z，是右手系；法线接近竖直时 Y 的投影退化，
    改用图像右方向在面内的投影，保证任何视角都能给出确定姿态。
    """
    z = -_unit(normal)
    y = CAMERA_UP - z * float(z @ CAMERA_UP)
    if float(np.linalg.norm(y)) < MIN_PROJECTION:
        y = CAMERA_RIGHT - z * float(z @ CAMERA_RIGHT)
    if float(np.linalg.norm(y)) < MIN_PROJECTION:
        y = _any_perp(z)
    y = _unit(y)
    x = _unit(np.cross(y, z))
    y = np.cross(z, x)           # 重新正交化，消掉浮点误差
    return np.column_stack([x, y, z])


def rotation_from_reference(normal: np.ndarray,
                           reference: np.ndarray) -> np.ndarray:
    """由朝相机的法线 + 一条参考方向构造面上坐标系，列向量为 X/Y/Z。

    顶面模式下 reference 传世界 X 在相机系的向量，于是 X 只由「上」与世界轴
    决定，与相机位置、箱体 yaw 都无关；参考方向与法线平行时（顶面恰好侧对
    世界 X，实际不会发生）退回任意面内轴。
    """
    z = -_unit(normal)
    x = np.asarray(reference, dtype=np.float64).reshape(3)
    x = x - z * float(z @ x)
    if float(np.linalg.norm(x)) < MIN_PROJECTION:
        x = _any_perp(z)
    x = _unit(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def rotation_from_quaternion(x: float, y: float, z: float,
                             w: float) -> np.ndarray:
    """四元数转 3x3 旋转矩阵；TF 结果在节点侧直接换算，不依赖 tf2 的 Python 转换。"""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < MIN_NORM:
        return np.eye(3)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def quaternion_from_rotation(rotation: np.ndarray) -> tuple[float, float, float, float]:
    """旋转矩阵转 (x, y, z, w) 四元数；不引入 tf_transformations 依赖。"""
    m = np.asarray(rotation, dtype=np.float64).reshape(3, 3)
    m00, m01, m02 = m[0]
    m10, m11, m12 = m[1]
    m20, m21, m22 = m[2]
    trace = m00 + m11 + m22
    if trace > 0.0:
        s = 2.0 * np.sqrt(trace + 1.0)
        q = np.array([(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s])
    elif m00 > m11 and m00 > m22:
        s = 2.0 * np.sqrt(1.0 + m00 - m11 - m22)
        q = np.array([0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s])
    elif m11 > m22:
        s = 2.0 * np.sqrt(1.0 + m11 - m00 - m22)
        q = np.array([(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s])
    else:
        s = 2.0 * np.sqrt(1.0 + m22 - m00 - m11)
        q = np.array([(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s])
    q = q / float(np.linalg.norm(q))
    if q[3] < 0.0:              # 统一 w >= 0，避免同一姿态两种表示来回跳
        q = -q
    return float(q[0]), float(q[1]), float(q[2]), float(q[3])


def incidence_of(center: np.ndarray, normal: np.ndarray) -> float:
    return planes.incidence_degrees(center, normal)


def plane_rms(face: planes.Face) -> float:
    """面内点到拟合平面的 RMS 距离（米），作为分面模式的质量指标。"""
    points = face.plane.points
    if len(points) == 0:
        return 0.0
    residual = points @ face.plane.normal + face.plane.offset
    return float(np.sqrt(np.mean(residual * residual)))


def select_face_index(faces: tuple[planes.Face, ...]) -> int:
    """frontal 模式选目标面：法线与视线夹角最小（最正对相机）的那个。"""
    if not faces:
        return -1
    angles = [incidence_of(face.center, face.z_axis) for face in faces]
    return int(np.argmin(angles))


def correct_center(tvec: np.ndarray, distance: float | None
                   ) -> tuple[np.ndarray, str]:
    """用 quad 中心深度中值校正 PnP 平移，返回 (中心, 位置来源)。

    PnP 把四角当成 square_size_mm 的正方形来解，tvec 的 Z 与假定边长成正比；
    深度图给的是沿光轴的 Z，所以按 Z 的比例缩放整个 tvec，方向与 X/Y 保持不变。
    """
    tvec = np.asarray(tvec, dtype=np.float64).reshape(3)
    if distance is None or not np.isfinite(distance) or distance <= 0.0:
        return tvec, 'pnp'
    if tvec[2] <= MIN_NORM:
        return tvec, 'pnp'
    return tvec * (float(distance) / tvec[2]), 'depth'


# 目标面发布模式，与节点参数 target_face_mode 一一对应
FACE_MODES = ('frontal', 'top')


def sample_from_detection(detection: Detection,
                          square_size_mm: float,
                          mode: str = 'frontal',
                          up: np.ndarray | None = None,
                          world_x: np.ndarray | None = None,
                          max_tilt_deg: float = 20.0) -> TargetSample | None:
    """把一帧检测结果解释成要发布的目标面；无可用位姿时返回 None。

    mode='frontal'：在可见面里选最正对相机的那个，沿用原行为；
    mode='top'：一律发布箱体顶面。up 是世界 +Z 在相机系的方向（必须给，
    否则返回 None —— 猜「上」正是这次要根除的错误）；world_x 是世界 +X
    在相机系的方向，用来把目标帧的 yaw 钉在世界轴上。
    """
    if mode == 'top':
        return _sample_top(detection, square_size_mm, up, world_x, max_tilt_deg)
    return _sample_frontal(detection, square_size_mm)


def _sample_frontal(detection: Detection,
                    square_size_mm: float) -> TargetSample | None:
    """frontal：分面时选最正对相机的可见面；单面时取 quad #0 的 PnP 结果。"""
    box = detection.box
    box_center = None if box is None else np.asarray(box.center, dtype=np.float64)
    box_size = None if box is None else np.asarray(box.size, dtype=np.float64)

    if detection.mode in ('dual', 'triple') and detection.faces:
        index = select_face_index(detection.faces)
        face = detection.faces[index]
        center = np.asarray(face.center, dtype=np.float64).reshape(3)
        normal = _unit(face.z_axis)
        if float(normal @ center) > 0.0:
            normal = -normal
        return TargetSample(
            center=center, normal=normal,
            rotation=rotation_from_normal(normal),
            width=float(face.width), height=float(face.height),
            mode=detection.mode, reprojection_error_px=0.0,
            plane_rms_m=plane_rms(face),
            incidence_deg=incidence_of(center, normal),
            position_source='cloud', face_index=index,
            box_center=box_center, box_size=box_size,
            issues=tuple(detection.issues))

    if not detection.quads or not detection.poses or detection.poses[0] is None:
        return None
    pose = detection.poses[0]
    rotation, _ = cv2.Rodrigues(pose.rvec)
    normal = _unit(rotation[:, 2])
    distance = detection.distances[0] if detection.distances else None
    center, source = correct_center(pose.tvec, distance)
    if float(normal @ center) > 0.0:
        normal = -normal
    side = float(square_size_mm) / 1000.0
    return TargetSample(
        center=center, normal=normal,
        rotation=rotation_from_normal(normal),
        width=side, height=side, mode='single',
        reprojection_error_px=float(pose.error), plane_rms_m=0.0,
        incidence_deg=incidence_of(center, normal),
        position_source=source, face_index=-1,
        box_center=None, box_size=None,
        issues=tuple(detection.issues))


def top_axis(box: planes.Box, up: np.ndarray, max_tilt_deg: float) -> int:
    """箱体三轴中与「上」最同向的那根；没有一根足够竖直时返回 -1。

    要求同向（点积 > 0）：相机在箱子下方时最佳轴是 −up，那是底面，
    不能当成顶面发布。max_tilt_deg 同时挡住箱子翻倒/立起来的情形。
    """
    score = [_unit(axis) @ _unit(up)
             for axis in (box.x_axis, box.y_axis, box.z_axis)]
    index = int(np.argmax(score))
    return index if score[index] >= math.cos(math.radians(max_tilt_deg)) else -1


def pair_plane_rms(detection: Detection) -> float:
    """反算顶面所用两个主面的平面 RMS 均值，作为质量指标。"""
    faces = detection.faces
    if not faces:
        return 0.0
    if len(faces) == 1:
        return plane_rms(faces[0])
    return 0.5 * (plane_rms(faces[0]) + plane_rms(faces[1]))


def _sample_top(detection: Detection, square_size_mm: float,
                up: np.ndarray | None, world_x: np.ndarray | None,
                max_tilt_deg: float) -> TargetSample | None:
    """top：反算箱体顶面；只看到侧面时返回 None（顶面位置无解）。"""
    if up is None:
        return None
    up = _unit(up)
    box = detection.box

    if box is not None and detection.mode in ('dual', 'triple'):
        index = top_axis(box, up, max_tilt_deg)
        if index < 0:
            return None              # 三轴都不竖直：不是平放的箱子，不猜
        normal = _unit((box.x_axis, box.y_axis, box.z_axis)[index])
        center = (np.asarray(box.center, dtype=np.float64).reshape(3)
                  + 0.5 * float(box.size[index]) * normal)
        others = [axis for axis in range(3) if axis != index]
        return TargetSample(
            center=center, normal=normal,
            rotation=(rotation_from_reference(normal, world_x)
                      if world_x is not None else rotation_from_normal(normal)),
            width=float(box.size[others[0]]), height=float(box.size[others[1]]),
            mode=detection.mode, reprojection_error_px=0.0,
            plane_rms_m=pair_plane_rms(detection),
            incidence_deg=incidence_of(center, normal),
            position_source='box_top', face_index=-1,
            box_center=np.asarray(box.center, dtype=np.float64),
            box_size=np.asarray(box.size, dtype=np.float64),
            issues=tuple(detection.issues))

    # 单面：只有法线本身接近「上」才可能是顶面；看到侧面时箱子沿该面法线
    # 伸进背景多远完全未知，顶面中心无解，宁可发失效。
    if not detection.quads or not detection.poses or detection.poses[0] is None:
        return None
    pose = detection.poses[0]
    pnp_rotation, _ = cv2.Rodrigues(pose.rvec)
    normal = _unit(pnp_rotation[:, 2])
    distance = detection.distances[0] if detection.distances else None
    center, source = correct_center(pose.tvec, distance)
    if float(normal @ center) > 0.0:
        normal = -normal
    if float(normal @ up) < math.cos(math.radians(max_tilt_deg)):
        return None
    side = float(square_size_mm) / 1000.0
    return TargetSample(
        center=center, normal=normal,
        rotation=(rotation_from_reference(normal, world_x)
                  if world_x is not None else rotation_from_normal(normal)),
        width=side, height=side, mode='single',
        reprojection_error_px=float(pose.error), plane_rms_m=0.0,
        incidence_deg=incidence_of(center, normal),
        position_source=source, face_index=-1,
        box_center=None, box_size=None,
        issues=tuple(detection.issues))


def same_face(first: TargetSample, second: TargetSample,
              angle_margin_deg: float, center_margin_m: float) -> bool:
    """判定两帧目标是不是同一个物理面，用于跨模式切换的几何一致性检查。"""
    cosine = abs(float(_unit(first.normal) @ _unit(second.normal)))
    angle = float(np.degrees(np.arccos(float(np.clip(cosine, 0.0, 1.0)))))
    if angle > angle_margin_deg:
        return False
    return float(np.linalg.norm(first.center - second.center)) <= center_margin_m


class TargetTracker:
    """目标面锁定与失效门禁。

    - 同一物理面：逐帧跟随更新（含 single↔dual 切换，靠几何一致性确认）。
    - 换成另一面：只有新面入射角连续 N 帧明显更优才切换，否则维持已锁定的 TF。
    - 检测失败：短超时内继续广播上一帧 TF 但把 valid 置 false；
      超过超时就停发 TF 并清空锁定，避免 tf2 缓冲里的旧变换被误用。
    """

    def __init__(self):
        self._locked: TargetSample | None = None
        self._candidate_count = 0
        self._lost_since: float | None = None

    def reset(self) -> None:
        self._locked = None
        self._candidate_count = 0
        self._lost_since = None

    def update(self, sample: TargetSample | None, stamp: float, *,
               switch_frames: int = 5,
               angle_margin_deg: float = 20.0,
               center_margin_m: float = 0.08,
               incidence_margin_deg: float = 5.0,
               lost_timeout: float = 0.2) -> TrackerState:
        if sample is None:
            if self._locked is None:
                return TrackerState(None, False, 0, False)
            if self._lost_since is None:
                self._lost_since = stamp
            if max(0.0, stamp - self._lost_since) <= lost_timeout:
                return TrackerState(self._locked, False, 0, True)
            self.reset()
            return TrackerState(None, False, 0, False)

        self._lost_since = None
        if self._locked is None:
            self._locked = sample
            return TrackerState(sample, True, 0, True)

        if same_face(sample, self._locked, angle_margin_deg, center_margin_m):
            self._locked = sample
            self._candidate_count = 0
            return TrackerState(sample, True, 0, True)

        # sample 已经是当前帧入射角最小的面；锁定面若仍是同一面会在上面被
        # same_face 捕获，所以「连续 N 帧不同面」本身就说明锁定面不再最正对。
        # 这里不能用「候选比锁定时的旧 incidence 更优」当门槛：箱体转动后
        # 锁定面的入射角会变大，旧值却停在很小，会把真正更正对的面永远挡住。
        # margin 只用来挡住明显更掠射的噪声候选面。
        worse = (sample.incidence_deg
                 > self._locked.incidence_deg + incidence_margin_deg)
        self._candidate_count = 0 if worse else self._candidate_count + 1
        if self._candidate_count >= max(1, int(switch_frames)):
            self._locked = sample
            self._candidate_count = 0
            return TrackerState(sample, True, 0, True)
        return TrackerState(self._locked, True, self._candidate_count, True)
