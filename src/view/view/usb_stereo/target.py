"""把 usb_view 的块检测映射成 TargetFace 所需的面心与姿态。

纯 numpy 模块：det 是 usb_view.vision.detection.Detection，position/四元数都在
交接区世界系（z 向上）。TargetFace 要求 position 为面心、pose 的 +Z 指向箱内，
normal 为朝相机的面外法线。天空块发布顶面，大地块发布最正对相机的可见面。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from usb_view.geometry import quat_wxyz_to_matrix

WORLD_UP = np.array([0.0, 0.0, 1.0])


@dataclass(frozen=True)
class FacePose:
    """世界系下的一个面：面心、朝外法线、面坐标系与面内尺寸。"""

    category: str
    center: np.ndarray
    normal: np.ndarray
    rotation: np.ndarray      # 列向量 x,y,z；z = -normal 指向箱内
    face_size: np.ndarray
    visible_pixels: int
    position_source: int      # 由调用方填 TargetFace.POS_* 的数值


def _basis(normal: np.ndarray) -> np.ndarray:
    """由朝外法线构造右手面坐标系，z 轴指向箱内。"""
    z = -np.asarray(normal, dtype=np.float64)
    z /= np.linalg.norm(z)
    reference = WORLD_UP.copy()
    if abs(float(reference @ z)) > 0.95:
        reference = np.array([1.0, 0.0, 0.0])
    x = reference - z * float(reference @ z)
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.column_stack([x, y, z])


def select_detection(detections, target_kind: str):
    """按类别优先级选一个目标，同类里取可见像素最多的。"""
    if not detections:
        return None
    kind = str(target_kind).strip().lower()
    if kind not in ('big', 'sky'):
        raise ValueError('target_kind 只支持 big / sky（收到 %r）' % target_kind)
    pool = [item for item in detections if item.category == kind] or list(detections)
    return max(pool, key=lambda item: int(np.asarray(item.mask).sum()))


def top_face(det, position_source: int) -> FacePose:
    """天空块：顶面面心 = 块心 + 半边长·世界上方向，法线朝上。"""
    size = np.asarray(det.size, dtype=np.float64)
    normal = WORLD_UP.copy()
    center = np.asarray(det.position, dtype=np.float64) + 0.5 * size[2] * normal
    return FacePose(
        category=str(det.category), center=center, normal=normal,
        rotation=_basis(normal), face_size=size[:2],
        visible_pixels=int(np.asarray(det.mask).sum()),
        position_source=position_source)


def frontal_face(det, camera_pos_world, position_source: int) -> FacePose:
    """大地块：在六个面里选最正对相机的可见面，法线朝相机。"""
    size = np.asarray(det.size, dtype=np.float64)
    center = np.asarray(det.position, dtype=np.float64)
    camera = np.asarray(camera_pos_world, dtype=np.float64).reshape(3)
    rotation = quat_wxyz_to_matrix(det.quaternion)
    best = None
    for axis in range(3):
        direction = rotation[:, axis]
        for sign in (-1.0, 1.0):
            normal = direction * sign
            face_center = center + 0.5 * size[axis] * normal
            visibility = float(normal @ (camera - face_center))
            if best is None or visibility > best[0]:
                best = (visibility, normal, face_center, axis)
    _, normal, face_center, axis = best
    face_size = np.delete(size, axis)
    return FacePose(
        category=str(det.category), center=face_center, normal=normal,
        rotation=_basis(normal), face_size=face_size,
        visible_pixels=int(np.asarray(det.mask).sum()),
        position_source=position_source)


def face_from_detection(det, camera_pos_world, sky_position_source: int,
                        big_position_source: int) -> FacePose:
    """按类别选择面语义；pose 的 +Z 一律指向箱内。"""
    if str(det.category) == 'sky':
        return top_face(det, sky_position_source)
    return frontal_face(det, camera_pos_world, big_position_source)
