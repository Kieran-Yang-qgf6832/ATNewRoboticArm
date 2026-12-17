"""把 usb_view 的块检测映射成 TargetFace 所需的面心与姿态。

纯 numpy 模块：det 是 usb_view.vision.detection.Detection，position/四元数都在
交接区世界系（z 向上）。TargetFace 要求 position 为面心、pose 的 +Z 指向箱内，
normal 为朝外的面外法线。天空块发布顶面；大地块按层选面：最底层（含单层）
发布顶面，其余层发布最朝向机械臂基座的侧面。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from usb_view.geometry import quat_wxyz_to_matrix
from usb_view.ordering import (  # noqa: F401  重新导出，保持既有调用路径
    order_by_priority,
    select_by_order,
)

WORLD_UP = np.array([0.0, 0.0, 1.0])
BIG_FACE_MODES = ('layered', 'frontal')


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


def layer_index(det) -> int:
    """块所在层号；0 为最底层（单层块也是 0）。按块自身高度归一化。"""
    position = np.asarray(det.position, dtype=np.float64).reshape(3)
    size_z = float(np.asarray(det.size, dtype=np.float64).reshape(3)[2])
    if size_z <= 0.0:
        return 0
    return int(round((float(position[2]) - 0.5 * size_z) / size_z))


def top_face(det, position_source: int) -> FacePose:
    """天空块或大地块最底层：顶面面心 = 块心 + 半高·世界上方向，法线朝上。"""
    size = np.asarray(det.size, dtype=np.float64)
    normal = WORLD_UP.copy()
    center = np.asarray(det.position, dtype=np.float64) + 0.5 * size[2] * normal
    return FacePose(
        category=str(det.category), center=center, normal=normal,
        rotation=_basis(normal), face_size=size[:2],
        visible_pixels=int(np.asarray(det.mask).sum()),
        position_source=position_source)


def big_top_face(det, position_source: int) -> FacePose:
    """大地块顶面：不论层数，始终发布顶面面心与顶面姿态（法线 +Z）。"""
    return top_face(det, position_source)


def frontal_face(det, camera_pos_world, position_source: int) -> FacePose:
    """大地块 frontal 模式：在六个面里选最正对相机的可见面，法线朝相机。"""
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


def base_side_face(det, base_pos_world, position_source: int) -> FacePose:
    """大地块上层/中层：四个水平侧面中选外法线最朝向机械臂基座的一面。

    以面心到基座原点的方向为准，取外法线与该方向夹角最小的侧面；即使该面
    背对相机，也按检测到的块位姿推算发布。
    """
    size = np.asarray(det.size, dtype=np.float64)
    center = np.asarray(det.position, dtype=np.float64)
    base = np.asarray(base_pos_world, dtype=np.float64).reshape(3)
    rotation = quat_wxyz_to_matrix(det.quaternion)
    best = None
    for axis in (0, 1):
        direction = rotation[:, axis]
        for sign in (-1.0, 1.0):
            normal = direction * sign
            face_center = center + 0.5 * size[axis] * normal
            toward_base = base - face_center
            distance = float(np.linalg.norm(toward_base))
            score = float(normal @ toward_base) / max(distance, 1e-9)
            if best is None or score > best[0]:
                best = (score, normal, face_center, axis)
    _, normal, face_center, axis = best
    face_size = np.delete(size, axis)
    return FacePose(
        category=str(det.category), center=face_center, normal=normal,
        rotation=_basis(normal), face_size=face_size,
        visible_pixels=int(np.asarray(det.mask).sum()),
        position_source=position_source)


def face_from_detection(det, camera_pos_world, base_pos_world,
                        top_position_source: int, side_position_source: int,
                        big_face_mode: str = 'layered') -> FacePose:
    """按类别与层选择面语义；pose 的 +Z 一律指向箱内。"""
    if str(det.category) == 'sky':
        return top_face(det, top_position_source)
    mode = str(big_face_mode).strip().lower()
    if mode == 'frontal':
        return frontal_face(det, camera_pos_world, side_position_source)
    if mode != 'layered':
        raise ValueError('big_face_mode 只支持 %s（收到 %r）'
                         % (', '.join(BIG_FACE_MODES), big_face_mode))
    if layer_index(det) <= 0:
        return top_face(det, top_position_source)
    return base_side_face(det, base_pos_world, side_position_source)
