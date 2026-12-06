"""几何工具：反投影、平面基、二维旋转矩形、角点排序。"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Frame:
    """一帧对齐后的 RGB-D 数据。depth 单位为米，0 表示无效。"""

    color: np.ndarray  # (H, W, 3) uint8 BGR
    depth: np.ndarray  # (H, W) float32 米
    K: np.ndarray      # (3, 3) float64 彩色相机内参
    stamp: float = 0.0

    @property
    def size(self) -> tuple[int, int]:
        h, w = self.depth.shape
        return w, h

    def focal(self) -> tuple[float, float]:
        return float(self.K[0, 0]), float(self.K[1, 1])


def deproject(mask: np.ndarray, depth: np.ndarray, K: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """把掩膜内的像素反投影成相机坐标系点云。

    返回 (points Nx3 米, us, vs)，us/vs 为对应像素列/行坐标。
    """
    vs, us = np.nonzero(mask)
    z = depth[vs, us].astype(np.float64)
    x = (us - K[0, 2]) * z / K[0, 0]
    y = (vs - K[1, 2]) * z / K[1, 1]
    return np.stack([x, y, z], axis=1), us, vs


def backproject(points: np.ndarray, K: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """点云投影回像素坐标，返回 (u, v)。"""
    z = np.clip(points[:, 2], 1e-6, None)
    u = points[:, 0] * K[0, 0] / z + K[0, 2]
    v = points[:, 1] * K[1, 1] / z + K[1, 2]
    return u, v


def plane_basis(normal: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """给定平面法向，构造平面内一组正交基 (e1, e2)。"""
    n = normal / (np.linalg.norm(normal) + 1e-12)
    helper = np.array([0.0, 0.0, 1.0]) if abs(n[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
    e1 = np.cross(n, helper)
    e1 /= np.linalg.norm(e1) + 1e-12
    e2 = np.cross(n, e1)
    return e1, e2 / (np.linalg.norm(e2) + 1e-12)


def to_plane_2d(points: np.ndarray, normal: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """把点投影到以质心为原点的平面坐标系，返回 (pts2d Nx2, e1, e2)。"""
    e1, e2 = plane_basis(normal)
    center = points.mean(axis=0)
    rel = points - center
    return np.stack([rel @ e1, rel @ e2], axis=1), e1, e2


@dataclass
class Rect2D:
    """平面内的旋转矩形，单位米。"""

    center: np.ndarray  # (2,)
    axis_u: np.ndarray  # (2,) 单位向量
    axis_v: np.ndarray  # (2,) 单位向量
    size_u: float
    size_v: float
    angle_deg: float

    @property
    def area(self) -> float:
        return float(self.size_u * self.size_v)

    @property
    def corners(self) -> np.ndarray:
        cu, cv_ = self.size_u / 2.0, self.size_v / 2.0
        signs = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], dtype=np.float64)
        offsets = signs[:, :1] * self.axis_u * cu + signs[:, 1:] * self.axis_v * cv_
        return self.center[None, :] + offsets


def fit_rotated_rect(points2d: np.ndarray, clip_percentile: float = 1.0) -> Rect2D:
    """最小面积旋转外接矩形；先按分位数裁剪，抑制边缘飞点造成的虚胖。"""
    pts = np.ascontiguousarray(points2d, dtype=np.float32)
    if pts.shape[0] < 4:
        raise ValueError("点太少，无法拟合矩形")
    rect = cv2.minAreaRect(pts)
    corners = cv2.boxPoints(rect)  # 4x2，顺序与 angle 无关，直接用于构造轴
    axis_u = corners[1] - corners[0]
    axis_v = corners[2] - corners[1]
    axis_u = axis_u / (np.linalg.norm(axis_u) + 1e-12)
    axis_v = axis_v / (np.linalg.norm(axis_v) + 1e-12)

    su = points2d @ axis_u
    sv = points2d @ axis_v
    q = float(np.clip(clip_percentile, 0.0, 5.0))
    u_lo, u_hi = np.percentile(su, [q, 100.0 - q])
    v_lo, v_hi = np.percentile(sv, [q, 100.0 - q])

    size_u = float(u_hi - u_lo)
    size_v = float(v_hi - v_lo)
    center = axis_u * (u_lo + u_hi) / 2.0 + axis_v * (v_lo + v_hi) / 2.0
    angle = float(np.degrees(np.arctan2(axis_u[1], axis_u[0])))
    return Rect2D(center=center, axis_u=axis_u, axis_v=axis_v,
                  size_u=size_u, size_v=size_v, angle_deg=angle)


def rect_fill_ratio(points2d: np.ndarray, rect: Rect2D, bins: int = 12) -> float:
    """估算点云对矩形的覆盖率：把矩形栅格化后统计被占据的格子比例。"""
    rel = points2d - rect.center
    su = rel @ rect.axis_u
    sv = rel @ rect.axis_v
    half_u = max(rect.size_u / 2.0, 1e-6)
    half_v = max(rect.size_v / 2.0, 1e-6)
    iu = np.floor((su + half_u) / (2 * half_u) * bins).astype(np.int64)
    iv = np.floor((sv + half_v) / (2 * half_v) * bins).astype(np.int64)
    ok = (iu >= 0) & (iu < bins) & (iv >= 0) & (iv < bins)
    occupied = np.zeros((bins, bins), dtype=bool)
    occupied[iv[ok], iu[ok]] = True
    return float(np.count_nonzero(occupied)) / float(bins * bins)


def order_corners(corners: np.ndarray) -> np.ndarray:
    """把 4 个点排序为 左上/右上/右下/左下（图像坐标）。"""
    pts = np.asarray(corners, dtype=np.float64).reshape(-1, 2)
    if pts.shape[0] != 4:
        raise ValueError("需要 4 个角点")
    center = pts.mean(axis=0)
    angles = np.arctan2(pts[:, 1] - center[1], pts[:, 0] - center[0])
    ordered = pts[np.argsort(angles)]  # 逆时针(图像坐标下为顺时针视觉)
    start = int(np.argmin(ordered[:, 0] + ordered[:, 1]))
    ordered = np.roll(ordered, -start, axis=0)
    tl, tr, br, bl = ordered
    if tr[0] < tl[0]:  # 保证 tl 在左上
        tl, tr, br, bl = bl, tl, tr, br
    return np.array([tl, tr, br, bl], dtype=np.float64)


def depth_noise_sigma(z: float, a: float, b: float) -> float:
    """RealSense 类结构光的深度噪声经验模型。"""
    return float(a * z * z + b * z)
