"""绿色区域中心检测。

纯图像 + 相机几何模块：绿色 HSV 掩码 -> 连通域 -> 离图像主点最近的区域 ->
该区域可见绿色像素反投影到地面平面 z=0 -> 世界坐标包围盒中心。双目视差深度
只用于一致性校验，不参与中心定位；这样即使绿色区域纹理较弱、SGBM 无效，
也能得到稳定的几何中心；块压住绿心时只用可见绿色像素，多个绿区时不会被
远处的另一个绿区拉偏中心。
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

DEFAULT_GREEN_RANGES = (((55, 105, 90), (85, 255, 180)),)
DEFAULT_MIN_AREA_PX = 500
GROUND_PLANE_Z = 0.0
DEPTH_MAX_ERROR_M = 0.30
DEPTH_MIN_SAMPLES = 5
DEPTH_WINDOW_PX = 6


@dataclass(frozen=True)
class GroundCenter:
    """绿色区域中心的世界坐标结果。"""

    center: np.ndarray          # [x, y, z]（世界系，z=0）
    pixel: tuple[float, float]  # 轮廓质心像素
    area_px: int
    depth_error_m: float | None  # 双目深度一致性误差；无有效视差时为 None


def green_mask(rgb, ranges=None):
    """返回绿色区域的二值掩码（0/255），ranges 为 OpenCV HSV 区间列表。"""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for low, high in ranges or DEFAULT_GREEN_RANGES:
        mask = cv2.bitwise_or(
            mask,
            cv2.inRange(
                hsv,
                np.asarray(low, dtype=np.uint8),
                np.asarray(high, dtype=np.uint8),
            ),
        )
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    return mask


def pixel_to_ground(u, v, rig, plane_z=GROUND_PLANE_Z):
    """把左目像素反投影到世界系水平面 z=plane_z，返回世界坐标或 None。"""
    ray_camera = np.array(
        [(float(u) - rig.cx) / rig.f, -(float(v) - rig.cy) / rig.fy, -1.0],
        dtype=np.float64,
    )
    ray_world = np.asarray(rig.rotation, dtype=np.float64) @ ray_camera
    origin = np.asarray(rig.left_position, dtype=np.float64)
    if abs(float(ray_world[2])) < 1e-9:
        return None
    distance = (float(plane_z) - float(origin[2])) / float(ray_world[2])
    if distance <= 0.0:
        return None
    return origin + distance * ray_world


def _best_component(mask, min_area_px, rig):
    """选离图像主点最近、且面积达标的绿色连通域。

    多个绿色区域同时入镜时，按轮廓质心到主点 (cx, cy) 的像素距离取最近者；
    只返回该连通域的可见像素，避免其它绿区把中心拉偏。
    """
    count, labels, stats, centroids = cv2.connectedComponentsWithStats(
        mask, 8)
    best = None
    for index in range(1, count):
        area = float(stats[index, cv2.CC_STAT_AREA])
        if area < float(min_area_px):
            continue
        u, v = (float(centroids[index][0]), float(centroids[index][1]))
        distance = float(np.hypot(u - rig.cx, v - rig.cy))
        if best is None or distance < best[0]:
            best = (distance, index, area, (u, v))
    if best is None:
        return None, None, 0.0
    _, index, area, centroid = best
    return labels == index, centroid, area


def _mask_top_view_points(mask, rig, stride=3):
    """所有绿色掩码像素反投影后的世界点（降采样，过滤反投影失败）。"""
    ys, xs = np.nonzero(mask[::stride, ::stride])
    ys = ys * stride
    xs = xs * stride
    if len(xs) < 20:
        return None
    points = []
    for u, v in zip(xs.tolist(), ys.tolist()):
        point = pixel_to_ground(u, v, rig)
        if point is not None:
            points.append(point)
    if len(points) < 20:
        return None
    return np.asarray(points, dtype=np.float64)


def _bbox_center(points):
    """取世界点云 1%/99% 分位包围盒中心，避免轮廓边缘噪声影响。"""
    low, high = np.percentile(points[:, :2], [1.0, 99.0], axis=0)
    return np.array(
        [(low[0] + high[0]) / 2.0, (low[1] + high[1]) / 2.0, GROUND_PLANE_Z],
        dtype=np.float64,
    )


def _depth_error(disparity, rig, pixel, center_world, mask=None, window=DEPTH_WINDOW_PX):
    """用绿色掩码内的 SGBM 视差重建 3D 点，与几何反投影中心比较。

    绿色地面纹理弱时 SGBM 会有厘米级系统偏差，因此这里只做粗校验：
    样本不足直接跳过，误差超过 DEPTH_MAX_ERROR_M 才判定该帧不可信。
    """
    if disparity is None:
        return None
    if mask is not None:
        ys, xs = np.nonzero(mask)
        if len(xs) < DEPTH_MIN_SAMPLES:
            return None
        values = disparity[ys, xs]
        valid = values > 0.5
        if int(valid.sum()) < DEPTH_MIN_SAMPLES:
            return None
        points = rig.depth_to_world(disparity, ys[valid], xs[valid])
        median = np.median(points, axis=0)
        return float(np.linalg.norm(median - center_world))
    height, width = disparity.shape[:2]
    u = int(round(float(pixel[0])))
    v = int(round(float(pixel[1])))
    if not (0 <= u < width and 0 <= v < height):
        return None
    x0, x1 = max(0, u - window), min(width, u + window + 1)
    y0, y1 = max(0, v - window), min(height, v + window + 1)
    ys, xs = np.mgrid[y0:y1, x0:x1]
    values = disparity[ys, xs]
    valid = values > 0.5
    if int(valid.sum()) < DEPTH_MIN_SAMPLES:
        return None
    points = rig.depth_to_world(disparity, ys[valid], xs[valid])
    median = np.median(points, axis=0)
    return float(np.linalg.norm(median - center_world))


def detect_ground_center(left_rgb, rig, disparity=None, params=None):
    """检测绿色区域中心。

    Args:
        left_rgb: 左目 RGB 图像（HxWx3，uint8）。
        rig: 具备 cx/cy/f/fy/rotation/left_position/depth_to_world 的相机模型。
        disparity: 可选 SGBM 视差图，仅用于深度一致性校验。
        params: 可选参数 dict，支持 green_ranges 与 min_area_px。

    Returns:
        GroundCenter 或 None（无绿色区域、面积过小、几何异常或深度校验失败）。
    """
    params = params or {}
    mask = green_mask(left_rgb, params.get("green_ranges"))
    min_area_px = params.get("min_area_px", DEFAULT_MIN_AREA_PX)
    component, centroid, area = _best_component(mask, min_area_px, rig)
    if component is None:
        return None
    points = _mask_top_view_points(component, rig)
    if points is not None:
        center = _bbox_center(points)
    else:
        center = pixel_to_ground(centroid[0], centroid[1], rig)
        if center is None:
            return None
    depth_error = _depth_error(disparity, rig, centroid, center, component)
    if depth_error is not None and depth_error > DEPTH_MAX_ERROR_M:
        return None
    return GroundCenter(
        center=np.asarray(center, dtype=np.float64),
        pixel=(float(centroid[0]), float(centroid[1])),
        area_px=int(area),
        depth_error_m=depth_error,
    )