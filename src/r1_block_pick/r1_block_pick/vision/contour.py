"""在 RGB 图像中提取天块可见轮廓，生成最小面积旋转外接矩形与四角点。"""
from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from .geometry import order_corners


@dataclass
class BlockBox:
    quad: np.ndarray        # (4, 2) 有序角点：tl, tr, br, bl
    rect: tuple             # cv2.minAreaRect 原始结果
    area_px: float
    mask: np.ndarray        # 最终使用的像素掩膜
    outline: np.ndarray     # 轮廓点 (M, 2)
    used_components: int

    @property
    def corners_xy(self) -> list[list[int]]:
        return [[int(round(x)), int(round(y))] for x, y in self.quad]


def extract_block_contour(color: np.ndarray, us: np.ndarray, vs: np.ndarray,
                          color_mask: np.ndarray, cfg, *, bridge_seam=False) -> BlockBox | None:
    """以聚类像素为种子，取回同一物块的完整彩色轮廓，再拟合最小外接旋转矩形。"""
    h, w = color_mask.shape
    if us.size == 0:
        return None

    # 在局部 ROI 内处理；聚类种子提供空间归属，避免整帧形态学和邻块串联。
    pad = 8
    x0, x1 = max(0, int(us.min()) - pad), min(w, int(us.max()) + pad + 1)
    y0, y1 = max(0, int(vs.min()) - pad), min(h, int(vs.max()) + pad + 1)
    depth_seed = np.zeros((y1 - y0, x1 - x0), np.uint8)
    depth_seed[vs - y0, us - x0] = 255
    seed = _fill_holes(_close(depth_seed, 7))
    region = color_mask[y0:y1, x0:x1].copy()
    region = _open(_close(region, 5), 3)

    # 红蓝两个色面可分离，但每个保留色面必须被本物块的深度种子支持。
    count, labels, stats, _ = cv2.connectedComponentsWithStats(region, connectivity=8)
    if count <= 1:
        return None
    seed_dilated = cv2.dilate(seed, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    support = seed_dilated > 0
    min_support = max(5, int(us.size * 0.002))
    if count == 2:
        selected = cv2.bitwise_and(region, seed_dilated)
        if stats[1, cv2.CC_STAT_AREA] < 20 or cv2.countNonZero(selected) < min_support:
            return None
    else:
        supported_counts = np.bincount(labels[support], minlength=count)
        keep = (stats[:, cv2.CC_STAT_AREA] >= 20) & (supported_counts >= min_support)
        keep[0] = False
        selected = (keep[labels] & support).astype(np.uint8) * 255
    # 深度种子可补齐颜色边缘的小缺口，但不能单独形成远离彩色区域的外凸飞点。
    if not np.any(selected):
        return None
    union = cv2.bitwise_or(selected, cv2.bitwise_and(seed, cv2.dilate(selected, np.ones((3, 3), np.uint8))))
    used_components = _count_components(union)
    if bridge_seam and used_components > 1:
        # 只用本簇种子支持的窄缝补轮廓，保留宽缺口和无深度连接的分离候选。
        bridged = cv2.bitwise_or(union, cv2.bitwise_and(_close(union, 9), _close(depth_seed, 9)))
        if _count_components(bridged) == 1:
            union, used_components = bridged, 1
    pts = _component_outline_points(union)
    if pts.shape[0] < 4:
        return None

    pts += np.array([x0, y0], dtype=np.float32)
    rect = cv2.minAreaRect(np.ascontiguousarray(pts, dtype=np.float32))
    if rect[1][0] * rect[1][1] < 20:
        return None
    quad = order_corners(cv2.boxPoints(rect))
    full_mask = np.zeros((h, w), np.uint8)
    full_mask[y0:y1, x0:x1] = union
    return BlockBox(quad=quad, rect=rect, area_px=float(rect[1][0] * rect[1][1]),
                  mask=full_mask, outline=pts, used_components=used_components)


def _component_outline_points(mask: np.ndarray) -> np.ndarray:
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return np.empty((0, 2), np.float32)
    valid = [c.reshape(-1, 2) for c in contours if c.shape[0] >= 3]
    if not valid:
        return np.empty((0, 2), np.float32)
    pts = np.concatenate(valid, axis=0)
    return pts.astype(np.float32)


def _keep_major_components(mask: np.ndarray, ratio: float) -> np.ndarray:
    num, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    if num <= 1:
        return mask
    areas = stats[1:, cv2.CC_STAT_AREA]
    threshold = max(1, int(areas.max() * ratio))
    out = np.zeros_like(mask)
    for idx in range(1, num):
        if stats[idx, cv2.CC_STAT_AREA] >= threshold:
            out[labels == idx] = 255
    return out


def _count_components(mask: np.ndarray) -> int:
    num, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    return int(sum(1 for i in range(1, num) if stats[i, cv2.CC_STAT_AREA] > 20))


def _open(mask: np.ndarray, k: int) -> np.ndarray:
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k | 1, k | 1))
    return cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)


def _close(mask: np.ndarray, k: int) -> np.ndarray:
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k | 1, k | 1))
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def _fill_holes(mask: np.ndarray) -> np.ndarray:
    h, w = mask.shape
    flood = cv2.copyMakeBorder(mask, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0)
    cv2.floodFill(flood, None, (0, 0), 255)
    holes = cv2.bitwise_not(flood[1:h + 1, 1:w + 1])
    return cv2.bitwise_or(mask, holes)
