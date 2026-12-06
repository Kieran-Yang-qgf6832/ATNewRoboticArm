"""彩色/深度对应、候选物块分割、候选点云生成与去噪。"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from .geometry import Frame, deproject

COLOR_CLASSES = ("red", "blue")


@dataclass
class ColorMasks:
    red: np.ndarray
    blue: np.ndarray

    @property
    def candidate(self) -> np.ndarray:
        return self.red | self.blue


@dataclass
class CandidateCloud:
    points: np.ndarray        # (N, 3) 相机坐标系，米
    us: np.ndarray            # (N,) 像素列
    vs: np.ndarray            # (N,) 像素行
    cls: np.ndarray           # (N,) 0=red 1=blue
    valid_mask: np.ndarray    # (H, W) 通过的像素掩膜
    dropped: dict             # 各级剔除统计，便于调试

    def __len__(self) -> int:
        return int(self.points.shape[0])


def build_color_masks(bgr: np.ndarray, cfg) -> ColorMasks:
    """HSV 阈值分割出红/蓝两类（Earth/Sky Block 的原色）。"""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    kernel = _kernel(int(cfg.morph_kernel_px))

    def _one(ranges) -> np.ndarray:
        acc = None
        for spec in ranges:
            lo = np.array([spec["h"][0], spec["s"][0], spec["v"][0]], dtype=np.uint8)
            hi = np.array([spec["h"][1], spec["s"][1], spec["v"][1]], dtype=np.uint8)
            m = cv2.inRange(hsv, lo, hi)
            acc = m if acc is None else cv2.bitwise_or(acc, m)
        return np.zeros(bgr.shape[:2], np.uint8) if acc is None else acc

    red = _one(cfg.red)
    blue = _one(cfg.blue)
    red = _clean_mask(red, kernel, int(cfg.open_iters), int(cfg.close_iters), int(cfg.min_area_px))
    blue = _clean_mask(blue, kernel, int(cfg.open_iters), int(cfg.close_iters), int(cfg.min_area_px))
    # 两色互斥：重叠像素归给饱和度更高的一方
    both = (red > 0) & (blue > 0)
    if np.any(both):
        hue = hsv[..., 0]
        red_votes = (hue < 12) | (hue > 168)
        red[both & ~red_votes] = 0
        blue[both & red_votes] = 0
    return ColorMasks(red=red, blue=blue)


def _kernel(size: int) -> np.ndarray:
    size = max(1, size | 1)
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))


def _clean_mask(mask: np.ndarray, kernel: np.ndarray, open_iters: int,
                close_iters: int, min_area: int) -> np.ndarray:
    if open_iters > 0:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=open_iters)
    if close_iters > 0:
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=close_iters)
    if min_area > 0:
        mask = _drop_small_components(mask, min_area)
    return mask


def _drop_small_components(mask: np.ndarray, min_area: int) -> np.ndarray:
    num, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    out = np.zeros_like(mask)
    for idx in range(1, num):
        if stats[idx, cv2.CC_STAT_AREA] >= min_area:
            out[labels == idx] = 255
    return out


def fly_pixel_mask(depth: np.ndarray, threshold_m: float) -> np.ndarray:
    """深度阶跃处的前景-背景混合像素(飞点)。"""
    d = depth.astype(np.float32)
    d[d <= 0] = np.nan
    # 左边界和上边界缺少一项差分。其余位置保留原来补 NaN 差分的 float64 精度。
    gx = np.subtract(d[1:, 1:], d[1:, :-1], dtype=np.float64)
    gy = np.subtract(d[1:, 1:], d[:-1, 1:], dtype=np.float64)
    np.abs(gx, out=gx)
    np.abs(gy, out=gy)
    np.maximum(gx, gy, out=gx)
    jump = np.full(d.shape, threshold_m < 0, dtype=np.uint8)
    # 原先将无效差分记作零，正的深度阈值下只比较有效差分。
    gx[~np.isfinite(gx)] = 0
    jump[1:, 1:] = gx > threshold_m
    jump = cv2.dilate(jump, np.ones((3, 3), np.uint8), iterations=1)
    return jump.astype(bool)


def statistical_outlier_mask(points: np.ndarray, knn: int, std_ratio: float) -> np.ndarray:
    """统计离群点剔除，返回保留掩膜。"""
    if points.shape[0] <= knn + 4:
        return np.ones(points.shape[0], dtype=bool)
    try:
        import open3d as o3d

        pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
        _, ind = pcd.remove_statistical_outlier(nb_neighbors=int(knn), std_ratio=float(std_ratio))
        keep = np.zeros(points.shape[0], dtype=bool)
        keep[np.asarray(ind, dtype=np.int64)] = True
        return keep
    except Exception:  # 极简环境兜底：半径邻域计数
        from scipy.spatial import cKDTree  # type: ignore

        tree = cKDTree(points)
        dists, _ = tree.query(points, k=min(knn + 1, points.shape[0]))
        mean_d = dists[:, 1:].mean(axis=1)
        limit = mean_d.mean() + std_ratio * mean_d.std()
        return mean_d <= limit


def build_candidate_cloud(frame: Frame, masks: ColorMasks, cfg) -> CandidateCloud:
    """候选物块像素 → 点云，逐级剔除无效深度/飞点/背景/离群点。"""
    depth = frame.depth
    pc = cfg.pointcloud
    dmin, dmax = float(cfg.camera.depth_min_m), float(cfg.camera.depth_max_m)

    raw = masks.candidate > 0
    valid_depth = (depth > dmin) & (depth < dmax)
    keep = raw & valid_depth
    fly_count = 0
    if np.any(keep):
        x, y, w, h = cv2.boundingRect(keep.view(np.uint8))
        # 差分与膨胀各需一像素邻域，保留两像素再局部计算。
        rows = slice(max(0, y - 2), y + h + 2)
        cols = slice(max(0, x - 2), x + w + 2)
        candidate = keep[rows, cols]
        fly = fly_pixel_mask(depth[rows, cols], float(pc.fly_edge_m))
        fly_count = int(np.count_nonzero(candidate & fly))
        candidate &= ~fly
    dropped = {
        "color_px": int(raw.sum()),
        "invalid_depth_px": int((raw & ~valid_depth).sum()),
        "fly_px": fly_count,
        "background_px": 0,
        "outlier_pts": 0,
    }

    if bool(pc.use_background_depth):
        bg_path = Path(pc.background_depth_path)
        if bg_path.exists():
            bg = np.load(bg_path).astype(np.float32)
            if bg.shape == depth.shape:
                delta = depth - bg
                # 前景应明显比背景近；背景噪声容限内视作背景
                is_bg = (delta > -float(pc.background_tol_m))
                dropped["background_px"] = int((keep & is_bg).sum())
                keep &= ~is_bg

    points, us, vs = deproject(keep, depth, frame.K)
    if points.shape[0] == 0:
        return CandidateCloud(points, us, vs, np.zeros(0, np.int8), keep, dropped)

    keep_mask = statistical_outlier_mask(points, int(pc.sor_knn), float(pc.sor_std_ratio))
    dropped["outlier_pts"] = int((~keep_mask).sum())
    points, us, vs = points[keep_mask], us[keep_mask], vs[keep_mask]

    cls = np.where(masks.blue[vs, us] > 0, 1, 0).astype(np.int8)

    valid_mask = np.zeros(depth.shape, np.uint8)
    valid_mask[vs, us] = 255
    return CandidateCloud(points, us, vs, cls, valid_mask, dropped)


def color_composition(cls: np.ndarray) -> dict[str, float]:
    """统计一小撮点的红/蓝占比。"""
    total = max(int(cls.size), 1)
    red = float(np.count_nonzero(cls == 0)) / total
    blue = float(np.count_nonzero(cls == 1)) / total
    return {"red": red, "blue": blue}
