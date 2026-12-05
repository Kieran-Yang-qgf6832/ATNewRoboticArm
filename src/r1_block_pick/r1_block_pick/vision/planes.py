"""相邻物块分离（欧式聚类）、可见侧面 RANSAC 拟合、面内边长测量与边界检查。"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .geometry import (Rect2D, depth_noise_sigma, fit_rotated_rect,
                       rect_fill_ratio)


# ---------------------------------------------------------------- 聚类

def cluster_points(points: np.ndarray, eps_m: float, min_points: int,
                   max_clusters: int = 8, voxel_m: float = 0.0) -> list[np.ndarray]:
    """DBSCAN 欧式聚类，返回按点数降序排列的点索引数组。

    点数较多时先做体素抽稀再聚类，标签再映射回原始点，全分辨率点云留作测量。
    """
    if points.shape[0] == 0:
        return []

    if voxel_m > 0 and points.shape[0] > 20000:
        keys = _voxel_keys(points, float(voxel_m))
        _, rep_idx, inverse = np.unique(keys, return_index=True, return_inverse=True)
        # 抽稀后点密度下降，核心点阈值同步放宽；最终的 min_points 校验仍用全分辨率点数
        rep_min = max(8, int(min_points * 0.1))
        labels_rep = _dbscan(points[rep_idx], eps_m, rep_min)
        labels = labels_rep.reshape(-1)[inverse]
    else:
        labels = _dbscan(points, eps_m, min_points)

    clusters: list[np.ndarray] = []
    for label in np.unique(labels):
        if label < 0:
            continue
        idx = np.nonzero(labels == label)[0]
        if idx.size >= min_points:
            clusters.append(idx)
    clusters.sort(key=lambda a: a.size, reverse=True)
    return clusters[:max_clusters]


def _voxel_keys(points: np.ndarray, voxel: float) -> np.ndarray:
    """把点映射到体素线性索引，用于快速去重（每轴 20bit，覆盖 ±500km/6mm）。"""
    idx = np.floor(points / voxel).astype(np.int64) + (1 << 19)
    np.clip(idx, 0, (1 << 20) - 1, out=idx)
    return (idx[:, 0] << 40) | (idx[:, 1] << 20) | idx[:, 2]


def _dbscan(points: np.ndarray, eps_m: float, min_points: int) -> np.ndarray:
    try:
        import open3d as o3d

        pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points.astype(np.float64)))
        return np.asarray(pcd.cluster_dbscan(eps=float(eps_m),
                                             min_points=int(min_points),
                                             print_progress=False))
    except Exception:  # 兜底：scipy 层次聚类
        from scipy.cluster.hierarchy import fcluster, linkage  # type: ignore

        if points.shape[0] < min_points:
            return np.full(points.shape[0], -1)
        link = linkage(points, method="single")
        return fcluster(link, t=float(eps_m), criterion="distance") - 1


# ---------------------------------------------------------------- 可见面

@dataclass
class PlaneFace:
    """一个可见平面及其在平面内的实测尺寸。"""

    normal: np.ndarray        # 指向相机的单位法向
    offset: float             # n·p = offset
    centroid: np.ndarray
    indices: np.ndarray       # 全局点索引
    points: np.ndarray        # 该面点云
    rect: Rect2D
    size_u: float
    size_v: float
    edge_est: float
    edge_std: float
    fill_ratio: float
    wh_ratio: float
    residual_rms: float
    corner_3d: np.ndarray     # 4x3 矩形四角(相机系)
    center_3d: np.ndarray     # 矩形中心(相机系)
    axis_u_3d: np.ndarray     # 矩形主轴方向(相机系, 单位向量)
    axis_v_3d: np.ndarray

    @property
    def area(self) -> float:
        return float(self.size_u * self.size_v)

    @property
    def is_square_like(self) -> bool:
        return self.wh_ratio >= 0.7


def _fit_plane_ransac(points: np.ndarray, cfg) -> tuple[np.ndarray, np.ndarray] | None:
    """确定性 RANSAC 平面拟合，返回 (plane [a,b,c,d], inlier_idx)。

    - 采样用固定种子，保证同一帧结果可复现（open3d 自带的 segment_plane 采样不可控，
      会让同一帧在堆叠场景里时而正确时而错层）；
    - 模型估计只在抽样子集上做，内点仍按全量点判定；
    - 抽样池与迭代次数决定耗时，用 float32 再省一半带宽；最后拿全部内点做一次
      最小二乘精化，把抽样规模缩小带来的模型噪声补回来。
    """
    n_pts = points.shape[0]
    if n_pts < 4:
        return None

    threshold = float(cfg.ransac_distance_m)
    seed = int(getattr(cfg, "ransac_seed", 0))
    cap = int(getattr(cfg, "ransac_sample_cap", 2500))
    iters = int(cfg.ransac_iterations)

    rng = np.random.default_rng(seed)
    # 有放回采样即可：只用来估模型，重复点不会影响内点比例
    sample = (points if n_pts <= cap else points[rng.integers(0, n_pts, cap)]).astype(np.float32)

    tri = rng.integers(0, sample.shape[0], size=(iters, 3))
    p0, p1, p2 = sample[tri[:, 0]], sample[tri[:, 1]], sample[tri[:, 2]]

    normals = np.cross(p1 - p0, p2 - p0)
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 1e-9
    if not np.any(valid):
        return None
    normals = normals[valid] / lengths[valid][:, None]
    offsets = -np.einsum("ij,ij->i", normals, p0[valid])

    dist = np.abs(sample @ normals.T + offsets[None, :])
    counts = (dist < threshold).sum(axis=0)
    best = int(np.argmax(counts))
    normal = normals[best].astype(np.float64)
    offset = float(offsets[best])

    dist_all = np.abs(points @ normal + offset)
    inliers = np.nonzero(dist_all < threshold)[0]
    if inliers.size < 4:
        return None

    if bool(getattr(cfg, "ransac_refine", True)) and inliers.size >= 12:
        refined = _refine_plane(points[inliers])
        if refined is not None:
            normal, offset = refined
            dist_all = np.abs(points @ normal + offset)
            inliers = np.nonzero(dist_all < threshold)[0]
            if inliers.size < 4:
                return None

    return np.array([*normal, offset], dtype=np.float64), inliers.astype(np.int64)


def _refine_plane(points: np.ndarray) -> tuple[np.ndarray, float] | None:
    """内点总体最小二乘精化，返回 (单位法向, d)，满足 n·x + d = 0。

    3x3 协方差的最小特征向量即法向，比对 (N,3) 做 SVD 快一个量级。
    """
    center = points.mean(axis=0)
    rel = points - center
    cov = rel.T @ rel / max(points.shape[0], 1)
    try:
        _, vecs = np.linalg.eigh(cov)
    except np.linalg.LinAlgError:
        return None
    normal = vecs[:, 0]
    norm = float(np.linalg.norm(normal))
    if norm < 1e-9:
        return None
    normal = normal / norm
    return normal, -float(normal @ center)


def fit_visible_faces(points: np.ndarray, K: np.ndarray, plane_cfg,
                      measure_cfg=None) -> list[PlaneFace]:
    """迭代 RANSAC，逐个提取朝向相机的可见平面并测量面内尺寸。"""
    cfg = plane_cfg
    mcfg = measure_cfg if measure_cfg is not None else plane_cfg
    total = points.shape[0]
    if total < 16:
        return []

    faces: list[PlaneFace] = []
    remaining = np.arange(total)
    # 比例阈值对"叠放时只露出小顶面"的物块过于苛刻，补一个绝对点数下限
    abs_min = int(getattr(cfg, "min_points_abs", 350))
    ratio = float(cfg.min_inlier_ratio)

    for _ in range(int(cfg.max_faces)):
        if remaining.size < abs_min:
            break
        # 阈值随剩余点数走：越往后剩的越少，避免小顶面永远达不到全量比例
        min_inliers = max(abs_min, int(ratio * remaining.size))
        sub = points[remaining]
        fitted = _fit_plane_ransac(sub, cfg)
        if fitted is None:
            break
        model, inlier_local = fitted
        if inlier_local.size < min_inliers:
            break

        normal = model[:3] / (np.linalg.norm(model[:3]) + 1e-12)
        offset = -float(model[3])
        inlier_idx = remaining[inlier_local]
        face_pts = points[inlier_idx]
        centroid = face_pts.mean(axis=0)

        # 法向统一为"指向相机"
        if float(normal @ centroid) > 0:
            normal, offset = -normal, -offset

        view = -centroid / (np.linalg.norm(centroid) + 1e-12)
        if abs(float(normal @ view)) < float(cfg.visibility_dot):
            remaining = np.setdiff1d(remaining, inlier_idx, assume_unique=False)
            continue

        face = _measure_face(face_pts, inlier_idx, normal, offset, centroid, K, mcfg)
        if face is not None and not _is_coplanar_with(face, faces, cfg):
            faces.append(face)

        remaining = np.setdiff1d(remaining, inlier_idx, assume_unique=False)

    faces.sort(key=lambda f: f.indices.size, reverse=True)
    return faces


def _is_coplanar_with(face: PlaneFace, faces: list[PlaneFace], cfg) -> bool:
    """判断新面是否与已收面属于同一物理面。

    深度噪声会把一个大顶面反复切成多层薄片(RANSAC 的 7mm 阈值只覆盖一部分点)，
    这些碎片重复计入加权会把 σ 抬高，还会让边界检查误判"面不完整"。
    叠放的两层顶面沿法向相差一个立方体边长，远大于这里的阈值，不会被误合并。
    """
    dot_min = float(getattr(cfg, "coplanar_normal_dot", 0.92))
    gap_max = float(getattr(cfg, "coplanar_offset_m", 0.025))
    for prev in faces:
        if abs(float(face.normal @ prev.normal)) < dot_min:
            continue
        if abs(float((face.centroid - prev.centroid) @ prev.normal)) < gap_max:
            return True
    return False


def _measure_face(face_pts: np.ndarray, indices: np.ndarray, normal: np.ndarray,
                  offset: float, centroid: np.ndarray, K: np.ndarray, cfg) -> PlaneFace | None:
    from .geometry import plane_basis

    e1, e2 = plane_basis(normal)
    rel = face_pts - centroid
    pts2d = np.stack([rel @ e1, rel @ e2], axis=1)

    try:
        rect = fit_rotated_rect(pts2d, float(cfg.edge_percentile))
    except ValueError:
        return None

    # 掩膜/飞点剔除会让物块边缘系统性内缩，按像素当量做标定补偿
    z = float(centroid[2])
    bias_m = float(getattr(cfg, "edge_bias_px", 0.0)) * z / float(K[0, 0])
    if bias_m > 0:
        rect.size_u += 2.0 * bias_m
        rect.size_v += 2.0 * bias_m

    size_u, size_v = rect.size_u, rect.size_v
    if size_u * size_v < float(cfg.min_face_area_m2):
        return None

    wh_ratio = float(min(size_u, size_v) / (max(size_u, size_v) + 1e-9))
    fill = rect_fill_ratio(pts2d, rect)

    # 正方形可见面：两边取均值最稳；否则怀疑遮挡/截断，取长边作为边长下界的上估
    if wh_ratio >= float(cfg.min_wh_ratio):
        edge_est = 0.5 * (size_u + size_v)
    else:
        edge_est = float(max(size_u, size_v))

    residual = float(np.sqrt(np.mean((rel @ normal) ** 2)))

    sigma_z = depth_noise_sigma(z, float(cfg.depth_noise_a), float(cfg.depth_noise_b))
    sigma_px = float(cfg.pixel_edge_sigma_px) * z / float(K[0, 0])
    sigma_edge = np.sqrt(2.0 * (sigma_z ** 2 + sigma_px ** 2))
    edge_std = float(np.sqrt(sigma_edge ** 2 + residual ** 2 + 0.002 ** 2))

    # 矩形角点/中心还原到相机系
    corners2d = rect.corners
    corners3d = (centroid[None, :]
                 + corners2d[:, :1] * e1[None, :]
                 + corners2d[:, 1:] * e2[None, :])

    # 角点被外推到相机附近/后方(斜穿到镜头脚下的平面)时，针孔投影 u=x*fx/z 会发散，
    # 画出来就是横穿画面的放射线。这类"面"通常是脏点云(混入地面/背景)拟合出的斜面，
    # 丢弃它，避免污染边长融合与可视化。
    if float(corners3d[:, 2].min()) < 0.05:
        return None

    center_3d = centroid + rect.center[0] * e1 + rect.center[1] * e2
    axis_u_3d = rect.axis_u[0] * e1 + rect.axis_u[1] * e2
    axis_v_3d = rect.axis_v[0] * e1 + rect.axis_v[1] * e2

    return PlaneFace(normal=normal, offset=offset, centroid=centroid,
                     indices=indices, points=face_pts, rect=rect,
                     size_u=float(size_u), size_v=float(size_v),
                     edge_est=float(edge_est), edge_std=edge_std,
                     fill_ratio=float(fill), wh_ratio=wh_ratio,
                     residual_rms=residual, corner_3d=corners3d,
                     center_3d=center_3d, axis_u_3d=axis_u_3d, axis_v_3d=axis_v_3d)


# ---------------------------------------------------------------- 堆叠拆分

def find_stacked_split(faces: list[PlaneFace], normal_dot: float,
                       gap_m: float) -> tuple[PlaneFace, PlaneFace, float] | None:
    """找出"法向平行但沿法向分离"的两个可见面，即上下叠放的两层顶面。

    并排摆放的两个物块顶面等高(间距≈0)不会触发；立方体顶面与侧面法向垂直也不会触发。
    返回 (上层顶面, 下层顶面, 层间高度差)。
    """
    best: tuple[PlaneFace, PlaneFace, float] | None = None
    for i in range(len(faces)):
        for j in range(i + 1, len(faces)):
            f1, f2 = faces[i], faces[j]
            if abs(float(f1.normal @ f2.normal)) < normal_dot:
                continue
            n = f1.normal if f1.indices.size >= f2.indices.size else f2.normal
            d = float((f2.center_3d - f1.center_3d) @ n)
            if abs(d) < gap_m:
                continue
            # d>0 表示 f2 沿 n(朝上) 方向更高，即 f2 是上层顶面
            upper, lower, gap = (f2, f1, d) if d > 0 else (f1, f2, -d)
            if best is None or gap > best[2]:
                best = (upper, lower, gap)
    return best


def split_by_height(points: np.ndarray, up: np.ndarray, h_cut: float) -> tuple[np.ndarray, np.ndarray]:
    """沿 up 方向以 h_cut 切分点云，返回 (上层掩膜, 下层掩膜)。"""
    h = points @ up
    upper = h > h_cut
    return upper, ~upper


# ---------------------------------------------------------------- 边界检查

@dataclass
class BoundaryReport:
    truncated: bool = False
    edge_gap_px: int = 0
    occluded: bool = False
    occlusion_ratio: float = 0.0
    face_complete: bool = True
    faces_visible: int = 0
    complete: bool = False
    reasons: list[str] = field(default_factory=list)


def check_boundary(us: np.ndarray, vs: np.ndarray, depth: np.ndarray,
                   K: np.ndarray, faces: list[PlaneFace], cfg_boundary, cfg_measure) -> BoundaryReport:
    """区分"真实物块边缘"与"遮挡 / 画面截断"。"""
    report = BoundaryReport(faces_visible=len(faces))
    h, w = depth.shape
    margin = int(cfg_boundary.image_margin_px)

    if us.size == 0:
        report.reasons.append("无有效像素")
        return report

    gap = int(min(us.min(), vs.min(), (w - 1) - us.max(), (h - 1) - vs.max()))
    report.edge_gap_px = gap
    if gap <= margin:
        report.truncated = True
        report.reasons.append(f"画面截断(距边界 {gap}px)")

    occ_ratio = _interior_depth_jump_ratio(us, vs, depth, float(cfg_boundary.depth_jump_m))
    report.occlusion_ratio = occ_ratio
    if occ_ratio > float(cfg_boundary.occlusion_ratio_tol):
        report.occluded = True
        report.reasons.append(f"轮廓内深度突变 {occ_ratio:.1%}(疑似遮挡)")

    if faces:
        # 深度噪声残留的碎片面点数极少，不该否决整块；只看占主体的那些面
        main_ratio = float(getattr(cfg_measure, "boundary_main_ratio", 0.25))
        max_pts = max(f.indices.size for f in faces)
        main = [f for f in faces if f.indices.size >= main_ratio * max_pts]
        ok = all(f.fill_ratio >= float(cfg_measure.min_fill_ratio)
                 and f.wh_ratio >= float(cfg_measure.min_wh_ratio) for f in main)
        report.face_complete = ok
        if not ok:
            worst = min(main, key=lambda f: f.fill_ratio)
            report.reasons.append(
                f"可见面不完整(fill={worst.fill_ratio:.2f}, wh={worst.wh_ratio:.2f})")
    else:
        report.face_complete = False
        report.reasons.append("未拟合出可见平面")

    report.complete = (not report.truncated) and (not report.occluded) and report.face_complete
    return report


def _interior_depth_jump_ratio(us: np.ndarray, vs: np.ndarray, depth: np.ndarray,
                               threshold: float) -> float:
    """检测轮廓内部（非外边缘）是否存在深度断裂。"""
    h, w = depth.shape
    # 每个聚类只检查自己的局部深度；整帧差分在多物块场景中重复消耗带宽。
    pad = 6
    x0, x1 = max(0, int(us.min()) - pad), min(w, int(us.max()) + pad + 1)
    y0, y1 = max(0, int(vs.min()) - pad), min(h, int(vs.max()) + pad + 1)
    mask = np.zeros((y1 - y0, x1 - x0), np.uint8)
    mask[vs - y0, us - x0] = 255
    mask = morphology_close(mask, 7)
    inner = morphology_erode(mask, 5)
    if not np.any(inner):
        return 0.0

    d = depth[y0:y1, x0:x1].astype(np.float32).copy()
    d[d <= 0] = np.nan
    gx = np.abs(np.diff(d, axis=1, prepend=np.nan))
    gy = np.abs(np.diff(d, axis=0, prepend=np.nan))
    grad = np.fmax(gx, gy)
    grad = np.nan_to_num(grad, nan=0.0, posinf=0.0)
    jump = (grad > threshold) & (inner > 0)
    return float(np.count_nonzero(jump)) / float(np.count_nonzero(inner))


def morphology_close(mask: np.ndarray, k: int) -> np.ndarray:
    import cv2

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k | 1, k | 1))
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)


def morphology_erode(mask: np.ndarray, k: int) -> np.ndarray:
    import cv2

    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k | 1, k | 1))
    return cv2.erode(mask, kernel)
