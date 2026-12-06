"""端到端流程：RGB-D → 候选物块 → 点云 → 分块 → 测面 → 判定 → 外接矩形四角点。"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from . import candidate as cand
from .contour import BlockBox, extract_block_contour
from .geometry import Frame
from .planes import (BoundaryReport, PlaneFace, check_boundary, cluster_points,
                     find_stacked_split, fit_visible_faces)
from .rules import EARTH, SKY, UNKNOWN, Decision, decide, is_dual_color


@dataclass
class Block:
    index: int
    us: np.ndarray
    vs: np.ndarray
    points: np.ndarray
    faces: list[PlaneFace]
    edge_est: float
    edge_std: float
    consistency: float
    composition: dict[str, float]
    dual_color: bool
    boundary: BoundaryReport
    decision: Decision
    skybox: BlockBox | None = None
    verified_faces: tuple[PlaneFace, ...] = ()

    @property
    def n_points(self) -> int:
        return int(self.points.shape[0])

    @property
    def centroid(self) -> np.ndarray:
        return self.points.mean(axis=0)


@dataclass
class PipelineResult:
    frame: Frame
    masks: cand.ColorMasks
    cloud: cand.CandidateCloud
    blocks: list[Block]
    sky: Block | None = None
    notes: list[str] = field(default_factory=list)


def run(frame: Frame, cfg, *, executor=None) -> PipelineResult:
    """执行完整识别流程。"""
    masks = cand.build_color_masks(frame.color, cfg.color)
    cloud = cand.build_candidate_cloud(frame, masks, cfg)
    notes: list[str] = []

    if len(cloud) == 0:
        notes.append("候选点云为空：检查颜色阈值 / 深度范围 / 相机对齐")
        return PipelineResult(frame, masks, cloud, [], None, notes)

    clusters = cluster_points(cloud.points, float(cfg.cluster.eps_m),
                              int(cfg.cluster.min_points),
                              int(cfg.cluster.max_clusters),
                              float(getattr(cfg.cluster, "voxel_m", 0.0)))
    notes.append(f"候选点 {len(cloud)} 个，聚类出 {len(clusters)} 个物块")
    if not clusters:
        notes.append("聚类为空：可适当增大 cluster.eps_m 或降低 min_points")

    blocks: list[Block] = []
    if executor is not None and len(clusters) > 1:
        def measure(sel):
            cluster_blocks, cluster_notes = [], []
            _process_cluster(sel, 0, cloud, frame, cfg, cluster_notes, cluster_blocks)
            return cluster_blocks, cluster_notes

        for cluster_blocks, cluster_notes in executor.map(measure, clusters):
            notes.extend(cluster_notes)
            for block in cluster_blocks:
                block.index = len(blocks)
                blocks.append(block)
    else:
        for sel in clusters:
            _process_cluster(sel, 0, cloud, frame, cfg, notes, blocks)

    # 每个物块都提取轮廓，天块与地块都要给出外接矩形四角点
    color_mask = masks.candidate
    for block in blocks:
        block.skybox = extract_block_contour(frame.color, block.us, block.vs,
                                            color_mask, cfg.color,
                                            bridge_seam=block.decision.label == SKY and block.dual_color)
        if block.skybox is None:
            notes.append(f"物块 #{block.index} 轮廓提取失败")
        if block.decision.label in (SKY, EARTH):
            _verify_block_evidence(block, cfg)

    sky = _pick_sky(blocks, cfg)
    return PipelineResult(frame, masks, cloud, blocks, sky, notes)


def _process_cluster(sel: np.ndarray, level: int, cloud: cand.CandidateCloud,
                     frame: Frame, cfg, notes: list[str],
                     blocks: list[Block]) -> None:
    """处理一个聚类；若检测到上下叠放，先按高度拆成两层再分别处理。"""
    pts = cloud.points[sel]
    us, vs = cloud.us[sel], cloud.vs[sel]
    faces = fit_visible_faces(pts, frame.K, cfg.plane, cfg.measure)

    max_level = int(getattr(cfg.cluster, "max_split_depth", 1))
    min_pts = int(cfg.cluster.min_points)
    if level < max_level:
        split = find_stacked_split(
            faces,
            float(getattr(cfg.cluster, "stacked_normal_dot", 0.95)),
            float(getattr(cfg.cluster, "stacked_gap_m", 0.06)))
        if split is not None:
            upper, lower, gap = split
            h_cut = float(lower.center_3d @ upper.normal) + 0.02
            h = pts @ upper.normal
            up_mask = h > h_cut
            if int(up_mask.sum()) >= min_pts and int((~up_mask).sum()) >= min_pts:
                notes.append(f"检测到叠放(层间 {gap * 100:.1f}cm)，已拆成两层分别测量")
                _process_cluster(sel[up_mask], level + 1, cloud, frame, cfg, notes, blocks)
                _process_cluster(sel[~up_mask], level + 1, cloud, frame, cfg, notes, blocks)
                return

    boundary = check_boundary(us, vs, frame.depth, frame.K, faces,
                              cfg.boundary, cfg.measure)
    edge_est, edge_std, consistency = _fuse_edges(faces, pts, cfg.measure)
    comp = cand.color_composition(cloud.cls[sel])
    dual = is_dual_color(comp, float(cfg.color.dual_color_min_ratio))
    decision = decide(edge_est, edge_std, boundary.complete, dual, cfg.rules)

    blocks.append(Block(index=len(blocks), us=us, vs=vs, points=pts, faces=faces,
                        edge_est=edge_est, edge_std=edge_std,
                        consistency=consistency, composition=comp,
                        dual_color=dual, boundary=boundary, decision=decision))


def _fuse_edges(faces: list[PlaneFace], points: np.ndarray,
                mcfg=None) -> tuple[float, float, float]:
    """多可见面加权融合；无面时退化为点云包围盒短边的保守估计。"""
    if not faces:
        extent = np.linalg.norm(points.max(axis=0) - points.min(axis=0))
        return float(extent / np.sqrt(3)), float(extent * 0.1), 0.0

    # 碎片面权重本就低，但会把 between 项(面间离散)放大成虚假的不确定度；
    # 只融合占主体的面，让主面单独决定边长与 σ。
    if mcfg is not None:
        ratio = float(getattr(mcfg, "fuse_main_ratio", 0.25))
        max_pts = max(f.indices.size for f in faces)
        main = [f for f in faces if f.indices.size >= ratio * max_pts]
        if main:
            faces = main

    edges = np.array([f.edge_est for f in faces], dtype=np.float64)
    stds = np.array([f.edge_std for f in faces], dtype=np.float64)
    weights = np.array([float(f.indices.size) for f in faces], dtype=np.float64)
    weights /= weights.sum()

    est = float((edges * weights).sum())
    within = float(np.sqrt((stds ** 2 * weights ** 2).sum()))
    between = float(np.sqrt(((edges - est) ** 2 * weights).sum()))
    std = float(np.sqrt(within ** 2 + between ** 2))
    consistency = float(max(0.0, 1.0 - between / max(est, 1e-6)))
    return est, std, consistency


def _verify_block_evidence(block: Block, cfg) -> None:
    """尺寸必须由两个近似正交的完整面独立支持，避免平面背景误检。"""
    reasons = []
    sky = block.decision.label == SKY
    min_faces = int(getattr(cfg.rules, "min_sky_faces" if sky else "min_earth_faces", 2))
    main_ratio = float(getattr(cfg.measure, "fuse_main_ratio", 0.25))
    max_pts = max((f.indices.size for f in block.faces), default=0)
    main = [f for f in block.faces if f.indices.size >= main_ratio * max_pts]
    if len(main) < min_faces:
        reasons.append(f"独立完整可见面不足 {min_faces} 个")
    normal_dot_max = float(getattr(cfg.rules, "face_orthogonal_dot_max", 0.35))
    if not any(abs(float(a.normal @ b.normal)) <= normal_dot_max
               for i, a in enumerate(main) for b in main[i + 1:]):
        reasons.append("可见面之间缺少立方体的正交关系")
    target = float(cfg.rules.sky_edge_m if sky else cfg.rules.earth_edge_m)
    tol = float(cfg.rules.tolerance_m)
    k = float(cfg.rules.sigma_multiplier)
    for face in main:
        if (face.fill_ratio < float(cfg.measure.min_fill_ratio)
                or face.wh_ratio < float(cfg.measure.min_wh_ratio)
                or abs(face.edge_est - target) > tol
                or (sky and face.edge_est + k * face.edge_std
                    >= float(cfg.rules.earth_edge_m) - tol)):
            reasons.append("存在尺寸或完整性不支持该物块的可见面")
            break
    if block.skybox is None or block.skybox.used_components != 1:
        reasons.append("RGB 轮廓不完整或不属于单一连通物块")
    if reasons:
        block.decision.label = UNKNOWN
        block.decision.confidence = 0.0
        block.decision.reasons.extend(reasons)
    else:
        block.verified_faces = tuple(main)


def _pick_sky(blocks: list[Block], cfg) -> Block | None:
    """优先选判定为天块且置信度最高的物块。"""
    skies = [b for b in blocks if b.decision.label == SKY and b.skybox is not None]
    if not skies:
        return None
    skies.sort(key=lambda b: (b.decision.confidence, b.consistency, b.n_points), reverse=True)
    return skies[0]
