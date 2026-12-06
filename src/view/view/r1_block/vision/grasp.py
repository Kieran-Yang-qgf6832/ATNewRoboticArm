"""从 RGB-D 可见面估计抓取点和工具姿态。"""
from __future__ import annotations

import json
from itertools import combinations
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .pipeline import Block, PipelineResult
from .rules import EARTH, SKY, UNKNOWN

MIN_TOP_UP_DOT = float(np.cos(np.deg2rad(25.0)))


def cube_top_candidate(block, up_cam):
    if up_cam is None:
        return None
    return max(block.verified_faces, key=lambda face: face.normal @ up_cam, default=None)


@dataclass
class GraspTarget:
    label: str
    edge_m: float
    confidence: float
    width_m: float

    top_center_cam: np.ndarray
    grasp_point_cam: np.ndarray
    up_cam: np.ndarray
    yaw_cam_deg: float

    position: np.ndarray            # 基座系预抓取点
    grasp_position: np.ndarray      # 基座系闭合位置（顶面中心）
    quaternion: np.ndarray          # xyzw，工具 z 轴朝下
    yaw_deg: float                  # 基座水平面内 yaw，mod 90
    feasible: bool
    pose_source: str
    reasons: list[str] = field(default_factory=list)
    support_faces: int = 1
    block_index: int = -1


# ---------------------------------------------------------------- 外参

def load_extrinsic(cfg) -> tuple[np.ndarray, str]:
    """读取 T_base_cam（4x4）。缺省时认为基座系 == 相机系。"""
    path = getattr(cfg.robot, "T_base_cam_path", None)
    if path:
        p = Path(path)
        if p.suffix == ".npy":
            T = np.load(p).astype(np.float64)
        else:
            T = np.array(json.loads(p.read_text(encoding="utf-8")), dtype=np.float64)
        return _normalize_T(T), "file"
    raw = getattr(cfg.robot, "T_base_cam", None)
    if raw:
        return _normalize_T(np.array(raw, dtype=np.float64)), "config"
    return np.eye(4), "identity"


def _normalize_T(T: np.ndarray) -> np.ndarray:
    if T.shape != (4, 4):
        raise ValueError(f"外参必须是 4x4，收到 {T.shape}")
    return T


# ---------------------------------------------------------------- 顶面

def resolve_up_cam(cfg, R_bc: np.ndarray, has_extrinsic: bool) -> np.ndarray | None:
    """求"世界向上"在相机系下的方向；拿不到就返回 None，改用图像判据。"""
    explicit = getattr(cfg.robot, "up_cam", None)
    if explicit is not None:
        v = np.array(explicit, dtype=np.float64)
        return v / (np.linalg.norm(v) + 1e-12)
    if has_extrinsic:
        up_base = np.array(getattr(cfg.robot, "up_in_base", [0.0, 0.0, 1.0]), dtype=np.float64)
        v = R_bc.T @ up_base
        return v / (np.linalg.norm(v) + 1e-12)
    return None


def _select_top_face(block: Block, min_facing: float,
                     up_cam: np.ndarray | None,
                     min_area_ratio: float = 0.35) -> tuple[object | None, float]:
    """选出顶面。

    俯角接近 45° 时顶面与正面的法向几乎同向，单靠"最面向相机"会选错，
    所以优先用重力方向（n 与 up 最同向者），其次用"顶面在图像中更靠上"。
    """
    cands = [f for f in block.faces if float(-f.normal[2]) >= min_facing]
    if not cands:
        return None, 0.0

    # 小碎片面(遮挡边缘残余)会把位姿拽偏：先按面积筛掉，再要求矩形接近正方形
    max_area = max(f.area for f in cands)
    cands = [f for f in cands if f.area >= min_area_ratio * max_area]
    square_like = [f for f in cands if f.wh_ratio >= 0.75]
    if square_like:
        cands = square_like
    if not cands:
        return None, 0.0

    if up_cam is not None:
        scored = [(float(f.normal @ up_cam), f) for f in cands]
        scored.sort(key=lambda item: item[0], reverse=True)
        return scored[0][1], scored[0][0]

    def v_center(face) -> float:
        return float(np.median(block.vs[face.indices])) if face.indices.size else 1e9

    top = min(cands, key=v_center)
    # 用"与相机夹角"作为置信度参考：越正对相机越可信
    return top, float(-top.normal[2])


def _quat_from_rot(R: np.ndarray) -> np.ndarray:
    """旋转矩阵 → 四元数 (x, y, z, w)。"""
    m = R
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=np.float64)
    q = q / (np.linalg.norm(q) + 1e-12)
    return -q if q[3] < 0 else q  # 统一到 w>=0 的最短旋转表示


# ---------------------------------------------------------------- 目标生成

def build_targets(result: PipelineResult, cfg) -> list[GraspTarget]:
    """为每个物块生成抓取目标，按 priority 排序。"""
    T_base_cam, extrinsic_source = load_extrinsic(cfg)
    R_bc, t_bc = T_base_cam[:3, :3], T_base_cam[:3, 3]
    up_cam = resolve_up_cam(cfg, R_bc, extrinsic_source != "identity")

    targets: list[GraspTarget] = []
    for block in result.blocks:
        if block.decision.label == UNKNOWN and not bool(getattr(cfg.grasp, "include_unknown", False)):
            continue
        if block.decision.confidence < float(cfg.grasp.min_confidence):
            continue
        target = _build_one(block, R_bc, t_bc, cfg, extrinsic_source, up_cam)
        if target is None:
            continue
        # 选不出顶面(pose_source=none)或超出夹爪开口的目标没有执行价值，
        # 下位机拿到只会报错，默认直接丢弃
        if not target.feasible and bool(getattr(cfg.grasp, "drop_infeasible", True)):
            continue
        target.block_index = block.index
        targets.append(target)

    targets.sort(key=lambda t: _priority_key(t, cfg))
    return targets


def _priority_key(target: GraspTarget, cfg) -> tuple[int, float]:
    order = list(getattr(cfg.grasp, "priority", [SKY, EARTH]))
    rank = order.index(target.label) if target.label in order else len(order)
    return rank, -target.confidence


def _sky_contact(block, up_cam, reference_x, cfg):
    return _cube_contact(block, up_cam, reference_x, cfg, cfg.rules.sky_edge_m,
                         cfg.rules.min_sky_faces)


def _cube_contact(block, up_cam, reference_x, cfg, edge_m, min_faces):
    """用同一立方体的顶面和侧面约束中心和朝向。"""
    def fail(reason):
        block.decision.reasons.append(reason)
        return None

    if up_cam is None:
        return fail("无世界 up，无法解算箱体")
    top = cube_top_candidate(block, up_cam)
    if top is None or top.normal @ up_cam < MIN_TOP_UP_DOT:
        return fail("无可信顶面（法向与 up 夹角超过 25°）")
    view = -top.center_3d / np.linalg.norm(top.center_3d)
    if top.normal @ view < float(cfg.grasp.min_top_facing):
        return fail(f"顶面过斜(facing={top.normal @ view:.2f})")

    half = float(edge_m) / 2.0
    orthogonal_limit = float(cfg.rules.face_orthogonal_dot_max)
    tolerance = float(cfg.grasp.sky_face_center_tolerance_m)
    sides = []
    for face in block.verified_faces:
        if abs(float(face.normal @ top.normal)) > orthogonal_limit:
            continue
        center = face.center_3d + half * (top.normal - face.normal)
        disagreement = np.linalg.norm(center - top.center_3d)
        if disagreement <= tolerance:
            sides.append((disagreement, face))
    sides.sort(key=lambda pair: pair[0])
    if not sides:
        return fail(f"侧面与顶面中心不一致（容差 {tolerance * 100:.1f}cm）")

    # 三面要求两侧彼此正交，优先尝试与顶面中心最一致的侧面。
    selected = next(
        ((a, b) for (_, a), (_, b) in combinations(sides, 2)
         if abs(float(a.normal @ b.normal)) <= orthogonal_limit),
        (sides[0][1],),
    )
    count = 1 + len(selected)
    if count < max(2, int(min_faces)):
        return fail(f"参与解算的面数不足({count}<{max(2, int(min_faces))})")

    normals = np.stack([side.normal for side in selected])
    tangents = normals - (normals @ top.normal)[:, None] * top.normal
    offsets = np.array([side.offset - half for side in selected])
    delta, _, rank, _ = np.linalg.lstsq(tangents, offsets - normals @ top.center_3d, rcond=None)
    if rank != len(selected) or np.linalg.norm(delta) > tolerance:
        return fail(f"侧面反推顶面中心残差过大({np.linalg.norm(delta) * 100:.1f}cm)")

    axis = tangents[0] / np.linalg.norm(tangents[0])
    if len(selected) == 2:
        other = np.cross(top.normal, tangents[1])
        axis += np.copysign(1.0, other @ axis) * other / np.linalg.norm(other)
        axis /= np.linalg.norm(axis)
    cross = np.cross(top.normal, axis)
    # 正方形四条边等价，统一选与参考坐标系 X 轴最接近的边。
    axis = max((axis, -axis, cross, -cross), key=lambda edge: edge @ reference_x)
    return top, top.center_3d + delta, axis, count


def _build_one(block: Block, R_bc: np.ndarray, t_bc: np.ndarray, cfg,
               extrinsic_source: str, up_hint: np.ndarray | None) -> GraspTarget | None:
    reasons: list[str] = []
    edge = float(block.edge_est)
    support_faces = 1
    if block.decision.label == SKY:
        contact = _sky_contact(block, up_hint, R_bc[0], cfg)
        if contact is None:
            return None
        top, top_center, axis, support_faces = contact
        facing = float(top.normal @ up_hint)
    elif block.decision.label == EARTH and up_hint is not None:
        contact = _cube_contact(block, up_hint, R_bc[0], cfg, cfg.rules.earth_edge_m,
                                cfg.rules.min_earth_faces)
        if contact is None:
            return None
        top, top_center, axis, support_faces = contact
        facing = float(top.normal @ up_hint)
    else:
        top, facing = _select_top_face(
            block, float(getattr(cfg.grasp, "min_top_facing", 0.35)), up_hint,
            float(getattr(cfg.grasp, "top_face_min_area_ratio", 0.35)))
        if top is not None:
            top_center = top.center_3d
            axis = top.axis_u_3d

    if top is None:
        reasons.append("无正对相机的顶面，无法确定抓取位姿")
        return GraspTarget(
            label=block.decision.label, edge_m=edge, confidence=0.0,
            width_m=edge, top_center_cam=block.centroid, grasp_point_cam=block.centroid,
            up_cam=np.array([0.0, -1.0, 0.0]), yaw_cam_deg=0.0,
            position=block.centroid @ R_bc.T + t_bc,
            grasp_position=block.centroid @ R_bc.T + t_bc,
            quaternion=np.array([0.0, 0.0, 0.0, 1.0]), yaw_deg=0.0,
            feasible=False, pose_source="none", reasons=reasons)

    # 顶面外法向指向物体上方（也指向相机），即"世界向上"在相机系的方向
    up_cam = top.normal / (np.linalg.norm(top.normal) + 1e-12)

    # 工具 z 轴朝下（-up），x 轴沿顶面主轴
    tool_z = -up_cam
    tool_x = axis - float(axis @ tool_z) * tool_z
    n = np.linalg.norm(tool_x)
    if n < 1e-6:
        tool_x = top.axis_v_3d - float(top.axis_v_3d @ tool_z) * tool_z
        n = np.linalg.norm(tool_x)
    tool_x = tool_x / (n + 1e-12)
    tool_y = np.cross(tool_z, tool_x)
    R_cam_tool = np.stack([tool_x, tool_y, tool_z], axis=1)

    clearance = float(cfg.grasp.approach_clearance_m)
    grasp_point_cam = top_center + clearance * up_cam

    R_base_tool = R_bc @ R_cam_tool
    quat = _quat_from_rot(R_base_tool)

    position = top_center @ R_bc.T + t_bc + clearance * (up_cam @ R_bc.T)

    # 平行夹爪夹在立方体两侧 → 闭合点取立方体中心；吸盘 → 取顶面中心
    tool_type = str(getattr(cfg.grasp, "tool_type", "gripper"))
    depth_offset = edge / 2.0 if tool_type == "gripper" else 0.0
    close_point_cam = top_center - depth_offset * up_cam
    grasp_position = close_point_cam @ R_bc.T + t_bc

    up_base = R_bc @ up_cam
    x_base = R_bc @ tool_x
    x_base = x_base - float(x_base @ up_base) * up_base
    yaw = float(np.degrees(np.arctan2(x_base[1], x_base[0])))
    yaw_mode = str(getattr(cfg.grasp, "yaw_mode", "mod90"))
    yaw = yaw % 90.0 if yaw_mode == "mod90" else yaw % 360.0

    width = edge + float(cfg.grasp.gripper_margin_m)
    max_width = float(cfg.grasp.gripper_max_width_m)
    feasible = width <= max_width
    if not feasible:
        reasons.append(f"夹爪开口 {width * 100:.1f}cm 超过上限 {max_width * 100:.0f}cm")
    if facing < 0.5:
        reasons.append(f"顶面较倾斜(facing={facing:.2f})，中心估计精度下降")
    if block.decision.label == UNKNOWN:
        reasons.append("尺寸未通过规则校验，仅建议抓取")
    if extrinsic_source == "identity":
        reasons.append("未配置 T_base_cam，坐标仍在相机系")

    return GraspTarget(
        label=block.decision.label, edge_m=edge,
        confidence=float(block.decision.confidence), width_m=width,
        top_center_cam=top_center, grasp_point_cam=grasp_point_cam,
        up_cam=up_cam, yaw_cam_deg=float(np.degrees(np.arctan2(axis[1], axis[0]))),
        position=position, grasp_position=grasp_position,
        quaternion=quat, yaw_deg=yaw, feasible=feasible,
        pose_source="top_face", reasons=reasons, support_faces=support_faces)
