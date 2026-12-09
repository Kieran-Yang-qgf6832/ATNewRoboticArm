"""20 个随机布局的双目识别批量评估。

指标: 可见物块召回率、分类正确率、位置误差、朝向误差 (按立方体对称归一)。
"可见"定义为物块在左目分割掩码中的像素 >= 其投影面积的 5%。
"""

import json
from itertools import permutations, product

import cv2
import mujoco
import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from usb_view import geometry
from usb_view import scene
from usb_view import vision as vr
from usb_view.config import OUTPUTS_DIR
from usb_view.constants import SETTLE_STEPS

SEEDS = list(range(20))
VISIBILITY_RATIO = 0.05
MATCH_DISTANCE = 0.20
SUMMARY_JSON = OUTPUTS_DIR / "eval_summary.json"
DEFAULT_STACK_OFFSET = 0.10
DEFAULT_STACK_YAW_DEG = 15.0


def make_cases(stack_offset=DEFAULT_STACK_OFFSET, yaw_deg=DEFAULT_STACK_YAW_DEG):
    """对齐基线与三种非重合堆叠子场景。"""
    yaw = float(np.deg2rad(yaw_deg))
    return {
        "aligned": {},
        "offset": {"stack_offset": stack_offset},
        "yaw": {"stack_yaw_jitter": yaw},
        "both": {"stack_offset": stack_offset, "stack_yaw_jitter": yaw},
    }


COUNT_SEEDS = list(range(10))
COUNT_CASES = {
    "few": {"big_count": 2, "sky_count": 1, "max_big_layers": 2},
    "mid": {"big_count": 6, "sky_count": 3, "max_big_layers": 3},
    "many": {"big_count": 10, "sky_count": 5, "max_big_layers": 5},
}
EVAL_CASES = {**make_cases(), **COUNT_CASES}


def cube_symmetries():
    """立方体旋转对称群 (24 个)。"""
    rotations = []
    for perm in permutations(range(3)):
        perm_mat = np.zeros((3, 3))
        perm_mat[range(3), perm] = 1.0
        for signs in product((-1.0, 1.0), repeat=3):
            rotation = perm_mat @ np.diag(signs)
            if np.linalg.det(rotation) > 0:
                rotations.append(rotation)
    return rotations


def sky_symmetries():
    """天空块红蓝上下区分, 仅保留绕 z 的 4 个旋转。"""
    result = []
    for angle in (0.0, np.pi / 2, np.pi, 3 * np.pi / 2):
        result.append(Rotation.from_euler("z", angle).as_matrix())
    return result


CUBE_SYMMETRIES = cube_symmetries()
SKY_SYMMETRIES = sky_symmetries()


def projected_area(model, data, body_id, rig, half):
    local = geometry.cube_corners([2.0 * half] * 3)
    rotation = data.xmat[body_id].reshape(3, 3)
    world = (rotation @ local.T).T + data.xpos[body_id]
    uv, depth = geometry.project_points(
        world,
        rig.rotation,
        rig.left_position,
        rig.cx,
        rig.cy,
        rig.f,
        getattr(rig, "fy", rig.f),
    )
    if np.any(depth <= 0.01):
        return 0.0
    hull = cv2.convexHull(uv.astype(np.float32))
    return float(cv2.contourArea(hull))


def visibility_stats(model, data, rig):
    renderer = mujoco.Renderer(model, height=rig.height, width=rig.width)
    renderer.enable_segmentation_rendering()
    renderer.update_scene(data, camera="cam_left")
    seg = renderer.render()
    renderer.close()
    objid, objtype = seg[:, :, 0], seg[:, :, 1]
    geom_enum = int(mujoco.mjtObj.mjOBJ_GEOM)
    stats = {}
    for body_id in range(model.nbody):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
        if not name or not (name.startswith("big_") or name.startswith("sky_")):
            continue
        half = vr.BIG_HALF if name.startswith("big_") else vr.SKY_HALF
        visible_pixels = 0
        for g in range(model.ngeom):
            if int(model.geom_bodyid[g]) == body_id:
                visible_pixels += int(np.sum((objid == g) & (objtype == geom_enum)))
        area = projected_area(model, data, body_id, rig, half)
        ratio = visible_pixels / area if area > 1.0 else 0.0
        stats[name] = {
            "visible_pixels": visible_pixels,
            "projected_area": area,
            "ratio": ratio,
            "required": ratio >= VISIBILITY_RATIO,
        }
    return stats


def rotation_error_deg(estimated_wxyz, truth_rotation, category):
    rotation = geometry.quat_wxyz_to_matrix(estimated_wxyz)
    symmetries = CUBE_SYMMETRIES if category == "big" else SKY_SYMMETRIES
    best = 180.0
    for symmetry in symmetries:
        angle = Rotation.from_matrix(rotation.T @ truth_rotation @ symmetry).magnitude()
        best = min(best, float(np.degrees(angle)))
    return best


def match_frame(detections, truth, visibility):
    """按类别做最优匹配, 避免密集场景里贪心错配。"""
    matches = []
    matched_detections = set()
    required_names = {
        name for name, stat in visibility.items() if stat["required"]
    } if visibility else set(truth)
    for category in ("big", "sky"):
        dets = [det for det in detections if det.category == category]
        names = [
            name for name, state in truth.items()
            if state["category"] == category and name in required_names
        ]
        if not dets or not names:
            continue
        cost = np.full((len(dets), len(names)), MATCH_DISTANCE + 1.0, dtype=float)
        for i, det in enumerate(dets):
            for j, name in enumerate(names):
                distance = float(np.linalg.norm(det.position - truth[name]["position"]))
                cost[i, j] = min(distance, MATCH_DISTANCE + 1.0)
        rows, cols = linear_sum_assignment(cost)
        for row, col in zip(rows, cols):
            if cost[row, col] <= MATCH_DISTANCE:
                name, det = names[col], dets[row]
                matches.append((name, det, cost[row, col]))
                matched_detections.add(id(det))
    return matches


def evaluate_seed(seed, config, rig, scene_kwargs=None):
    kwargs = scene_kwargs or {}
    xml = scene.build_xml(
        np.random.default_rng(seed), textured=True, camera_config=config, **kwargs
    )
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=SETTLE_STEPS)

    detections, _, _ = vr.recognize(model, data, rig)
    truth = vr.truth_states(model, data)
    visibility = visibility_stats(model, data, rig)
    required = {name for name, stat in visibility.items() if stat["required"]}
    matches = match_frame(detections, truth, visibility)
    matched_names = {name for name, _, _ in matches}

    position_errors = []
    rotation_errors = []
    classification_ok = 0
    classification_total = 0
    big_matches = []
    for name, det, distance in matches:
        state = truth[name]
        position_errors.append(distance)
        rotation_errors.append(rotation_error_deg(det.quaternion, state["rotation"], state["category"]))
        classification_total += 1
        if det.category == state["category"]:
            classification_ok += 1
        if name.startswith("big_"):
            big_matches.append((name, det, distance))

    detected_required = required & matched_names
    recall = len(detected_required) / len(required) if required else 1.0
    false_positives = [det for det in detections if all(det is not m[1] for m in matches)]
    precision = len(matches) / len(detections) if detections else 1.0
    f1 = 2.0 * recall * precision / (recall + precision) if recall + precision > 0 else 0.0

    big_required = {name for name in required if name.startswith("big_")}
    big_detected = big_required & {name for name, _, _ in big_matches}
    big_ok = sum(1 for _, det, _ in big_matches if det.category == "big")
    big_position = [distance * 100 for _, _, distance in big_matches]
    big_rotation = [
        rotation_error_deg(det.quaternion, truth[name]["rotation"], truth[name]["category"])
        for name, det, _ in big_matches
    ]

    return {
        "seed": seed,
        "required": sorted(required),
        "detected": sorted(matched_names),
        "recall": recall,
        "num_required": len(required),
        "num_detected_required": len(detected_required),
        "num_false_positives": len(false_positives),
        "precision": precision,
        "f1": f1,
        "position_errors_cm": [round(v * 100, 2) for v in position_errors],
        "rotation_errors_deg": [round(v, 2) for v in rotation_errors],
        "classification_accuracy": classification_ok / classification_total if classification_total else 1.0,
        "big_required": sorted(big_required),
        "big_detected": sorted(big_detected),
        "big_recall": len(big_detected) / len(big_required) if big_required else 1.0,
        "big_num_required": len(big_required),
        "big_num_detected_required": len(big_detected),
        "big_position_errors_cm": [round(v, 2) for v in big_position],
        "big_rotation_errors_deg": [round(v, 2) for v in big_rotation],
        "big_classification_accuracy": big_ok / len(big_matches) if big_matches else 1.0,
        "visibility": {name: round(stat["ratio"], 3) for name, stat in visibility.items()},
    }


def summarize_frames(frames, prefix=""):
    def field(name):
        return f"{prefix}{name}"

    position = [v for frame in frames for v in frame[field("position_errors_cm")]]
    rotation = [v for frame in frames for v in frame[field("rotation_errors_deg")]]
    total_required = sum(frame[field("num_required")] for frame in frames)
    total_detected = sum(frame[field("num_detected_required")] for frame in frames)
    summary = {
        "required_total": total_required,
        "detected_total": total_detected,
        "recall": total_detected / total_required if total_required else 1.0,
        "position_mean_cm": float(np.mean(position)) if position else 0.0,
        "position_max_cm": float(np.max(position)) if position else 0.0,
        "rotation_mean_deg": float(np.mean(rotation)) if rotation else 0.0,
        "rotation_max_deg": float(np.max(rotation)) if rotation else 0.0,
        "classification_accuracy_mean": float(
            np.mean([frame[field("classification_accuracy")] for frame in frames])
        ) if frames else 1.0,
        "frames_all_within_2cm": all(v <= 2.0 for v in position),
        "frames_all_within_10deg": all(v <= 10.0 for v in rotation),
    }
    if frames and field("precision") in frames[0]:
        precision = [frame[field("precision")] for frame in frames]
        f1 = [frame[field("f1")] for frame in frames]
        summary["precision_mean"] = float(np.mean(precision))
        summary["f1_mean"] = float(np.mean(f1))
        summary["frames_f1_all_ge_90"] = all(v >= 0.9 for v in f1)
    return summary


def main(cases=None, seeds=None, out_json=SUMMARY_JSON):
    with open(vr.CAMERA_CONFIG_PATH, "r", encoding="utf-8") as handle:
        config = json.load(handle)
    rig = vr.StereoRig(config)
    cases = cases or EVAL_CASES
    seeds = seeds or SEEDS
    results = {}

    for case_name, scene_kwargs in cases.items():
        frames = []
        case_seeds = COUNT_SEEDS if case_name in COUNT_CASES and seeds == SEEDS else seeds
        for seed in case_seeds:
            result = evaluate_seed(seed, config, rig, scene_kwargs)
            frames.append(result)
            print(
                f"[{case_name}] seed {seed:2d}: recall={result['recall']:.2f} "
                f"f1={result['f1']:.2f} big={result['big_recall']:.2f} "
                f"pos={result['position_errors_cm']} rot={result['rotation_errors_deg']} "
                f"cls={result['classification_accuracy']:.2f} fp={result['num_false_positives']}",
                flush=True,
            )
        results[case_name] = {
            "scene_kwargs": scene_kwargs,
            "frames": frames,
            "overall": summarize_frames(frames),
            "big": summarize_frames(frames, prefix="big_"),
        }

    baseline = results.get("aligned", next(iter(results.values())))
    summary = {
        "seeds": seeds,
        "cases": results,
        "frames": baseline["frames"],
        "overall": baseline["overall"],
        "big": baseline["big"],
    }
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2)
    for case_name, result in results.items():
        print(f"\n[{case_name}] overall:", json.dumps(result["overall"], ensure_ascii=False))
        print(f"[{case_name}] big:", json.dumps(result["big"], ensure_ascii=False))


if __name__ == "__main__":
    main()