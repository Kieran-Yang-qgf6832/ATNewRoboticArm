#!/usr/bin/env python3
"""黄金基线: 录制与比对重构前后的识别输出。

record: 在固定场景矩阵上运行 recognize, 输出基线 JSON。
compare: 重新运行并逐字段比对, 任一差异返回非零退出码。
"""

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import mujoco
import numpy as np

from usb_view import scene
from usb_view import vision as vr
from usb_view.constants import SETTLE_STEPS
from usb_view.evaluation import COUNT_CASES

PROJECT_ROOT = Path(__file__).resolve().parent.parent
BASELINE_PATH = PROJECT_ROOT / "tests" / "golden" / "detections.json"

SCENARIOS = {
    "default_seed42": {"seed": 42, "scene_kwargs": {}},
    "layout_seed0": {"seed": 0, "scene_kwargs": {}},
    "layout_seed1": {"seed": 1, "scene_kwargs": {}},
    "layout_seed2": {"seed": 2, "scene_kwargs": {}},
    "layout_seed3": {"seed": 3, "scene_kwargs": {}},
    "layout_seed4": {"seed": 4, "scene_kwargs": {}},
    "mid_occlusion": {"seed": 6, "scene_kwargs": dict(COUNT_CASES["mid"])},
    "offset_stack": {
        "seed": 1,
        "scene_kwargs": {
            "stack_offset": 0.1,
            "stack_yaw_jitter": float(np.deg2rad(15.0)),
        },
    },
    "changed_count": {"seed": 0, "scene_kwargs": dict(COUNT_CASES["few"])},
}


def _detection_snapshot(det):
    return {
        "category": det.category,
        "position": [float(v) for v in det.position],
        "quaternion": [float(v) for v in det.quaternion],
        "size": [float(v) for v in det.size],
        "visible_pixels": int(det.mask.sum()),
    }


def _sort_key(item):
    return (item["category"],) + tuple(item["position"])


def run_scenario(spec, config, rig):
    kwargs = dict(spec["scene_kwargs"])
    xml = scene.build_xml(
        np.random.default_rng(spec["seed"]),
        textured=True,
        camera_config=config,
        **kwargs,
    )
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=SETTLE_STEPS)
    detections, _, _ = vr.recognize(model, data, rig)
    truth = vr.truth_states(model, data)
    return {
        "seed": int(spec["seed"]),
        "scene_kwargs": {key: float(value) for key, value in kwargs.items()},
        "detections": sorted(
            (_detection_snapshot(det) for det in detections), key=_sort_key
        ),
        "truth": {
            name: {
                "category": state["category"],
                "position": [float(v) for v in state["position"]],
                "rotation": [[float(v) for v in row] for row in state["rotation"]],
            }
            for name, state in truth.items()
        },
    }


def record(args):
    config = vr.load_camera_config()
    rig = vr.StereoRig(config)
    payload = {}
    try:
        for name, spec in SCENARIOS.items():
            payload[name] = run_scenario(spec, config, rig)
            print(f"[record] {name}: {len(payload[name]['detections'])} detections", flush=True)
    finally:
        rig.close()
    out_path = Path(args.out) if args.out else BASELINE_PATH
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as handle:
        json.dump(payload, handle, ensure_ascii=False, indent=2)
    print(f"[record] saved {out_path}", flush=True)
    return 0


def _compare(expected, actual, path, tolerance, errors):
    if isinstance(expected, dict):
        if not isinstance(actual, dict):
            errors.append(f"{path}: expected object, got {type(actual).__name__}")
            return
        expected_keys = set(expected)
        actual_keys = set(actual)
        if expected_keys != actual_keys:
            missing = sorted(expected_keys - actual_keys)
            extra = sorted(actual_keys - expected_keys)
            errors.append(f"{path}: key mismatch missing={missing} extra={extra}")
        for key in sorted(expected_keys & actual_keys):
            _compare(expected[key], actual[key], f"{path}.{key}", tolerance, errors)
        return
    if isinstance(expected, list):
        if not isinstance(actual, list):
            errors.append(f"{path}: expected list, got {type(actual).__name__}")
            return
        if len(expected) != len(actual):
            errors.append(f"{path}: length {len(expected)} != {len(actual)}")
        for index in range(min(len(expected), len(actual))):
            _compare(expected[index], actual[index], f"{path}[{index}]", tolerance, errors)
        return
    if isinstance(expected, (int, float)) and not isinstance(expected, bool):
        if not isinstance(actual, (int, float)) or isinstance(actual, bool):
            errors.append(f"{path}: expected number, got {type(actual).__name__}")
            return
        if abs(float(expected) - float(actual)) > tolerance:
            errors.append(f"{path}: {expected} != {actual} (tol={tolerance})")
        return
    if expected != actual:
        errors.append(f"{path}: {expected!r} != {actual!r}")


def compare(args):
    baseline_path = Path(args.baseline) if args.baseline else BASELINE_PATH
    with open(baseline_path, "r", encoding="utf-8") as handle:
        baseline = json.load(handle)
    config = vr.load_camera_config()
    rig = vr.StereoRig(config)
    errors = []
    try:
        for name, spec in SCENARIOS.items():
            actual = run_scenario(spec, config, rig)
            _compare(baseline.get(name), actual, name, args.tolerance, errors)
            status = "ok" if not errors else "diff"
            print(f"[compare] {name}: {status}", flush=True)
    finally:
        rig.close()
    if errors:
        print(f"[compare] FAILED with {len(errors)} difference(s)", file=sys.stderr)
        for error in errors[:50]:
            print(f"  {error}", file=sys.stderr)
        return 1
    print(f"[compare] PASSED ({len(SCENARIOS)} scenarios, tol={args.tolerance})")
    return 0


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="黄金基线录制/比对")
    subparsers = parser.add_subparsers(dest="command", required=True)
    record_parser = subparsers.add_parser("record", help="录制基线")
    record_parser.add_argument("--out", default="", help="输出 JSON 路径")
    compare_parser = subparsers.add_parser("compare", help="比对基线")
    compare_parser.add_argument("--baseline", default="", help="基线 JSON 路径")
    compare_parser.add_argument("--tolerance", type=float, default=1e-6, help="浮点容差")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    if args.command == "record":
        return record(args)
    return compare(args)


if __name__ == "__main__":
    raise SystemExit(main())