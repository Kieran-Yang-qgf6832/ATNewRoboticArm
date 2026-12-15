#!/usr/bin/env python3
"""检测更新率基准: 统计稳定段的服务吞吐与 UI 30 FPS 提交下的完成帧率。"""

import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import mujoco
import numpy as np

from usb_view import scene
from usb_view import vision as vr
from usb_view.constants import SETTLE_STEPS
from usb_view.detection_ui import MultiProcessDetector, adaptive_worker_count
from usb_view.evaluation import COUNT_CASES, make_cases

CASE_KWARGS = {**make_cases(), **COUNT_CASES}


def scene_args(case_name):
    if case_name in make_cases():
        return make_cases()[case_name], 4, 2
    kwargs = COUNT_CASES[case_name]
    return kwargs, kwargs["big_count"], kwargs["sky_count"]


def build_scene(case_name, seed, camera_config):
    scene_kwargs, big_count, sky_count = scene_args(case_name)
    xml = scene.build_xml(
        np.random.default_rng(seed),
        textured=True,
        camera_config=camera_config,
        **scene_kwargs,
    )
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=SETTLE_STEPS)
    return model, data, big_count, sky_count


def run_case(
    case_name,
    seed,
    camera_config,
    rig,
    frames,
    target_fps,
    mode,
    warmup,
    workers_override=0,
    timeout=90.0,
):
    model, data, big_count, sky_count = build_scene(case_name, seed, camera_config)
    left, right = rig.render(model, data)
    workers = (
        int(workers_override)
        if int(workers_override) > 0
        else adaptive_worker_count(big_count, sky_count)
    )
    detector = MultiProcessDetector(
        camera_config, rig.height, rig.width, workers=workers, ordered=False
    )
    records = []
    submitted = 0
    next_tick = time.perf_counter()
    deadline = next_tick + timeout
    try:
        while len(records) < frames + warmup and time.perf_counter() < deadline:
            if mode == "service":
                if not detector.submit(left, right):
                    time.sleep(0.001)
            else:
                now = time.perf_counter()
                if now < next_tick:
                    time.sleep(min(next_tick - now, 0.005))
                    continue
                if detector.submit(left, right):
                    submitted += 1
                next_tick += 1.0 / target_fps
                if next_tick < now - 1.0:
                    next_tick = now + 1.0 / target_fps
            records.extend(detector.completed())
    finally:
        detector.close()

    stable = records[warmup:]
    if len(stable) < 2:
        return {
            "case": case_name,
            "seed": seed,
            "mode": mode,
            "workers": workers,
            "frames": len(stable),
            "detect_fps": 0.0,
            "mean_detect_ms": 0.0,
            "passed": False,
        }
    first_done = stable[0][4]
    last_done = stable[-1][4]
    span = last_done - first_done
    detect_fps = (len(stable) - 1) / span if span > 0 else 0.0
    detect_ms = [1000.0 * (record[4] - record[3]) for record in stable]
    return {
        "case": case_name,
        "seed": seed,
        "mode": mode,
        "workers": workers,
        "frames": len(stable),
        "submitted": submitted,
        "detect_fps": round(float(detect_fps), 3),
        "mean_detect_ms": round(float(np.mean(detect_ms)), 2),
        "median_detect_ms": round(float(np.median(detect_ms)), 2),
        "passed": bool(detect_fps >= target_fps - 0.5),
    }


def parse_args():
    parser = argparse.ArgumentParser(description="检测更新率基准")
    parser.add_argument(
        "--case",
        action="append",
        choices=sorted(CASE_KWARGS),
        help="只跑指定场景, 可重复; 默认跑全部",
    )
    parser.add_argument(
        "--seeds",
        default="0,1,2",
        help="逗号分隔的 seed 列表 (服务吞吐取多 seed 均值)",
    )
    parser.add_argument("--frames", type=int, default=90, help="每个场景统计的检测帧数")
    parser.add_argument("--warmup", type=int, default=15, help="统计前丢弃的预热帧数")
    parser.add_argument(
        "--workers",
        type=int,
        default=0,
        help="检测子进程数; 0=按场景自适应(最多4)。单机调试建议 1~2",
    )
    parser.add_argument("--fps", type=float, default=30.0, help="UI 提交目标帧率")
    parser.add_argument(
        "--mode",
        choices=("both", "service", "ui"),
        default="both",
        help="service=连续提交测服务吞吐, ui=按 30 FPS 提交模拟 UI",
    )
    parser.add_argument("--out", default="", help="结果 JSON 输出路径")
    return parser.parse_args()


def main():
    args = parse_args()
    cases = args.case or sorted(CASE_KWARGS)
    seeds = [int(value) for value in args.seeds.split(",") if value.strip()]
    camera_config = vr.load_camera_config()
    rig = vr.StereoRig(camera_config)
    summary_cases = []
    all_passed = True
    try:
        for case_name in cases:
            service_rows = []
            if args.mode in ("both", "service"):
                for seed in seeds:
                    row = run_case(
                        case_name,
                        seed,
                        camera_config,
                        rig,
                        args.frames,
                        args.fps,
                        "service",
                        args.warmup,
                        workers_override=args.workers,
                    )
                    service_rows.append(row)
                    print(json.dumps(row, ensure_ascii=False), flush=True)
            ui_row = None
            if args.mode in ("both", "ui"):
                ui_row = run_case(
                    case_name,
                    seeds[0],
                    camera_config,
                    rig,
                    args.frames,
                    args.fps,
                    "ui",
                    args.warmup,
                    workers_override=args.workers,
                )
                print(json.dumps(ui_row, ensure_ascii=False), flush=True)
            mean_service = (
                float(np.mean([row["detect_fps"] for row in service_rows]))
                if service_rows
                else 0.0
            )
            ui_fps = float(ui_row["detect_fps"]) if ui_row is not None else 0.0
            service_ok = (not service_rows) or mean_service >= args.fps
            ui_ok = (ui_row is None) or ui_fps >= args.fps - 0.5
            passed = service_ok and ui_ok
            all_passed = all_passed and passed
            summary_cases.append(
                {
                    "case": case_name,
                    "service_fps_mean": round(mean_service, 3),
                    "ui_fps_seed0": round(ui_fps, 3),
                    "passed": passed,
                }
            )
    finally:
        rig.close()
    summary = {
        "target_fps": args.fps,
        "all_passed": all_passed,
        "cases": summary_cases,
    }
    print(json.dumps(summary, ensure_ascii=False), flush=True)
    if args.out:
        with open(args.out, "w", encoding="utf-8") as handle:
            json.dump(summary, handle, ensure_ascii=False, indent=2)
    return 0 if all_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())