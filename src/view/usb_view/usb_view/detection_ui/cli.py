"""检测 UI 的参数解析、场景构建与主循环。"""

import argparse
import json
import os
import statistics
import sys
import time

import cv2
import mujoco
import numpy as np

from usb_view import scene
from usb_view import vision as vr
from usb_view.constants import SETTLE_STEPS
from usb_view.detection_ui.render import render_cube_view, render_view
from usb_view.detection_ui.runtime import (
    DETECT_WORKERS,
    HEADLESS_DETECT_WORKERS,
    MultiProcessDetector,
)

LEFT_WINDOW = "Left Camera"
RIGHT_WINDOW = "Right Camera"
TARGET_FPS = 30.0
HEADLESS_TARGET_FPS = 40.0


def format_result_line(frame_id, payload, submit_time, start_time, done_time):
    """把一帧检测结果序列化为 JSONL 行。"""
    detections = [
        {
            "category": category,
            "position": [round(float(v), 6) for v in position],
            "quaternion": [round(float(v), 6) for v in quaternion],
            "size": [round(float(v), 6) for v in size],
        }
        for category, position, quaternion, size, _bbox in payload
    ]
    record = {
        "frame_id": int(frame_id),
        "detect_ms": round((done_time - start_time) * 1000.0, 2),
        "detections": detections,
    }
    return json.dumps(record, ensure_ascii=False, separators=(",", ":"))


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="实时双目检测: 默认双窗口 UI, --headless 无界面 JSONL 模式"
    )
    parser.add_argument("--seed", type=int, default=42, help="初始布局种子")
    parser.add_argument(
        "--headless",
        action="store_true",
        help="无界面模式: 不创建窗口, stdout 每完成一帧输出一行 JSONL",
    )
    parser.add_argument(
        "--fps",
        type=float,
        default=None,
        help="目标帧率 (headless 默认 40, UI 默认 30, 0 表示不限速)",
    )
    parser.add_argument(
        "--workers",
        type=int,
        default=None,
        help="检测子进程数 (headless 默认 4, UI 默认 3)",
    )
    parser.add_argument(
        "--frames",
        type=int,
        default=0,
        help="headless 完成指定检测帧数后退出, 0 表示无限",
    )
    parser.add_argument(
        "--live-render",
        action="store_true",
        help="headless 每帧重新渲染; 默认只渲染一次并复用静态场景图像",
    )
    args = parser.parse_args(argv)
    if args.workers is not None and args.workers < 1:
        parser.error("--workers 必须 >= 1")
    if args.fps is not None and args.fps < 0:
        parser.error("--fps 必须 >= 0")
    if args.frames < 0:
        parser.error("--frames 必须 >= 0")
    if args.frames and not args.headless:
        parser.error("--frames 仅在 --headless 模式下有效")
    if args.live_render and not args.headless:
        parser.error("--live-render 仅在 --headless 模式下有效")
    return args


def resolve_runtime_options(args):
    """解析 headless/UI 各自的默认帧率与 worker 数。"""
    headless = bool(args.headless)
    fps = (
        args.fps
        if args.fps is not None
        else (HEADLESS_TARGET_FPS if headless else TARGET_FPS)
    )
    workers = (
        args.workers
        if args.workers is not None
        else (HEADLESS_DETECT_WORKERS if headless else DETECT_WORKERS)
    )
    return headless, float(fps), int(workers)


def build_scene(seed, camera_config):
    xml = scene.build_xml(
        np.random.default_rng(seed), textured=True, camera_config=camera_config
    )
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=SETTLE_STEPS)
    return model, data


def run_headless(
    rig, model, data, detector, frame_interval, target_frames, live_render=False
):
    """无界面主循环: 每完成一帧向 stdout 输出一行 JSONL。"""
    completed = 0
    detect_ms = []
    first_done = None
    last_done = None
    if not live_render:
        left, right = rig.render(model, data)
    try:
        while True:
            frame_start = time.perf_counter()
            if live_render:
                left, right = rig.render(model, data)
            if not detector.submit(left, right):
                time.sleep(0.001)
            for record in detector.completed():
                if target_frames and completed >= target_frames:
                    break
                frame_id, payload, submit_time, start_time, done_time = record
                print(
                    format_result_line(
                        frame_id, payload, submit_time, start_time, done_time
                    ),
                    flush=True,
                )
                completed += 1
                detect_ms.append((done_time - start_time) * 1000.0)
                if first_done is None:
                    first_done = done_time
                last_done = done_time
            if target_frames and completed >= target_frames:
                break
            if frame_interval > 0:
                elapsed = time.perf_counter() - frame_start
                if elapsed < frame_interval:
                    time.sleep(frame_interval - elapsed)
    except KeyboardInterrupt:
        pass
    finally:
        _print_headless_summary(completed, detect_ms, first_done, last_done)


def _print_headless_summary(completed, detect_ms, first_done, last_done):
    if completed == 0:
        print(
            "[headless] frames=0 avg_detect_fps=0.00 "
            "mean_detect_ms=0.00 median_detect_ms=0.00",
            file=sys.stderr,
            flush=True,
        )
        return
    span = last_done - first_done if completed > 1 else 0.0
    fps = (completed - 1) / span if span > 0 else 0.0
    mean_ms = statistics.fmean(detect_ms)
    median_ms = statistics.median(detect_ms)
    print(
        f"[headless] frames={completed} avg_detect_fps={fps:.2f} "
        f"mean_detect_ms={mean_ms:.2f} median_detect_ms={median_ms:.2f}",
        file=sys.stderr,
        flush=True,
    )


def main():
    args = parse_args()
    headless, target_fps, workers = resolve_runtime_options(args)

    with open(vr.CAMERA_CONFIG_PATH, "r", encoding="utf-8") as f:
        camera_config = json.load(f)
    rig = vr.StereoRig(camera_config)
    seed = args.seed
    model, data = build_scene(seed, camera_config)
    frame_interval = 1.0 / target_fps if target_fps > 0 else 0.0
    all_cpus = tuple(sorted(os.sched_getaffinity(0)))

    detector = MultiProcessDetector(
        camera_config,
        rig.height,
        rig.width,
        workers=workers,
        ordered=not headless,
        worker_cpus=all_cpus if headless else None,
    )
    try:
        if headless:
            run_headless(
                rig,
                model,
                data,
                detector,
                frame_interval,
                args.frames,
                live_render=args.live_render,
            )
            return

        while True:
            frame_start = time.time()
            left, right = rig.render(model, data)
            detections = detector.latest()
            detector.submit(left, right)
            left_view = render_view(
                left, detections, rig, rig.left_position, use_mask=True
            )
            right_view = render_view(
                right, detections, rig, rig.right_position, use_mask=False
            )

            title = f"seed={seed} det={len(detections)}"
            cv2.imshow(LEFT_WINDOW, left_view)
            cv2.imshow(RIGHT_WINDOW, right_view)
            cv2.setWindowTitle(LEFT_WINDOW, f"Left Camera | {title}")
            cv2.setWindowTitle(RIGHT_WINDOW, f"Right Camera | {title}")

            frame_time = time.time() - frame_start
            fps = 1.0 / frame_time if frame_time > 0 else 0.0
            print(
                f"[seed {seed}] fps={fps:.1f} detections={len(detections)}",
                flush=True,
            )

            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q"), ord("Q")):
                break
            if key in (ord("n"), ord("N")):
                seed = int(np.random.default_rng().integers(0, 1_000_000))
                print(f"new layout seed: {seed}", flush=True)
                model, data = build_scene(seed, camera_config)
                detector.clear()
                continue

            elapsed = time.time() - frame_start
            if elapsed < frame_interval:
                time.sleep(frame_interval - elapsed)
    finally:
        detector.close()
        rig.close()
        if not headless:
            cv2.destroyAllWindows()