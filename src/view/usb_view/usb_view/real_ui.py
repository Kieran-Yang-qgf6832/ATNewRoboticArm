"""实机双目检测入口: 四窗口 UI、预览模式与 headless JSONL。"""

import argparse
import sys
import time

import cv2
import numpy as np

from usb_view.config import REAL_CAMERA_CONFIG_PATH
from usb_view.detection_ui.cli import _print_headless_summary, format_result_line
from usb_view.detection_ui.render import render_cube_view, render_view
from usb_view.detection_ui.runtime import (
    DETECT_WORKERS,
    HEADLESS_DETECT_WORKERS,
    MultiProcessDetector,
)
from usb_view.real_camera import (
    DEFAULT_CALIBRATION_PATH,
    RealStereoCapture,
    build_detection_params,
    build_rig_config,
    load_real_config,
    load_stereo_calibration,
    resolve_project_path,
)
from usb_view.vision import StereoRig

TARGET_FPS = 30.0
HEADLESS_TARGET_FPS = 30.0
LEFT_WINDOW = "Left Camera"
RIGHT_WINDOW = "Right Camera"
LEFT_3D_WINDOW = "Left 3D View"
RIGHT_3D_WINDOW = "Right 3D View"


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description="实机双目检测: 默认四窗口 UI, --preview 预览, --headless JSONL"
    )
    parser.add_argument(
        "--config", default=str(REAL_CAMERA_CONFIG_PATH), help="实机配置文件路径"
    )
    parser.add_argument(
        "--calibration", default="", help="标定 JSON 路径, 默认取配置字段"
    )
    parser.add_argument("--preview", action="store_true", help="只显示左右相机原始画面")
    parser.add_argument("--headless", action="store_true", help="无界面 JSONL 模式")
    parser.add_argument("--frames", type=int, default=0, help="headless 完成帧数, 0 无限")
    parser.add_argument("--fps", type=float, default=None, help="目标帧率, 0 不限速")
    parser.add_argument("--workers", type=int, default=None, help="检测子进程数")
    parser.add_argument("--left-device", default="", help="覆盖左目设备路径")
    parser.add_argument("--right-device", default="", help="覆盖右目设备路径")
    args = parser.parse_args(argv)
    if args.preview and args.headless:
        parser.error("--preview 与 --headless 不能同时使用")
    if args.frames < 0:
        parser.error("--frames 必须 >= 0")
    if args.frames and not args.headless:
        parser.error("--frames 仅在 --headless 模式下有效")
    if args.workers is not None and args.workers < 1:
        parser.error("--workers 必须 >= 1")
    if args.fps is not None and args.fps < 0:
        parser.error("--fps 必须 >= 0")
    return args


def resolve_runtime_options(args):
    if args.preview:
        default_fps = TARGET_FPS
        default_workers = DETECT_WORKERS
    elif args.headless:
        default_fps = HEADLESS_TARGET_FPS
        default_workers = HEADLESS_DETECT_WORKERS
    else:
        default_fps = TARGET_FPS
        default_workers = DETECT_WORKERS
    fps = args.fps if args.fps is not None else default_fps
    workers = args.workers if args.workers is not None else default_workers
    return float(fps), int(workers)


def _load_config(args):
    path = resolve_project_path(args.config)
    config = load_real_config(path)
    if args.left_device:
        config["left_device"] = args.left_device
    if args.right_device:
        config["right_device"] = args.right_device
    return config


def _status_text(status):
    parts = []
    for key, label in (("left", "L"), ("right", "R")):
        item = status[key]
        if item["online"]:
            parts.append(f"{label}=LIVE {item['fps']:.1f}fps")
        else:
            parts.append(f"{label}=OFFLINE")
    return "  ".join(parts)


def _has_offline(status):
    return not (status["left"]["online"] and status["right"]["online"])


def draw_status(canvas, lines, warning):
    canvas = canvas.copy()
    cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 52), (0, 0, 0), -1)
    color = (0, 0, 255) if warning else (0, 255, 0)
    for index, line in enumerate(lines):
        cv2.putText(
            canvas,
            line,
            (8, 17 + index * 16),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            color,
            1,
            cv2.LINE_AA,
        )
    return canvas


def layout_windows(rig):
    margin = 10
    gap = 10
    top = 40
    second_row = top + rig.height + 32
    positions = (
        (LEFT_WINDOW, margin, top),
        (RIGHT_WINDOW, margin + rig.width + gap, top),
        (LEFT_3D_WINDOW, margin, second_row),
        (RIGHT_3D_WINDOW, margin + rig.width + gap, second_row),
    )
    for name, x, y in positions:
        cv2.moveWindow(name, x, y)


def _sleep_to_target(frame_start, frame_interval):
    if frame_interval > 0:
        elapsed = time.perf_counter() - frame_start
        if elapsed < frame_interval:
            time.sleep(frame_interval - elapsed)


def run_preview(capture, target_fps):
    frame_interval = 1.0 / target_fps if target_fps > 0 else 0.0
    left_image = None
    right_image = None
    status = capture.status()
    windows_placed = False
    while True:
        frame_start = time.perf_counter()
        pair = capture.latest_new_pair()
        if pair is not None:
            left, right, _left_stamp, _right_stamp = pair
            left_image = cv2.cvtColor(left, cv2.COLOR_RGB2BGR)
            right_image = cv2.cvtColor(right, cv2.COLOR_RGB2BGR)
        status = capture.status()
        lines = [
            f"PREVIEW  {_status_text(status)}",
            "Q/ESC quit | 按 ./start.sh --real 进入检测模式",
        ]
        if left_image is not None and right_image is not None:
            cv2.imshow(
                LEFT_WINDOW,
                draw_status(left_image, lines, _has_offline(status)),
            )
            cv2.imshow(
                RIGHT_WINDOW,
                draw_status(right_image, lines, _has_offline(status)),
            )
            cv2.setWindowTitle(
                LEFT_WINDOW, f"Left Camera | PREVIEW | {_status_text(status)}"
            )
            cv2.setWindowTitle(
                RIGHT_WINDOW, f"Right Camera | PREVIEW | {_status_text(status)}"
            )
        else:
            blank = np.zeros(
                (capture.left.height, capture.left.width, 3), dtype=np.uint8
            )
            cv2.imshow(LEFT_WINDOW, draw_status(blank, lines, True))
            cv2.imshow(RIGHT_WINDOW, draw_status(blank, lines, True))
        if not windows_placed:
            width = left_image.shape[1] if left_image is not None else capture.left.width
            cv2.moveWindow(LEFT_WINDOW, 10, 40)
            cv2.moveWindow(RIGHT_WINDOW, 20 + width, 40)
            windows_placed = True
        key = cv2.waitKey(1) & 0xFF
        if key in (27, ord("q"), ord("Q")):
            break
        _sleep_to_target(frame_start, frame_interval)
    cv2.destroyAllWindows()


def run_detection_ui(capture, calibration, rig, detector, target_fps):
    frame_interval = 1.0 / target_fps if target_fps > 0 else 0.0
    left_image = None
    right_image = None
    detections = []
    last_skew_ms = 0.0
    windows_placed = False
    frame_times = []
    while True:
        frame_start = time.perf_counter()
        pair = capture.latest_new_pair()
        if pair is not None:
            raw_left, raw_right, left_stamp, right_stamp = pair
            last_skew_ms = abs(left_stamp - right_stamp) * 1000.0
            left_image, right_image = calibration.rectify(raw_left, raw_right)
            detector.submit(left_image, right_image)
        detections = detector.latest()
        status = capture.status()
        frame_times.append(time.perf_counter())
        if len(frame_times) > 30:
            del frame_times[:-30]
        display_fps = 0.0
        if len(frame_times) > 1:
            span = frame_times[-1] - frame_times[0]
            display_fps = (len(frame_times) - 1) / span if span > 1e-6 else 0.0
        lines = [
            f"fps={display_fps:.1f} det={len(detections)} skew={last_skew_ms:.1f}ms",
            f"{_status_text(status)}",
            "Q/ESC quit",
        ]
        warning = _has_offline(status)
        height, width = rig.height, rig.width
        if left_image is None:
            left_image = np.zeros((height, width, 3), dtype=np.uint8)
            right_image = np.zeros((height, width, 3), dtype=np.uint8)
        left_view = draw_status(
            render_view(left_image, detections, rig, rig.left_position, use_mask=True),
            lines,
            warning,
        )
        right_view = draw_status(
            render_view(right_image, detections, rig, rig.right_position, use_mask=False),
            lines,
            warning,
        )
        cv2.imshow(LEFT_WINDOW, left_view)
        cv2.imshow(RIGHT_WINDOW, right_view)
        cv2.imshow(
            LEFT_3D_WINDOW,
            render_cube_view(detections, rig, rig.left_position),
        )
        cv2.imshow(
            RIGHT_3D_WINDOW,
            render_cube_view(detections, rig, rig.right_position),
        )
        cv2.setWindowTitle(
            LEFT_WINDOW,
            f"Left Camera | fps={display_fps:.1f} det={len(detections)} | "
            f"{_status_text(status)}",
        )
        cv2.setWindowTitle(
            RIGHT_WINDOW,
            f"Right Camera | fps={display_fps:.1f} det={len(detections)} | "
            f"{_status_text(status)}",
        )
        cv2.setWindowTitle(
            LEFT_3D_WINDOW, f"Left 3D View | det={len(detections)}"
        )
        cv2.setWindowTitle(
            RIGHT_3D_WINDOW, f"Right 3D View | det={len(detections)}"
        )
        if not windows_placed:
            layout_windows(rig)
            windows_placed = True
        key = cv2.waitKey(1) & 0xFF
        if key in (27, ord("q"), ord("Q")):
            break
        _sleep_to_target(frame_start, frame_interval)
    cv2.destroyAllWindows()


def run_headless(capture, calibration, detector, target_fps, target_frames):
    frame_interval = 1.0 / target_fps if target_fps > 0 else 0.0
    completed = 0
    detect_ms = []
    first_done = None
    last_done = None
    try:
        while True:
            frame_start = time.perf_counter()
            pair = capture.latest_new_pair()
            if pair is not None:
                raw_left, raw_right, _left_stamp, _right_stamp = pair
                left, right = calibration.rectify(raw_left, raw_right)
                detector.submit(left, right)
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
            _sleep_to_target(frame_start, frame_interval)
    except KeyboardInterrupt:
        pass
    finally:
        _print_headless_summary(completed, detect_ms, first_done, last_done)


def main(argv=None):
    args = parse_args(argv)
    try:
        _run(args)
    except (ValueError, FileNotFoundError, RuntimeError) as exc:
        print(f"[real] {exc}", file=sys.stderr)
        raise SystemExit(1)


def _run(args):
    config = _load_config(args)
    target_fps, workers = resolve_runtime_options(args)
    capture = RealStereoCapture(config)
    try:
        capture.start()
        if args.preview:
            run_preview(capture, target_fps)
            return
        calibration_path = args.calibration or config.get(
            "calibration_path", DEFAULT_CALIBRATION_PATH
        )
        calibration = load_stereo_calibration(
            calibration_path, (int(config["width"]), int(config["height"]))
        )
        rig_config = build_rig_config(config, calibration)
        detect_params = build_detection_params(config)
        rig = StereoRig(rig_config)
        detector = MultiProcessDetector(
            rig_config,
            int(config["height"]),
            int(config["width"]),
            workers=workers,
            ordered=not args.headless,
            detect_params=detect_params,
        )
        try:
            if args.headless:
                run_headless(capture, calibration, detector, target_fps, args.frames)
            else:
                run_detection_ui(
                    capture, calibration, rig, detector, target_fps
                )
        finally:
            detector.close()
            rig.close()
    finally:
        capture.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()