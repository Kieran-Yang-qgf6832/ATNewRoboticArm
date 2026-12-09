"""MuJoCo 仿真与双目检测联调 UI。

单进程共享同一份 model/data: MuJoCo viewer 负责拖动物块, OpenCV 窗口显示
左右目检测框与位姿轴。两个检测子进程轮流处理帧, 主循环保持 30 FPS 渲染。
允许任意 3D 拖动, 但非水平姿态会显示告警。
"+/=" 和 "-": 增减 big 数量; "[/]": 增减 sky 数量; 数量变化会按同一 seed 重建场景。
"""

import argparse
import json
import time

import cv2
import mujoco
import mujoco.viewer
import numpy as np

from usb_view import scene
from usb_view import vision as vr
from usb_view.constants import SETTLE_STEPS
from usb_view.detection_ui import (
    MultiProcessDetector,
    adaptive_worker_count,
    render_cube_view,
    render_view,
)

TARGET_FPS = 30.0
HORIZONTAL_TILT_DEG = 5.0
LEFT_3D_WINDOW = "Left 3D View"
RIGHT_3D_WINDOW = "Right 3D View"


def build_scene(seed, camera_config, big_count, sky_count, stack_offset, stack_yaw_jitter):
    xml = scene.build_xml(
        np.random.default_rng(seed),
        textured=True,
        camera_config=camera_config,
        big_count=big_count,
        sky_count=sky_count,
        stack_offset=stack_offset,
        stack_yaw_jitter=stack_yaw_jitter,
    )
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=SETTLE_STEPS)
    return model, data


def max_big_tilt_deg(model, data):
    """大块姿态相对水平的最大倾角(度)。"""
    worst = 0.0
    for body_id in range(model.nbody):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
        if not name or not name.startswith("big_"):
            continue
        rotation = data.xmat[body_id].reshape(3, 3)
        tilt = float(np.degrees(np.arccos(np.clip(rotation[2, 2], -1.0, 1.0))))
        worst = max(worst, tilt)
    return worst


def draw_status(canvas, lines, warning):
    canvas = canvas.copy()
    cv2.rectangle(canvas, (0, 0), (canvas.shape[1], 64), (0, 0, 0), -1)
    color = (0, 0, 255) if warning else (0, 255, 0)
    for index, line in enumerate(lines):
        cv2.putText(
            canvas,
            line,
            (8, 16 + index * 15),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.45,
            color,
            1,
            cv2.LINE_AA,
        )
    return canvas


def layout_windows(rig):
    """四窗口 2x2 网格: 上排相机图, 下排白底立方体视图。"""
    margin = 10
    gap = 10
    top = 40
    second_row = top + rig.height + 32
    positions = (
        ("Left Camera", margin, top),
        ("Right Camera", margin + rig.width + gap, top),
        (LEFT_3D_WINDOW, margin, second_row),
        (RIGHT_3D_WINDOW, margin + rig.width + gap, second_row),
    )
    for name, x, y in positions:
        cv2.moveWindow(name, x, y)


def parse_args():
    parser = argparse.ArgumentParser(description="MuJoCo 仿真 + 双目检测联调 UI")
    parser.add_argument("--seed", type=int, default=42, help="初始布局 seed")
    parser.add_argument("--big-count", type=int, default=4, help="初始大地块数量")
    parser.add_argument("--sky-count", type=int, default=2, help="初始天空块数量")
    parser.add_argument("--stack-offset", type=float, default=0.0, help="上层大块单轴偏移(m)")
    parser.add_argument("--stack-yaw-deg", type=float, default=0.0, help="上层大块 yaw 差(deg)")
    parser.add_argument("--fps", type=float, default=TARGET_FPS, help="检测目标帧率")
    parser.add_argument("--run", action="store_true", help="启动后继续仿真, 默认暂停")
    return parser.parse_args()


def main():
    args = parse_args()
    with open(vr.CAMERA_CONFIG_PATH, "r", encoding="utf-8") as f:
        camera_config = json.load(f)
    rig = vr.StereoRig(camera_config)
    yaw_jitter = float(np.deg2rad(args.stack_yaw_deg))
    big_count = max(0, int(args.big_count))
    sky_count = max(0, int(args.sky_count))
    frame_interval = 1.0 / max(1.0, args.fps)
    windows_placed = False
    detector = None

    while True:
        target_workers = adaptive_worker_count(big_count, sky_count)
        if detector is None or detector.workers != target_workers:
            if detector is not None:
                detector.close()
            detector = MultiProcessDetector(
                camera_config, rig.height, rig.width, workers=target_workers
            )
        model, data = build_scene(
            args.seed,
            camera_config,
            big_count,
            sky_count,
            args.stack_offset,
            yaw_jitter,
        )
        paused = [not args.run]
        sim_steps = max(1, int(round(frame_interval / model.opt.timestep)))
        rebuild = False
        quit_app = False

        def on_key(keycode):
            if keycode == ord("R"):
                mujoco.mj_resetData(model, data)
                mujoco.mj_forward(model, data)
                paused[0] = True
            elif keycode in (ord(" "), ord("P")):
                paused[0] = not paused[0]

        detector.clear()
        with mujoco.viewer.launch_passive(model, data, key_callback=on_key) as viewer:
            while viewer.is_running():
                frame_start = time.time()
                if not paused[0]:
                    mujoco.mj_step(model, data, nstep=sim_steps)

                left, right = rig.render(model, data)
                detections = detector.latest()
                detector.submit(left, right)
                tilt = max_big_tilt_deg(model, data)
                warning = tilt > HORIZONTAL_TILT_DEG
                status = [
                    f"seed={args.seed} big={big_count} sky={sky_count} "
                    f"det={len(detections)} {'PAUSED' if paused[0] else 'RUNNING'}",
                    (
                        "WARNING: non-horizontal drag, pose not guaranteed "
                        f"(tilt={tilt:.1f} deg)"
                        if warning
                        else f"horizontal assumption ok (tilt={tilt:.1f} deg)"
                    ),
                    "+/- big, [/] sky, Space=Pause, R=Reset, Q=Quit",
                ]

                left_view = draw_status(
                    render_view(left, detections, rig, rig.left_position, use_mask=True),
                    status,
                    warning,
                )
                right_view = draw_status(
                    render_view(right, detections, rig, rig.right_position, use_mask=False),
                    status,
                    warning,
                )
                left_cube_view = render_cube_view(detections, rig, rig.left_position)
                right_cube_view = render_cube_view(detections, rig, rig.right_position)
                cv2.imshow("Left Camera", left_view)
                cv2.imshow("Right Camera", right_view)
                cv2.imshow(LEFT_3D_WINDOW, left_cube_view)
                cv2.imshow(RIGHT_3D_WINDOW, right_cube_view)
                cv2.setWindowTitle("Left Camera", "Left Camera | Ctrl/Shift drag in MuJoCo viewer")
                cv2.setWindowTitle("Right Camera", "Right Camera | +/− big, [/] sky")
                cv2.setWindowTitle(
                    LEFT_3D_WINDOW,
                    f"Left 3D View | seed={args.seed} det={len(detections)}",
                )
                cv2.setWindowTitle(
                    RIGHT_3D_WINDOW,
                    f"Right 3D View | seed={args.seed} det={len(detections)}",
                )
                if not windows_placed:
                    layout_windows(rig)
                    windows_placed = True

                viewer.sync()
                key = cv2.waitKey(1) & 0xFF
                if key in (27, ord("q"), ord("Q")):
                    quit_app = True
                    break
                if key in (ord("+"), ord("=")):
                    big_count += 1
                    rebuild = True
                    break
                if key == ord("-"):
                    big_count = max(0, big_count - 1)
                    rebuild = True
                    break
                if key == ord("["):
                    sky_count = max(0, sky_count - 1)
                    rebuild = True
                    break
                if key == ord("]"):
                    sky_count += 1
                    rebuild = True
                    break

                elapsed = time.time() - frame_start
                if elapsed < frame_interval:
                    time.sleep(frame_interval - elapsed)

        if quit_app or not rebuild:
            break

    if detector is not None:
        detector.close()
    rig.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
