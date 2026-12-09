"""实时双目检测: 默认双窗口 UI, --headless 为无界面 JSONL 模式。

UI 模式显示 Left Camera / Right Camera 两个窗口, 主循环按 30 FPS 渲染,
两个检测子进程轮流处理帧, 结果经队列回传。
headless 模式不创建任何窗口, 主循环按 40 FPS 采集并提交, 每完成一帧向
stdout 输出一行 JSONL, 默认四个检测子进程。

对外保持原 `usb_view.detection_ui` 模块的全部公开符号, 内部按
runtime / render / cli 三块拆分。
"""

import os
import sys

if (
    "--headless" in sys.argv
    and not os.environ.get("DISPLAY")
    and "MUJOCO_GL" not in os.environ
):
    os.environ["MUJOCO_GL"] = "egl"

from usb_view.detection_ui.cli import (
    HEADLESS_TARGET_FPS,
    LEFT_WINDOW,
    RIGHT_WINDOW,
    TARGET_FPS,
    _print_headless_summary,
    build_scene,
    format_result_line,
    main,
    parse_args,
    resolve_runtime_options,
    run_headless,
)
from usb_view.detection_ui.render import (
    BACKGROUND_COLOR,
    BIG_BOX_COLOR,
    CUBE_ALPHA,
    CUBE_FACES,
    SKY_BOX_COLOR,
    draw_detection,
    draw_pose_axes,
    fill_polygon_alpha,
    project_box,
    project_cube,
    project_point,
    render_cube_view,
    render_view,
)
from usb_view.detection_ui.runtime import (
    ADAPTIVE_MAX_WORKERS,
    DETECT_THREADS,
    DETECT_WORKERS,
    HEADLESS_DETECT_WORKERS,
    MultiProcessDetector,
    ViewDetection,
    _detector_worker,
    _preferred_cpus,
    adaptive_worker_count,
)