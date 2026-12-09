"""白底立方体框渲染与 headless 检测测试。"""

import json
import time

import numpy as np

from usb_view import vision as vr
from usb_view.detection_ui import (
    BIG_BOX_COLOR,
    SKY_BOX_COLOR,
    MultiProcessDetector,
    ViewDetection,
    adaptive_worker_count,
    build_scene,
    format_result_line,
    parse_args,
    render_cube_view,
    resolve_runtime_options,
)


def test_render_cube_view_white_background_and_colors():
    config = vr.load_camera_config()
    rig = vr.StereoRig(config)
    detections = [
        ViewDetection(
            "big", [0.15, -0.1, 0.175], [1, 0, 0, 0], [0.35, 0.35, 0.35], (0, 0, 1, 1)
        ),
        ViewDetection(
            "sky", [-0.15, 0.12, 0.1], [1, 0, 0, 0], [0.2, 0.2, 0.2], (0, 0, 1, 1)
        ),
    ]
    canvas = render_cube_view(detections, rig, rig.left_position)
    assert canvas.shape == (rig.height, rig.width, 3)
    assert tuple(canvas[0, 0]) == (255, 255, 255)
    assert np.any(np.all(canvas == BIG_BOX_COLOR, axis=2))
    assert np.any(np.all(canvas == SKY_BOX_COLOR, axis=2))


def test_render_cube_view_empty_is_white():
    config = vr.load_camera_config()
    rig = vr.StereoRig(config)
    canvas = render_cube_view([], rig, rig.left_position)
    assert np.all(canvas == 255)


def test_headless_runtime_defaults():
    args = parse_args(["--headless"])
    headless, fps, workers = resolve_runtime_options(args)
    assert headless is True
    assert fps == 40.0
    assert workers == 4


def test_ui_runtime_defaults():
    args = parse_args([])
    headless, fps, workers = resolve_runtime_options(args)
    assert headless is False
    assert fps == 30.0
    assert workers == 3


def test_headless_overrides():
    args = parse_args(
        ["--headless", "--fps", "0", "--workers", "2", "--frames", "10"]
    )
    headless, fps, workers = resolve_runtime_options(args)
    assert headless is True
    assert fps == 0.0
    assert workers == 2
    assert args.frames == 10


def test_format_result_line_schema():
    payload = [
        (
            "big",
            [0.1, -0.2, 0.3],
            [1.0, 0.0, 0.0, 0.0],
            [0.35, 0.35, 0.35],
            (0, 0, 2, 2),
        )
    ]
    line = format_result_line(7, payload, 1.0, 1.01, 1.06)
    record = json.loads(line)
    assert record["frame_id"] == 7
    assert record["detect_ms"] == 50.0
    assert record["detections"] == [
        {
            "category": "big",
            "position": [0.1, -0.2, 0.3],
            "quaternion": [1.0, 0.0, 0.0, 0.0],
            "size": [0.35, 0.35, 0.35],
        }
    ]


def _detection_snapshot(det):
    return (
        det.category,
        tuple(float(v) for v in det.position),
        tuple(float(v) for v in det.quaternion),
        tuple(float(v) for v in det.size),
    )


def test_headless_pipeline_matches_direct_recognize():
    config = vr.load_camera_config()
    rig = vr.StereoRig(config)
    model, data = build_scene(42, config)
    left, right = rig.render(model, data)
    baseline, _, _ = vr.recognize(None, None, rig, images=(left.copy(), right.copy()))
    detector = MultiProcessDetector(
        config, rig.height, rig.width, workers=1, ordered=False
    )
    records = []
    try:
        assert detector.submit(left, right)
        deadline = time.time() + 30.0
        while time.time() < deadline and not records:
            records = detector.completed()
            time.sleep(0.02)
    finally:
        detector.close()
        rig.close()

    assert len(records) == 1
    frame_id, payload, _submit_time, start_time, done_time = records[0]
    assert frame_id == 1
    assert done_time >= start_time
    assert len(payload) == len(baseline)

    direct = sorted(
        (_detection_snapshot(det) for det in baseline),
        key=lambda item: (item[0], item[1]),
    )
    streamed = sorted(
        (
            (
                category,
                tuple(float(v) for v in position),
                tuple(float(v) for v in quaternion),
                tuple(float(v) for v in size),
            )
            for category, position, quaternion, size, _bbox in payload
        ),
        key=lambda item: (item[0], item[1]),
    )
    assert [item[0] for item in streamed] == [item[0] for item in direct]
    for actual, expected in zip(streamed, direct):
        assert np.allclose(actual[1], expected[1], atol=1e-6)
        assert np.allclose(actual[2], expected[2], atol=1e-6)
        assert np.allclose(actual[3], expected[3], atol=1e-6)

def test_adaptive_worker_count_by_scene_size():
    assert adaptive_worker_count(1, 1) == 2
    assert adaptive_worker_count(2, 1) == 3
    assert adaptive_worker_count(4, 2) == 3
    assert adaptive_worker_count(6, 3) == 4
    assert adaptive_worker_count(10, 5) == 4
