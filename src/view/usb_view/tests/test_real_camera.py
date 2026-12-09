"""实机配置、标定加载与几何转换单元测试。"""

import time

import numpy as np
import pytest

from usb_view.detection_ui import MultiProcessDetector
from usb_view.real_camera import (
    StereoCalibration,
    build_detection_params,
    build_rig_config,
    load_real_config,
    validate_real_config,
)
from usb_view.real_ui import parse_args, resolve_runtime_options
from usb_view.vision import StereoRig, load_camera_config
from usb_view.vision.stereo import color_masks


def _calibration_payload(width=640, height=480):
    return {
        "image_size": [width, height],
        "left": {
            "K": [[500, 0, 320], [0, 500, 240], [0, 0, 1]],
            "D": [0, 0, 0, 0, 0],
        },
        "right": {
            "K": [[500, 0, 320], [0, 500, 240], [0, 0, 1]],
            "D": [0, 0, 0, 0, 0],
        },
        "stereo": {
            "R": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
            "T": [-0.06, 0, 0],
            "R1": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
            "R2": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
            "P1": [[500, 0, 320, 0], [0, 500, 240, 0], [0, 0, 1, 0]],
            "P2": [[500, 0, 320, -30], [0, 500, 240, 0], [0, 0, 1, 0]],
        },
    }


def _real_config():
    return {
        "left_device": "/dev/video4",
        "right_device": "/dev/video6",
        "width": 640,
        "height": 480,
        "fps": 30,
        "fourcc": "YUYV",
        "calibration_path": "config/stereo_calibration.json",
        "T_world_cam": [
            [1, 0, 0, 0],
            [0, -1, 0, 0],
            [0, 0, -1, 1.75],
            [0, 0, 0, 1],
        ],
    }


def test_real_config_file_loads():
    config = load_real_config("config/camera_real.json")
    assert config["width"] == 640
    assert config["height"] == 480
    assert config["fourcc"] == "YUYV"
    validate_real_config(config)


def test_real_config_rejects_bad_device():
    config = _real_config()
    config["left_device"] = ""
    with pytest.raises(ValueError):
        validate_real_config(config)


def test_calibration_builds_rig_and_geometry():
    calibration = StereoCalibration(_calibration_payload(), (640, 480))
    assert calibration.fx == pytest.approx(500.0)
    assert calibration.fy == pytest.approx(500.0)
    assert calibration.cx == pytest.approx(320.0)
    assert calibration.cy == pytest.approx(240.0)
    assert calibration.baseline == pytest.approx(0.06)

    rig_config = build_rig_config(_real_config(), calibration)
    assert rig_config["fx"] == pytest.approx(500.0)
    assert rig_config["baseline"] == pytest.approx(0.06)
    rig = StereoRig(rig_config)
    assert np.allclose(rig.rotation, np.eye(3), atol=1e-9)
    assert np.allclose(rig.left_position, [0.0, 0.0, 1.75], atol=1e-9)
    assert np.allclose(rig.right_position, [0.06, 0.0, 1.75], atol=1e-9)

    disparity = np.full((480, 640), 60.0, dtype=np.float32)
    point = rig.depth_to_world(disparity, np.array([240]), np.array([320]))
    assert np.allclose(point, [[0.0, 0.0, 1.25]], atol=1e-9)


def test_calibration_rectify_identity_maps():
    calibration = StereoCalibration(_calibration_payload(), (640, 480))
    left = np.tile(np.arange(640, dtype=np.uint8), (480, 1))
    right = left.copy()
    left_out, right_out = calibration.rectify(left, right)
    assert left_out.shape == left.shape
    assert right_out.shape == right.shape
    assert np.allclose(left_out, left)


def test_calibration_rejects_resolution_mismatch():
    with pytest.raises(ValueError, match="分辨率"):
        StereoCalibration(_calibration_payload(800, 600), (640, 480))


def test_calibration_rejects_missing_distortion():
    payload = _calibration_payload()
    payload["left"].pop("D")
    with pytest.raises(ValueError, match="left.D"):
        StereoCalibration(payload, (640, 480))


def test_build_rig_config_requires_T_world_cam():
    calibration = StereoCalibration(_calibration_payload(), (640, 480))
    config = _real_config()
    config["T_world_cam"] = None
    with pytest.raises(ValueError, match="T_world_cam"):
        build_rig_config(config, calibration)


def test_build_detection_params_defaults_and_override():
    params = build_detection_params(_real_config())
    assert params["sgbm"] == {"num_disparities": 80, "block_size": 5}
    assert len(params["color"]["red_ranges"]) == 2
    assert len(params["color"]["blue_ranges"]) == 1

    config = _real_config()
    config["sgbm"] = {"num_disparities": 128, "block_size": 7}
    config["color"] = {
        "red_ranges": [[[0, 100, 60], [8, 255, 255]]],
        "blue_ranges": [[[110, 90, 50], [130, 255, 255]]],
    }
    params = build_detection_params(config)
    assert params["sgbm"] == {"num_disparities": 128, "block_size": 7}
    assert params["color"]["red_ranges"] == (((0, 100, 60), (8, 255, 255)),)


def test_build_detection_params_rejects_bad_sgbm():
    config = _real_config()
    config["sgbm"] = {"num_disparities": 90, "block_size": 4}
    with pytest.raises(ValueError, match="num_disparities"):
        build_detection_params(config)


def test_color_masks_custom_ranges():
    image = np.zeros((40, 40, 3), dtype=np.uint8)
    image[10:30, 10:30] = (255, 0, 0)
    red_default, _blue = color_masks(image)
    assert int(red_default.sum()) > 0
    red_custom, _blue = color_masks(
        image, red_ranges=(((50, 0, 0), (60, 255, 255)),)
    )
    assert int(red_custom.sum()) == 0


def test_stereo_rig_explicit_intrinsics_uses_fy():
    config = {
        "image_width": 640,
        "image_height": 480,
        "baseline": 0.06,
        "fx": 500.0,
        "fy": 400.0,
        "cx": 320.0,
        "cy": 240.0,
        "position": [0.0, 0.0, 1.75],
        "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0],
    }
    rig = StereoRig(config)
    assert rig.f == pytest.approx(500.0)
    assert rig.fy == pytest.approx(400.0)
    disparity = np.full((480, 640), 60.0, dtype=np.float32)
    point = rig.depth_to_world(disparity, np.array([140]), np.array([320]))
    assert np.allclose(point, [[-0.03, 0.125, 1.25]], atol=1e-9)


def test_real_ui_parse_args_defaults():
    args = parse_args(["--headless"])
    fps, workers = resolve_runtime_options(args)
    assert args.headless is True
    assert fps == 30.0
    assert workers == 4

    args = parse_args([])
    fps, workers = resolve_runtime_options(args)
    assert args.preview is False
    assert fps == 30.0
    assert workers == 3


def test_real_ui_parse_args_preview_conflict():
    with pytest.raises(SystemExit):
        parse_args(["--preview", "--headless"])

def test_multiprocess_detector_accepts_detect_params():
    camera_config = load_camera_config()
    rig = StereoRig(camera_config)
    detector = MultiProcessDetector(
        camera_config,
        rig.height,
        rig.width,
        workers=1,
        ordered=False,
        detect_params=build_detection_params(_real_config()),
    )
    blank = np.zeros((rig.height, rig.width, 3), dtype=np.uint8)
    records = []
    try:
        assert detector.submit(blank, blank)
        deadline = time.time() + 30.0
        while time.time() < deadline and not records:
            records = detector.completed()
            time.sleep(0.02)
    finally:
        detector.close()
    assert len(records) == 1
    assert records[0][1] == []