"""单场景识别冒烟测试。"""

import mujoco
import numpy as np
import pytest

from usb_view import geometry
from usb_view import scene
from usb_view import vision as vr
from usb_view.vision import candidates as candidates_module
from usb_view.vision import detection as detection_module
from usb_view.vision import pipeline as pipeline_module


def _sky_face_points(center, half=0.1):
    """生成朝向相机（-x 侧）的竖直面点云。"""
    yy, zz = np.meshgrid(
        np.linspace(-half, half, 22), np.linspace(-half, half, 22)
    )
    return np.column_stack(
        [
            np.full(yy.size, center[0] - half),
            center[1] + yy.ravel(),
            center[2] + zz.ravel(),
        ]
    )


def _sky_face_rig(center):
    camera = np.array([0.0, center[1], 0.55])
    rotation = geometry.look_at_rotation(camera, np.asarray(center, dtype=float))
    return vr.StereoRig(
        {
            "image_width": 800,
            "image_height": 462,
            "baseline": 0.0,
            "fx": 231.0,
            "fy": 231.0,
            "cx": 400.0,
            "cy": 231.0,
            "quaternion_wxyz": geometry.matrix_to_quat_wxyz(rotation),
            "position": camera,
        }
    )


def _sky_face_pixels(points, rig):
    uv, _ = geometry.project_points(
        points, rig.rotation, rig.left_position,
        rig.cx, rig.cy, rig.f, rig.fy,
    )
    return np.round(uv[:, 0]).astype(np.int64), np.round(uv[:, 1]).astype(np.int64)


def _set_sky_zone(monkeypatch):
    monkeypatch.setattr(detection_module, "WORLD_XY_CENTER", np.array([0.75, 0.0]))
    monkeypatch.setattr(candidates_module, "WORLD_XY_CENTER", np.array([0.75, 0.0]))


def test_sky_height_uses_measured_z_on_ground(monkeypatch):
    _set_sky_zone(monkeypatch)
    center = np.array([0.75, 0.20, 0.10])
    rig = _sky_face_rig(center)
    points = _sky_face_points(center)
    xs, ys = _sky_face_pixels(points, rig)
    detection = vr.build_detection(
        points, np.zeros(len(points), dtype=bool), "sky", rig, ys, xs
    )
    assert detection is not None
    assert detection.position[2] == pytest.approx(0.10, abs=0.02)


def test_sky_height_uses_measured_z_at_tower_top(monkeypatch):
    _set_sky_zone(monkeypatch)
    center = np.array([0.75, 0.20, 0.80])
    rig = _sky_face_rig(center)
    points = _sky_face_points(center)
    xs, ys = _sky_face_pixels(points, rig)
    detection = vr.build_detection(
        points, np.zeros(len(points), dtype=bool), "sky", rig, ys, xs
    )
    assert detection is not None
    assert detection.position[2] == pytest.approx(0.80, abs=0.02)


def test_detect_red_sky_recovers_elevated_red_face(monkeypatch):
    _set_sky_zone(monkeypatch)
    center = np.array([0.75, 0.20, 0.80])
    rig = _sky_face_rig(center)
    points = _sky_face_points(center)
    xs, ys = _sky_face_pixels(points, rig)
    count = len(points)
    added = vr.detect_red_sky(
        [],
        np.arange(count, dtype=np.int64),
        set(),
        points,
        points,
        np.zeros(count, dtype=bool),
        ys,
        xs,
        [np.asarray([index], dtype=np.int64) for index in range(count)],
        rig,
    )
    assert len(added) == 1
    assert added[0].category == "sky"
    assert added[0].position[2] == pytest.approx(0.80, abs=0.02)


def test_stack_mode_skips_ground_only_paths_and_orders_sky_first(monkeypatch):
    calls = []

    monkeypatch.setattr(
        pipeline_module, "detect_red_sky",
        lambda *args, **kwargs: calls.append("sky") or [],
    )

    def fake_column_augment(*args, **kwargs):
        calls.append("big")
        return [], set()

    monkeypatch.setattr(pipeline_module, "column_augment", fake_column_augment)
    monkeypatch.setattr(
        pipeline_module, "monocular_sky_candidates",
        lambda *args, **kwargs: calls.append("monocular") or [],
    )
    monkeypatch.setattr(
        pipeline_module, "filter_big_near_sky",
        lambda detections, *args, **kwargs: calls.append("filter") or detections,
    )

    config = vr.load_camera_config()
    xml = scene.build_xml(
        np.random.default_rng(42), textured=True, camera_config=config
    )
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=3000)
    rig = vr.StereoRig(config)
    vr.recognize(model, data, rig, params={"stack_mode": True})
    assert calls[:2] == ["sky", "big"]
    assert "monocular" not in calls
    assert "filter" not in calls


def test_recognize_seed_42():
    config = vr.load_camera_config()
    xml = scene.build_xml(
        np.random.default_rng(42), textured=True, camera_config=config
    )
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=3000)
    rig = vr.StereoRig(config)
    detections, _, _ = vr.recognize(model, data, rig)
    categories = [det.category for det in detections]
    assert len(detections) == 6
    assert categories.count("big") == 4
    assert categories.count("sky") == 2


def test_recognize_offset_stack():
    config = vr.load_camera_config()
    xml = scene.build_xml(
        np.random.default_rng(1),
        textured=True,
        camera_config=config,
        stack_offset=0.1,
        stack_yaw_jitter=np.deg2rad(15.0),
    )
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=3000)
    rig = vr.StereoRig(config)
    detections, _, _ = vr.recognize(model, data, rig)
    big = [det for det in detections if det.category == "big"]
    truth = [
        state["position"]
        for name, state in vr.truth_states(model, data).items()
        if name.startswith("big_")
    ]
    assert len(big) == 4
    assert all(
        min(float(np.linalg.norm(det.position - position)) for position in truth) < 0.02
        for det in big
    )


def test_recognize_changed_count():
    config = vr.load_camera_config()
    xml = scene.build_xml(
        np.random.default_rng(0),
        textured=True,
        camera_config=config,
        big_count=2,
        sky_count=1,
        max_big_layers=2,
    )
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=3000)
    rig = vr.StereoRig(config)
    detections, _, _ = vr.recognize(model, data, rig)
    categories = [det.category for det in detections]
    assert categories.count("big") == 2
    assert categories.count("sky") == 1

def test_merge_layer_clusters_joins_nearby_segments():
    points = np.array(
        [
            [0.0, 0.0, 0.0],
            [0.05, 0.02, 0.0],
            [0.12, 0.0, 0.0],
            [0.9, 0.9, 0.0],
        ]
    )
    groups = [np.array([0]), np.array([1]), np.array([2]), np.array([3])]
    merged = vr._merge_layer_clusters(points, groups, radius=0.16)
    assert len(merged) == 2
    assert sorted(len(group) for group in merged) == [1, 3]


def test_recognize_mid_partial_occlusion():
    from usb_view.evaluation import COUNT_CASES, evaluate_seed

    config = vr.load_camera_config()
    rig = vr.StereoRig(config)
    result = evaluate_seed(6, config, rig, dict(COUNT_CASES["mid"]))
    assert result["big_recall"] == 1.0
    assert max(result["big_position_errors_cm"]) <= 10.0
