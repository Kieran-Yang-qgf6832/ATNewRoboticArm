"""单场景识别冒烟测试。"""

import mujoco
import numpy as np

from usb_view import scene
from usb_view import vision as vr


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
