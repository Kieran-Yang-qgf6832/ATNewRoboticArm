"""新 6dof 双目场景的原版算法冒烟测试（不依赖 ROS）。"""

import os
from pathlib import Path

import numpy as np
import pytest

os.environ.setdefault("MUJOCO_GL", "egl")

from usb_view.config import load_camera_config  # noqa: E402
from usb_view.vision import StereoRig, recognize  # noqa: E402

SCENE = Path(__file__).resolve().parents[4] / 'arm_model' / 'model' / 'scene_vision_stereo.xml'


def test_recognizes_both_blocks_in_6dof_scene():
    mujoco = pytest.importorskip("mujoco")
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=200)
    rig = StereoRig(load_camera_config())
    params = {'sgbm': {'num_disparities': 48, 'block_size': 7}}
    detections, _, _ = recognize(model, data, rig, params=params)
    found = {item.category: item for item in detections}
    assert set(found) == {'big', 'sky'}

    big = np.asarray(found['big'].position, dtype=float)
    sky = np.asarray(found['sky'].position, dtype=float)
    assert np.linalg.norm(big - [0.15, 0.28, 0.175]) < 0.02
    assert np.linalg.norm(sky - [0.15, -0.30, 0.10]) < 0.02
