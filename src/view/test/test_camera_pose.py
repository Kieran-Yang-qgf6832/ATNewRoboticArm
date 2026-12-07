"""相机几何、MJCF 解析与外参加载的回归测试。"""

from pathlib import Path

import numpy as np
import pytest

from view import camera_geometry as geom

SRC = Path(__file__).resolve().parents[2]
ARM_CONFIG = SRC / "arm_controller" / "config" / "arms" / "4dof.yaml"


def _matrix(quat):
    x, y, z, w = quat
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
         2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
         2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
         1.0 - 2.0 * (x * x + y * y)],
    ])


def test_rpy_uses_mujoco_camera_body_axes():
    """眼在手上安装：相机 X=link4 +Y，Y=link4 +Z，光轴 -Z=-link4 X。"""
    rotation = _matrix(geom.quat_from_rpy_deg(90.0, 0.0, 90.0))
    assert np.allclose(rotation[:, 0], [0.0, 1.0, 0.0], atol=1e-9)
    assert np.allclose(rotation[:, 1], [0.0, 0.0, 1.0], atol=1e-9)
    assert np.allclose(rotation[:, 2], [1.0, 0.0, 0.0], atol=1e-9)


def test_manual_rpy_reproduces_legacy_camera_link():
    """MuJoCo 机体 -> camera_link 换算应与旧占位外参一致。"""
    quat_mujoco = geom.quat_from_rpy_deg(90.0, 0.0, 90.0)
    quat_link = geom.camera_link_from_mujoco_body(quat_mujoco)
    assert np.allclose(np.abs(quat_link), [0.0, 0.0, 1.0, 0.0], atol=1e-9)

    quat_optical = geom.quat_multiply(quat_link, geom.OPTICAL_FROM_LINK_QUAT)
    rotation = _matrix(quat_optical)
    assert np.allclose(rotation[:, 0], [0.0, 1.0, 0.0], atol=1e-9)
    assert np.allclose(rotation[:, 1], [0.0, 0.0, -1.0], atol=1e-9)
    assert np.allclose(rotation[:, 2], [-1.0, 0.0, 0.0], atol=1e-9)


def test_find_camera_in_eye_in_hand_scene():
    scene = (SRC / "arm_model" / "model_4dof"
             / "scene_vision_eye_in_hand_skyblock.xml")
    camera = geom.find_camera(str(scene))
    assert camera.parent_frame == "link4"
    assert camera.position == (-0.12, 0.06, 0.02)
    expected = np.array(geom.quat_from_xyaxes([0, 1, 0], [0, 0, 1]))
    assert np.allclose(camera.quat, expected, atol=1e-9)


def test_find_camera_in_worldbody_uses_base_link():
    scene = SRC / "arm_model" / "model_4dof" / "scene_vision.xml"
    camera = geom.find_camera(str(scene))
    assert camera.parent_frame == "base_link"
    assert camera.position == (0.0, -0.2, 0.175)


def test_find_camera_missing_raises():
    scene = SRC / "arm_model" / "model_4dof" / "scene_vision.xml"
    with pytest.raises(geom.CameraNotFound):
        geom.find_camera(str(scene), "no_such_camera")


def test_load_manual_extrinsics_defaults():
    config = geom.load_manual_extrinsics(str(ARM_CONFIG), "4dof")
    assert config.parent_frame == "link4"
    assert config.child_frame == "camera_link"
    assert config.optical_frame == "camera_color_optical_frame"
    assert config.position == (-0.06, 0.06, 0.02)
    # RPY 是实机可调外参（当前是临时修正值，后续由手眼标定替换），
    # 这里只校验结构，不锁死具体角度。
    assert len(config.rpy_deg) == 3
    assert np.isfinite(config.rpy_deg).all()


def test_load_handeye_eye_on_hand_uses_effector_frame(tmp_path):
    calib = tmp_path / "test.calib"
    calib.write_text(
        "parameters:\n"
        "  calibration_type: eye_on_hand\n"
        "  robot_base_frame: base_link\n"
        "  robot_effector_frame: link4\n"
        "  tracking_base_frame: camera_link\n"
        "transform:\n"
        "  translation: {x: 1.0, y: 2.0, z: 3.0}\n"
        "  rotation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}\n",
        encoding="utf-8")
    loaded = geom.load_handeye_calibration(str(calib))
    assert loaded.parent_frame == "link4"
    assert loaded.child_frame == "camera_link"
    assert loaded.position == (1.0, 2.0, 3.0)
    assert loaded.quat == (0.0, 0.0, 0.0, 1.0)
