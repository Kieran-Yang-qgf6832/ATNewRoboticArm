"""实机占位相机外参：MuJoCo 相机帧到 ROS 光学帧的 180° 转换回归测试。"""

import numpy as np

from robot_contracts.camera_pose import (
    CAMERA_LINK_PITCH_DEG,
    CAMERA_LINK_YAW_DEG,
    MUJOCO_CAMERA_TO_OPTICAL_QUAT,
    OPTICAL_FROM_LINK_QUAT,
    SIM_CAMERA_POS,
    SIM_CAMERA_XYAXES,
    quat_from_xyaxes,
    sim_camera_link_pose,
)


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


def _unit(vector):
    vector = np.asarray(vector, dtype=np.float64)
    return vector / float(np.linalg.norm(vector))


def _yaw_matrix(degrees):
    radians = np.radians(degrees)
    cosine, sine = np.cos(radians), np.sin(radians)
    return np.array([
        [cosine, -sine, 0.0],
        [sine, cosine, 0.0],
        [0.0, 0.0, 1.0],
    ])


def _pitch_matrix(degrees):
    radians = np.radians(degrees)
    cosine, sine = np.cos(radians), np.sin(radians)
    return np.array([
        [cosine, 0.0, sine],
        [0.0, 1.0, 0.0],
        [-sine, 0.0, cosine],
    ])


def test_sim_camera_link_pose_position_matches_mujoco_camera():
    position, _ = sim_camera_link_pose()
    assert position == SIM_CAMERA_POS


def test_mujoco_to_optical_constant_is_x_180():
    assert np.allclose(
        _matrix(MUJOCO_CAMERA_TO_OPTICAL_QUAT),
        np.diag([1.0, -1.0, -1.0]),
        atol=1e-12)


def test_quat_from_xyaxes_still_returns_mujoco_body_frame():
    """view_sim.launch.py 仍用它发布相机本体帧，语义不能被这次修复改掉。"""
    rotation = _matrix(quat_from_xyaxes(SIM_CAMERA_XYAXES[:3],
                                       SIM_CAMERA_XYAXES[3:]))
    x_axis = _unit(SIM_CAMERA_XYAXES[:3])
    z_axis = _unit(np.cross(x_axis, np.asarray(SIM_CAMERA_XYAXES[3:])))
    y_axis = np.cross(z_axis, x_axis)
    assert np.allclose(rotation[:, 0], x_axis, atol=1e-9)
    assert np.allclose(rotation[:, 1], y_axis, atol=1e-9)
    assert np.allclose(rotation[:, 2], z_axis, atol=1e-9)


def test_sim_camera_link_composes_to_ros_optical_axes():
    """base_link->camera_link 再串 RealSense 规范光学旋转，必须得到光学轴。"""
    _, quat_link = sim_camera_link_pose()
    rotation = _matrix(quat_link) @ _matrix(OPTICAL_FROM_LINK_QUAT)
    extra_rotation = (_pitch_matrix(CAMERA_LINK_PITCH_DEG)
                      @ _yaw_matrix(CAMERA_LINK_YAW_DEG))
    x_axis = _unit(SIM_CAMERA_XYAXES[:3])
    z_axis = _unit(np.cross(x_axis, np.asarray(SIM_CAMERA_XYAXES[3:])))
    y_axis = np.cross(z_axis, x_axis)
    assert np.allclose(rotation @ [1.0, 0.0, 0.0],
                       extra_rotation @ x_axis, atol=1e-9)
    assert np.allclose(rotation @ [0.0, 1.0, 0.0],
                       extra_rotation @ (-y_axis), atol=1e-9)
    assert np.allclose(rotation @ [0.0, 0.0, 1.0],
                       extra_rotation @ (-z_axis), atol=1e-9)


def test_camera_link_extra_rotations_are_yaw_then_pitch():
    """camera_link 相对基线先绕 base_link +Z 逆时针 90°，再绕 +Y 逆时针 90°。"""
    _, quat_link = sim_camera_link_pose()
    rotation = _matrix(quat_link)
    baseline = (_yaw_matrix(CAMERA_LINK_YAW_DEG).T
                @ _pitch_matrix(CAMERA_LINK_PITCH_DEG).T
                @ rotation)
    expected = (_matrix(quat_from_xyaxes(SIM_CAMERA_XYAXES[:3],
                                         SIM_CAMERA_XYAXES[3:]))
                @ _matrix(MUJOCO_CAMERA_TO_OPTICAL_QUAT)
                @ _matrix(OPTICAL_FROM_LINK_QUAT).T)
    assert np.allclose(baseline, expected, atol=1e-9)