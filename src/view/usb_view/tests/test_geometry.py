"""共享几何与物理常量的单元测试。"""

import numpy as np

from usb_view import constants, geometry


class _Rig:
    cx = 400.0
    cy = 231.0
    f = 231.0
    rotation = np.eye(3)


def test_quat_identity_and_z_rotation():
    assert np.allclose(geometry.quat_wxyz_to_matrix([1.0, 0.0, 0.0, 0.0]), np.eye(3))
    half = np.sqrt(0.5)
    matrix = geometry.quat_wxyz_to_matrix([half, 0.0, 0.0, half])
    assert np.allclose(matrix @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-9)


def test_matrix_to_quat_wxyz_roundtrip():
    half = np.sqrt(0.5)
    quaternion = [half, 0.0, 0.0, half]
    result = geometry.matrix_to_quat_wxyz(geometry.quat_wxyz_to_matrix(quaternion))
    assert np.allclose(result, quaternion, atol=1e-9)


def test_look_at_rotation_axes():
    position = (0.7, 0.0, 0.175)
    target = (0.0, 0.0, 0.2)
    rotation = geometry.look_at_rotation(position, target)
    assert np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-9)
    z_axis = rotation[:, 2]
    expected = np.asarray(position) - np.asarray(target)
    expected = expected / np.linalg.norm(expected)
    assert np.allclose(z_axis, expected, atol=1e-9)


def test_cube_corners_bounds():
    corners = geometry.cube_corners([0.35, 0.35, 0.35])
    assert corners.shape == (8, 3)
    assert np.allclose(np.abs(corners).max(axis=0), [0.175, 0.175, 0.175])
    assert len({tuple(row) for row in corners}) == 8


def test_project_points_optical_axis():
    uv, depth = geometry.project_points(
        [[0.0, 0.0, -2.0]], np.eye(3), [0.0, 0.0, 0.0], 400.0, 231.0, 231.0
    )
    assert np.allclose(depth, [2.0])
    assert np.allclose(uv, [[400.0, 231.0]])


def test_project_cube_points_matches_manual_projection():
    center = np.array([0.1, -0.2, 0.3])
    quaternion = [1.0, 0.0, 0.0, 0.0]
    size = [0.35, 0.35, 0.35]
    uv, depth = geometry.project_cube_points(center, quaternion, size, _Rig(), [0.0, 0.0, 0.0])
    corners = geometry.cube_corners(size) + center
    expected_uv, expected_depth = geometry.project_points(
        corners, _Rig.rotation, [0.0, 0.0, 0.0], _Rig.cx, _Rig.cy, _Rig.f
    )
    assert np.allclose(uv, expected_uv)
    assert np.allclose(depth, expected_depth)


def test_shared_constants():
    assert constants.BIG_HALF == 0.175
    assert constants.SKY_HALF == 0.1
    assert constants.SKY_HALF_Z == 0.05
    assert constants.BIG_HEIGHT == 0.35
    assert constants.SETTLE_STEPS == 3000