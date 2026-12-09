"""共享几何工具: 四元数转换、相机投影与 look-at 旋转。"""

import numpy as np
from scipy.spatial.transform import Rotation


def quat_wxyz_to_matrix(quaternion):
    """把 wxyz 顺序的四元数转换为 3x3 旋转矩阵。"""
    q = quaternion
    return Rotation.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()


def matrix_to_quat_wxyz(matrix):
    """把 3x3 旋转矩阵转换为 wxyz 顺序的四元数列表。"""
    q = Rotation.from_matrix(matrix).as_quat()
    return [float(q[3]), float(q[0]), float(q[1]), float(q[2])]


def look_at_rotation(position, target):
    """返回相机 look-at 旋转矩阵, 三列依次为 x/y/z 轴。"""
    z_axis = np.asarray(position, dtype=float) - np.asarray(target, dtype=float)
    z_axis = z_axis / np.linalg.norm(z_axis)
    up = np.array([0.0, 0.0, 1.0])
    x_axis = np.cross(up, z_axis)
    x_axis = x_axis / np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    return np.column_stack([x_axis, y_axis, z_axis])


def cube_corners(size):
    """返回以原点为中心的立方体 8 个角点, size 为三轴全长。"""
    half = np.asarray(size, dtype=float) / 2.0
    return np.array(
        [
            [sx * half[0], sy * half[1], sz * half[2]]
            for sx in (-1, 1)
            for sy in (-1, 1)
            for sz in (-1, 1)
        ]
    )


def project_points(points_world, rotation, camera_position, cx, cy, f, fy=None):
    """把世界坐标点投影到相机像素平面, 返回 (uv, depth)。"""
    points_world = np.asarray(points_world, dtype=float)
    if fy is None:
        fy = f
    camera_points = (
        rotation.T @ (points_world - np.asarray(camera_position, dtype=float)).T
    ).T
    depth = -camera_points[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = cx + f * camera_points[:, 0] / depth
        v = cy - fy * camera_points[:, 1] / depth
    return np.stack([u, v], axis=1), depth


def project_cube_points(center, quaternion, size, rig, camera_position):
    """把立方体 8 个角点投影到指定相机, 返回 (uv, depth)。"""
    corners = cube_corners(size)
    world = (quat_wxyz_to_matrix(quaternion) @ corners.T).T + np.asarray(
        center, dtype=float
    )
    return project_points(
        world,
        rig.rotation,
        camera_position,
        rig.cx,
        rig.cy,
        rig.f,
        getattr(rig, "fy", rig.f),
    )