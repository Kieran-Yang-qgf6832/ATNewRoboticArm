"""相机安装位姿：MJCF 朝向 -> ROS 四元数，以及实机占位外参的换算。

view_sim.launch.py（仿真）与 view.launch.py（实机）共用这里的数学，仓库里只有一份
xyaxes -> 四元数 的实现，两条链路的位姿计算方式不会漂开。
"""

from __future__ import annotations

import math

# 4dof 视觉场景的相机安装位姿，抄自 arm_model/model_4dof/scene_vision.xml 的 <camera>：
#   pos="0 -0.2 0.175" xyaxes="0.371391 0.928477 0  0 0 1"
# MuJoCo 语义：前三个数是相机帧 X 轴（图像右），后三个数是 Y 轴（图像上），
# Z = X × Y 指向相机背后，光轴沿 -Z。
SIM_CAMERA_POS = (-0.06, 0.06, 0.02)
SIM_CAMERA_XYAXES = (1.0, 0.0, 0.0,
                     0.0, 1.0, 0.0)

CAMERA_LINK_YAW_DEG = 90.0
CAMERA_LINK_PITCH_DEG = 90.0

# ROS 光学帧（X 右、Y 下、Z 沿光轴）相对相机本体的规范旋转，等价于绕 X -90° 再绕 Z -90°。
# RealSense 驱动发布的 camera_link -> camera_*_optical_frame 就是这个朝向，故可用它把
# 光学位姿反推回 camera_link，而不必去查驱动实际发布的数值（颜色光学的平移偏置在 cm 量级，
# 占位外参按零偏置处理）。
OPTICAL_FROM_LINK_QUAT = (-0.5, 0.5, -0.5, 0.5)

# MuJoCo 相机本体帧（X 右、Y 上、Z 后）到 ROS 光学帧（X 右、Y 下、Z 前）只差绕 X 轴
# 180°。view_sim.launch.py 用第二段静态 TF 做这个转换，实机占位外参也必须显式补上。
MUJOCO_CAMERA_TO_OPTICAL_QUAT = (1.0, 0.0, 0.0, 0.0)


def normalized(vector):
    norm = math.sqrt(sum(value * value for value in vector))
    if norm < 1e-12:
        raise ValueError("零向量无法归一化")
    return [value / norm for value in vector]


def cross(first, second):
    return [first[1] * second[2] - first[2] * second[1],
            first[2] * second[0] - first[0] * second[2],
            first[0] * second[1] - first[1] * second[0]]


def canonical(quat):
    """统一到 w >= 0，打印出来的 TF 数值更直观（w 接近 0 时退回 x >= 0）。"""
    if quat[3] < 0.0 or (abs(quat[3]) < 1e-12 and quat[0] < 0.0):
        return [-value for value in quat]
    return list(quat)


def quat_from_matrix(matrix):
    """旋转矩阵转 (x, y, z, w)，与 view.target.quaternion_from_rotation 同算法。"""
    m00, m01, m02 = matrix[0]
    m10, m11, m12 = matrix[1]
    m20, m21, m22 = matrix[2]
    trace = m00 + m11 + m22
    if trace > 0.0:
        scale = 2.0 * math.sqrt(trace + 1.0)
        quat = [(m21 - m12) / scale, (m02 - m20) / scale,
                (m10 - m01) / scale, 0.25 * scale]
    elif m00 > m11 and m00 > m22:
        scale = 2.0 * math.sqrt(1.0 + m00 - m11 - m22)
        quat = [0.25 * scale, (m01 + m10) / scale,
                (m02 + m20) / scale, (m21 - m12) / scale]
    elif m11 > m22:
        scale = 2.0 * math.sqrt(1.0 + m11 - m00 - m22)
        quat = [(m01 + m10) / scale, 0.25 * scale,
                (m12 + m21) / scale, (m02 - m20) / scale]
    else:
        scale = 2.0 * math.sqrt(1.0 + m22 - m00 - m11)
        quat = [(m02 + m20) / scale, (m12 + m21) / scale,
                0.25 * scale, (m10 - m01) / scale]
    return canonical(normalized(quat))


def quat_from_xyaxes(x_axis, y_axis):
    """MuJoCo xyaxes -> 相机本体帧四元数（X 右、Y 上、Z 后）。

    按 MuJoCo 的方式重新正交化（Z = X × Y，再 Y = Z × X），保证与渲染一致。
    本函数不转 ROS 光学帧；需要光学帧时再乘 MUJOCO_CAMERA_TO_OPTICAL_QUAT。
    """
    x_axis = normalized(x_axis)
    z_axis = normalized(cross(x_axis, y_axis))
    y_axis = cross(z_axis, x_axis)
    matrix = [[x_axis[0], y_axis[0], z_axis[0]],
              [x_axis[1], y_axis[1], z_axis[1]],
              [x_axis[2], y_axis[2], z_axis[2]]]
    return quat_from_matrix(matrix)


def quat_multiply(lhs, rhs):
    lx, ly, lz, lw = lhs
    rx, ry, rz, rw = rhs
    return normalized([
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    ])


def quat_inverse(quat):
    norm_square = sum(value * value for value in quat)
    if norm_square < 1e-12:
        raise ValueError("零四元数没有逆")
    return [-quat[0] / norm_square, -quat[1] / norm_square,
            -quat[2] / norm_square, quat[3] / norm_square]


def sim_camera_link_pose():
    """实机占位外参：返回 (pos, quat)。

    base_link -> camera_link 按此值发布后，RealSense 驱动再接上
    camera_link -> camera_color_optical_frame，光学帧正好落在仿真里相机的光学位姿上，
    因此两种模式下视觉算法看到的外参完全一致。
    """
    quat_mujoco = quat_from_xyaxes(SIM_CAMERA_XYAXES[:3], SIM_CAMERA_XYAXES[3:])
    quat_optical = quat_multiply(quat_mujoco, MUJOCO_CAMERA_TO_OPTICAL_QUAT)
    # T_base_link = T_base_optical * inv(T_link_optical)；平移取零偏置，故位置直接沿用。
    quat_link = quat_multiply(quat_optical, quat_inverse(OPTICAL_FROM_LINK_QUAT))
    yaw_half = math.radians(CAMERA_LINK_YAW_DEG) / 2.0
    quat_yaw = (0.0, 0.0, math.sin(yaw_half), math.cos(yaw_half))
    quat_link = quat_multiply(quat_yaw, quat_link)
    pitch_half = math.radians(CAMERA_LINK_PITCH_DEG) / 2.0
    quat_pitch = (0.0, math.sin(pitch_half), 0.0, math.cos(pitch_half))
    quat_link = quat_multiply(quat_pitch, quat_link)
    return SIM_CAMERA_POS, tuple(canonical(quat_link))
