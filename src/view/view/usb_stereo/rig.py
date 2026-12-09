"""把 CameraInfo/TF 或双目标定 JSON 转成 usb_view.StereoRig 需要的配置。

本模块只依赖 numpy 与 usb_view.geometry，可以在 ROS 之外单测。
坐标约定：
- 光学系 X 右、Y 下、Z 前；MuJoCo/OpenGL 相机系 X 右、Y 上、-Z 前。
- ``t_world_opt`` 是左目光学系到世界系的 4x4 变换；世界系为 z 向上的 base_link。
"""

from __future__ import annotations

import numpy as np

from usb_view.geometry import matrix_to_quat_wxyz

# 光学系 -> OpenGL 相机系（翻转 y、z 轴）
GL_FROM_OPTICAL = np.diag([1.0, -1.0, -1.0])


def intrinsics(k: np.ndarray) -> tuple[float, float, float, float]:
    """从 CameraInfo.k 取 (fx, fy, cx, cy)。"""
    matrix = np.asarray(k, dtype=np.float64).reshape(3, 3)
    return (float(matrix[0, 0]), float(matrix[1, 1]),
            float(matrix[0, 2]), float(matrix[1, 2]))


def check_intrinsics(left: np.ndarray, right: np.ndarray) -> None:
    """直行双目要求两目内参一致；不一致时 StereoRig 的视差模型不成立。"""
    fx1, fy1, cx1, cy1 = intrinsics(left)
    fx2, fy2, cx2, cy2 = intrinsics(right)
    for name, first, second in (('fx', fx1, fx2), ('fy', fy1, fy2),
                                ('cx', cx1, cx2), ('cy', cy1, cy2)):
        if not np.isfinite([first, second]).all():
            raise ValueError('相机内参包含非有限值: %s' % name)
        if abs(first - second) > max(1.0, 0.01 * abs(first)):
            raise ValueError(
                '左右目内参 %s 不一致（%.3f vs %.3f），需要先立体校正'
                % (name, first, second))


def _rotation_gl(t_world_opt: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    transform = np.asarray(t_world_opt, dtype=np.float64).reshape(4, 4)
    if not np.allclose(transform[3], [0.0, 0.0, 0.0, 1.0], atol=1e-6):
        raise ValueError('左目 TF 最后一行必须是 [0,0,0,1]')
    rotation = transform[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-3):
        raise ValueError('左目 TF 旋转不是正交矩阵')
    return rotation @ GL_FROM_OPTICAL, transform[:3, 3]


def _config(width: int, height: int, baseline: float, rotation_gl: np.ndarray,
            position_world: np.ndarray, k: np.ndarray) -> dict:
    fx, fy, cx, cy = intrinsics(k)
    if min(fx, fy) <= 0 or width <= 0 or height <= 0:
        raise ValueError('内参或图像尺寸非法')
    return {
        'image_width': int(width),
        'image_height': int(height),
        'baseline': float(baseline),
        'fx': fx,
        'fy': fy,
        'cx': cx,
        'cy': cy,
        'position': np.asarray(position_world, dtype=np.float64).tolist(),
        'quaternion_wxyz': matrix_to_quat_wxyz(rotation_gl),
    }


def build_sim_config(left_k: np.ndarray, right_k: np.ndarray,
                     size: tuple[int, int], t_world_opt: np.ndarray,
                     right_pos_world: np.ndarray,
                     max_axis_error_deg: float = 5.0) -> dict:
    """仿真：由两路 CameraInfo 和两光学帧 TF 构造无畸变双目配置。

    右目相对左目的位移必须沿相机 x 轴（平行光轴、同一朝向下），否则说明
    场景相机不是标准双目，直接报错比产出错误点云更安全。
    """
    check_intrinsics(left_k, right_k)
    rotation_gl, left_pos = _rotation_gl(t_world_opt)
    right_pos = np.asarray(right_pos_world, dtype=np.float64).reshape(3)
    delta = right_pos - left_pos
    baseline = float(np.linalg.norm(delta))
    if baseline <= 0.0:
        raise ValueError('左右目光心重合，无法构成双目')
    cosine = float(delta @ rotation_gl[:, 0] / baseline)
    angle = float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0))))
    if cosine <= 0.0 or angle > max_axis_error_deg:
        raise ValueError(
            '右目不在左目 +x 方向（夹角 %.1f°），无法用水平双目视差求解' % angle)
    position = 0.5 * (left_pos + right_pos)
    return _config(size[0], size[1], baseline, rotation_gl, position, left_k)


def build_calibrated_config(calibration, size: tuple[int, int],
                            t_world_opt: np.ndarray) -> dict:
    """实机：双目标定给内参与基线，TF/外参给左目到世界系的变换。"""
    rotation_gl, left_pos = _rotation_gl(t_world_opt)
    if int(calibration.width) != int(size[0]) or int(calibration.height) != int(size[1]):
        raise ValueError('标定分辨率与图像分辨率不一致')
    # 与 usb_view.real_camera.build_rig_config 一致：base 是两目光心中点。
    position = left_pos + rotation_gl[:, 0] * (float(calibration.baseline) / 2.0)
    k = np.array([[calibration.fx, 0.0, calibration.cx],
                  [0.0, calibration.fy, calibration.cy],
                  [0.0, 0.0, 1.0]], dtype=np.float64)
    return _config(size[0], size[1], calibration.baseline, rotation_gl, position, k)
