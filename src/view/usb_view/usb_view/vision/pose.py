"""竖直面拟合、立方体位姿估计与四元数生成。"""

import numpy as np


from usb_view.vision.common import (
    FIT_ITERATIONS,
    FIT_MAX_POINTS,
    _percentile_pair_1d,
)

_RANSAC_RNG = np.random.default_rng(0)
_RANSAC_STATE = _RANSAC_RNG.bit_generator.state


def face_midpoint(u_values, width, camera_sign=0.0):
    """以远离相机的一侧面边界为锚点，用已知面宽反推面中心。"""
    u_sorted = np.sort(np.asarray(u_values, dtype=float))
    if len(u_sorted) == 0:
        return 0.0
    low, high = _percentile_pair_1d(u_sorted, 0.5, 99.5)
    if camera_sign > 0:
        return low + width / 2.0
    if camera_sign < 0:
        return high - width / 2.0
    return 0.5 * (low + high)


def dense_plane_offset(values, window=0.03):
    """在一维投影里找最密集的窄带，作为相邻竖直面的偏移量。"""
    ordered = np.sort(np.asarray(values, dtype=float))
    if len(ordered) == 0:
        return 0.0, 0
    left = np.searchsorted(ordered, ordered, side="left")
    right = np.searchsorted(ordered, ordered + window, side="right")
    counts = right - left
    best = int(np.argmax(counts))
    return float(ordered[best] + window / 2.0), int(counts[best])


def fit_vertical_plane(points, distance_threshold=0.015, num_iterations=FIT_ITERATIONS):
    """子采样 2D 直线 RANSAC 拟合竖直面，返回法向、偏移与全部内点索引。"""
    if len(points) < 3:
        return None
    step = max(1, int(np.ceil(len(points) / FIT_MAX_POINTS)))
    fit_xy = points[::step, :2]
    n = len(fit_xy)
    if n < 3:
        return None
    rng = _RANSAC_RNG
    rng.bit_generator.state = _RANSAC_STATE
    pairs = rng.integers(0, n, size=(num_iterations, 2))
    same = pairs[:, 0] == pairs[:, 1]
    pairs[same, 1] = (pairs[same, 1] + 1) % n
    deltas = fit_xy[pairs[:, 1]] - fit_xy[pairs[:, 0]]
    lengths = np.hypot(deltas[:, 0], deltas[:, 1])
    valid = lengths > 1e-6
    if not np.any(valid):
        return None
    pairs = pairs[valid]
    deltas = deltas[valid]
    lengths = lengths[valid]
    normals = np.stack([-deltas[:, 1], deltas[:, 0]], axis=1) / lengths[:, None]
    projected = fit_xy @ normals.T
    offsets = np.einsum("ij,ij->i", normals, fit_xy[pairs[:, 0]])
    counts = (np.abs(projected - offsets[None, :]) < distance_threshold).sum(axis=0)
    best = int(np.argmax(counts))
    normal = normals[best]
    projected_best = projected[:, best]
    inliers_fit = np.abs(projected_best - offsets[best]) < distance_threshold
    offset = (
        float(np.median(projected_best[inliers_fit]))
        if int(inliers_fit.sum()) >= 3
        else float(offsets[best])
    )
    projected_all = points[:, :2] @ normal
    inliers = np.where(np.abs(projected_all - offset) < distance_threshold)[0]
    if len(inliers) < 3:
        return None
    return np.array([normal[0], normal[1], 0.0]), offset, inliers


def estimate_pose(points, half, rig, z_center=None, use_adjacent=False):
    """拟合竖直侧面平面, 由已知半边长反推立方体中心与 yaw。"""
    if len(points) < 30:
        return None
    fitted = fit_vertical_plane(points)
    if fitted is None:
        return None
    normal, _, inliers = fitted
    if len(inliers) < 20:
        return None

    face_points = points[inliers]
    face_sample = face_points[:: max(1, int(np.ceil(len(face_points) / FIT_MAX_POINTS)))]
    toward_camera = rig.left_position[:2] - face_sample[:, :2].mean(axis=0)
    if np.dot(normal[:2], toward_camera) < 0:
        normal = -normal
    plane_offset = float(np.mean(face_sample @ normal))
    in_plane = np.array([-normal[1], normal[0], 0.0])
    tangent_sign = 1.0 if np.dot(in_plane[:2], toward_camera) > 0 else -1.0
    u_mid = face_midpoint(face_sample @ in_plane, 2.0 * half, tangent_sign)
    face_center = normal * plane_offset + in_plane * u_mid
    center = face_center - normal * half

    if use_adjacent:
        remaining = np.delete(points, inliers, axis=0)
        if len(remaining) >= 30:
            remaining = remaining[
                :: max(1, int(np.ceil(len(remaining) / FIT_MAX_POINTS)))
            ]
            adjacent_normal = tangent_sign * in_plane
            offset2, count2 = dense_plane_offset(remaining @ adjacent_normal)
            if count2 >= 20:
                refined = normal * (plane_offset - half) + adjacent_normal * (offset2 - half)
                if float(np.linalg.norm(refined[:2] - center[:2])) < 0.19:
                    center[:2] = refined[:2]

    if z_center is None:
        z_low, z_high = _percentile_pair_1d(face_sample[:, 2], 5, 95)
        center[2] = (z_low + z_high) / 2.0
    else:
        center[2] = float(z_center)
    yaw = float(np.arctan2(normal[1], normal[0]))
    return center, yaw


def make_quaternion(yaw, flip=False):
    half = 0.5 * float(yaw)
    w = float(np.cos(half))
    z = float(np.sin(half))
    if flip:
        return [0.0, w, z, 0.0]
    return [w, 0.0, 0.0, z]