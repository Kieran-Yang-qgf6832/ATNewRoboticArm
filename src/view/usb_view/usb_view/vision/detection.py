"""检测结果类型、构建与去重。"""

import numpy as np

from usb_view.constants import BIG_HALF, SKY_HALF
from usb_view.vision.common import WORLD_XY_LIMIT
from usb_view.vision.pose import estimate_pose, make_quaternion

# 交接区可以整体平移；由 pipeline.recognize 从 params['zone_center'] 设置。
WORLD_XY_CENTER = np.zeros(2)


class Detection:
    def __init__(self, category, position, quaternion, size, mask, points):
        self.category = category
        self.position = position
        self.quaternion = quaternion
        self.size = size
        self.mask = mask
        self.points = points
        self._visible_pixels = None

    @property
    def visible_pixels(self):
        if self._visible_pixels is None:
            self._visible_pixels = int(self.mask.sum())
        return self._visible_pixels


def build_detection(points, blue_flags, category, rig, ys, xs, z_center=None):
    half = BIG_HALF if category == "big" else SKY_HALF
    if category == "sky" and z_center is None:
        z_center = SKY_HALF
    pose = estimate_pose(points, half, rig, z_center=z_center, use_adjacent=(category == "sky"))
    if pose is None:
        return None
    center, yaw = pose
    if (abs(center[0] - WORLD_XY_CENTER[0]) > WORLD_XY_LIMIT
            or abs(center[1] - WORLD_XY_CENTER[1]) > WORLD_XY_LIMIT
            or not -0.05 <= center[2] <= 2.2):
        return None
    if category == "big":
        quaternion = make_quaternion(yaw)
        size = [0.35, 0.35, 0.35]
    else:
        has_blue = bool(np.any(blue_flags))
        has_red = bool(np.any(~blue_flags))
        if has_blue and has_red:
            blue_z = float(np.mean(points[blue_flags, 2]))
            red_z = float(np.mean(points[~blue_flags, 2]))
            flip = bool(blue_z > red_z)
        else:
            half_z = float(np.mean(points[:, 2]))
            flip = bool(half_z > SKY_HALF) if has_blue else bool(half_z < SKY_HALF)
        quaternion = make_quaternion(yaw, flip)
        size = [0.20, 0.20, 0.20]
    mask = np.zeros((rig.height, rig.width), dtype=np.uint8)
    mask[ys, xs] = 1
    return Detection(category, center, quaternion, size, mask, points)


def suppress_duplicates(detections, distance_threshold=0.25, sky_distance_threshold=0.10):
    """按类别与尺寸合并同一物体的重复检测, 保留可见像素更多者。"""
    ordered = sorted(detections, key=lambda det: det.visible_pixels, reverse=True)
    kept = []
    for det in ordered:
        threshold = sky_distance_threshold if det.category == "sky" else distance_threshold
        if all(
            det.category != other.category
            or float(np.linalg.norm(det.position - other.position)) > threshold
            for other in kept
        ):
            kept.append(det)
    return kept