"""双目相机模型、视差计算与掩码点云提取。"""

import cv2
import numpy as np

from usb_view.geometry import quat_wxyz_to_matrix
from usb_view.vision.common import PIXEL_STRIDE, ROI_EDGE_MARGIN, ROI_LEFT_MARGIN

DEFAULT_RED_RANGES = (
    ((0, 70, 50), (12, 255, 255)),
    ((168, 70, 50), (180, 255, 255)),
)
DEFAULT_BLUE_RANGES = (((100, 70, 40), (135, 255, 255)),)
SGBM_NUM_DISPARITIES = 80
SGBM_BLOCK_SIZE = 5


class StereoRig:
    """双目相机模型: 无畸变针孔, 左右目光轴平行。"""

    def __init__(self, config):
        self.width = int(config["image_width"])
        self.height = int(config["image_height"])
        self.baseline = float(config["baseline"])
        if "fx" in config:
            self.f = float(config["fx"])
            self.fy = float(config.get("fy", self.f))
            self.cx = float(config.get("cx", self.width / 2.0))
            self.cy = float(config.get("cy", self.height / 2.0))
            self.fovy = float(
                config.get(
                    "fovy_deg",
                    np.degrees(2.0 * np.arctan((self.height / 2.0) / self.f)),
                )
            )
        else:
            self.fovy = float(config["fovy_deg"])
            self.f = (self.height / 2.0) / np.tan(np.radians(self.fovy) / 2.0)
            self.fy = self.f
            self.cx = self.width / 2.0
            self.cy = self.height / 2.0
        self.rotation = quat_wxyz_to_matrix(config["quaternion_wxyz"])
        self.base_position = np.array(config["position"], dtype=float)
        x_axis = self.rotation[:, 0]
        self.left_position = self.base_position - self.baseline / 2.0 * x_axis
        self.right_position = self.base_position + self.baseline / 2.0 * x_axis
        self._renderer = None
        self._renderer_model = None

    def render(self, model, data):
        # 只有仿真离线渲染才需要 mujoco；ROS 检测器直接传图像，无需该依赖。
        import mujoco

        if self._renderer is None or self._renderer_model is not model:
            if self._renderer is not None:
                self._renderer.close()
            self._renderer = mujoco.Renderer(
                model, height=self.height, width=self.width
            )
            self._renderer_model = model
        renderer = self._renderer
        renderer.update_scene(data, camera="cam_left")
        left = renderer.render()
        renderer.update_scene(data, camera="cam_right")
        right = renderer.render()
        return left, right

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
            self._renderer_model = None

    def depth_to_world(self, disparity, ys, xs):
        d = disparity[ys, xs]
        z = self.f * self.baseline / np.maximum(d, 1e-6)
        x_cam = (xs - self.cx) * z / self.f
        y_cam = -(ys - self.cy) * z / self.fy
        points_cam = np.stack([x_cam, y_cam, -z], axis=1)
        return (self.rotation @ points_cam.T).T + self.left_position


_SGBM_CACHE = {}


def _sgbm_matcher(num_disparities=SGBM_NUM_DISPARITIES, block_size=SGBM_BLOCK_SIZE):
    key = (int(num_disparities), int(block_size))
    matcher = _SGBM_CACHE.get(key)
    if matcher is None:
        matcher = cv2.StereoSGBM_create(
            minDisparity=0,
            numDisparities=key[0],
            blockSize=key[1],
            P1=8 * 3 * key[1] * key[1],
            P2=32 * 3 * key[1] * key[1],
            disp12MaxDiff=1,
            uniquenessRatio=10,
            speckleWindowSize=80,
            speckleRange=2,
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
        )
        _SGBM_CACHE[key] = matcher
    return matcher


def compute_disparity(
    left_rgb,
    right_rgb,
    num_disparities=SGBM_NUM_DISPARITIES,
    block_size=SGBM_BLOCK_SIZE,
):
    gray_left = cv2.cvtColor(left_rgb, cv2.COLOR_RGB2GRAY)
    gray_right = cv2.cvtColor(right_rgb, cv2.COLOR_RGB2GRAY)
    matcher = _sgbm_matcher(num_disparities, block_size)
    return matcher.compute(gray_left, gray_right).astype(np.float32) / 16.0


def compute_disparity_roi(
    left_rgb,
    right_rgb,
    red,
    blue,
    num_disparities=SGBM_NUM_DISPARITIES,
    block_size=SGBM_BLOCK_SIZE,
):
    """只在颜色掩码包围盒内计算视差, 其余位置补零。

    SGBM 在左图每个像素最多向左搜索 numDisparities 像素视差, 左侧需保留完整搜索范围。
    """
    mask = cv2.bitwise_or(red, blue)
    mask_x, mask_y, mask_w, mask_h = cv2.boundingRect(mask)
    disparity = np.zeros(mask.shape, dtype=np.float32)
    if mask_w == 0 or mask_h == 0:
        return disparity
    height, width = mask.shape
    left_margin = max(ROI_LEFT_MARGIN, int(num_disparities) + 16)
    x0 = max(0, mask_x - left_margin)
    x1 = min(width, mask_x + mask_w + ROI_EDGE_MARGIN)
    y0 = max(0, mask_y - ROI_EDGE_MARGIN)
    y1 = min(height, mask_y + mask_h + ROI_EDGE_MARGIN)
    disparity[y0:y1, x0:x1] = compute_disparity(
        left_rgb[y0:y1, x0:x1],
        right_rgb[y0:y1, x0:x1],
        num_disparities,
        block_size,
    )
    return disparity


def _range_mask(hsv, ranges):
    mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
    for low, high in ranges:
        mask = cv2.bitwise_or(
            mask,
            cv2.inRange(
                hsv,
                np.asarray(low, dtype=np.uint8),
                np.asarray(high, dtype=np.uint8),
            ),
        )
    return mask


def color_masks(rgb, red_ranges=None, blue_ranges=None):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    red = _range_mask(hsv, red_ranges or DEFAULT_RED_RANGES)
    blue = _range_mask(hsv, blue_ranges or DEFAULT_BLUE_RANGES)
    kernel = np.ones((3, 3), np.uint8)
    red = cv2.morphologyEx(red, cv2.MORPH_OPEN, kernel)
    blue = cv2.morphologyEx(blue, cv2.MORPH_OPEN, kernel)
    return red, blue


def masked_points(rig, disparity, red, blue):
    """提取物块像素对应的世界点云, 按 PIXEL_STRIDE 降采样, 过滤无效视差。"""
    mask = np.bitwise_or(
        red[::PIXEL_STRIDE, ::PIXEL_STRIDE],
        blue[::PIXEL_STRIDE, ::PIXEL_STRIDE],
    )
    ys, xs = np.nonzero(mask)
    ys *= PIXEL_STRIDE
    xs *= PIXEL_STRIDE
    d = disparity[ys, xs]
    valid = d > 0.5
    if not np.any(valid):
        return None

    ys, xs, d = ys[valid], xs[valid], d[valid]
    points = rig.depth_to_world(disparity, ys, xs)
    keep = (
        (points[:, 2] > -0.05)
        & (points[:, 2] < 2.0)
        & (np.abs(points[:, 0]) < 1.5)
        & (np.abs(points[:, 1]) < 1.5)
    )
    if not np.all(keep):
        points = points[keep]
        ys, xs = ys[keep], xs[keep]
        if len(points) == 0:
            return None
    is_blue = blue[ys, xs] > 0
    return points, is_blue, ys, xs