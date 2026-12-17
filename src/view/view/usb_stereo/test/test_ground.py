"""绿色区域中心检测的几何与图像单元测试。"""

import math

import numpy as np
from usb_view import geometry
from usb_view.vision import ground


class FakeRig:
    def __init__(self, position, target, width=800, height=462, fovy_deg=90.0):
        self.width = width
        self.height = height
        self.fovy = fovy_deg
        self.f = (height / 2.0) / math.tan(math.radians(fovy_deg) / 2.0)
        self.fy = self.f
        self.cx = width / 2.0
        self.cy = height / 2.0
        self.rotation = geometry.look_at_rotation(position, target)
        self.left_position = np.asarray(position, dtype=float)
        self.baseline = 0.06

    def depth_to_world(self, disparity, ys, xs):
        d = disparity[ys, xs]
        z = self.f * self.baseline / np.maximum(d, 1e-6)
        x_cam = (xs - self.cx) * z / self.f
        y_cam = -(ys - self.cy) * z / self.fy
        points_cam = np.stack([x_cam, y_cam, -z], axis=1)
        return (self.rotation @ points_cam.T).T + self.left_position


def make_rig():
    return FakeRig([-0.06, 0.30, 0.15], [0.75, 0.20, 0.41])


def render_green_quad(rig, center=(0.75, 0.20), half=0.25, image_value=255):
    image = np.zeros((rig.height, rig.width, 3), dtype=np.uint8)
    corners = []
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            corners.append([center[0] + sx * half, center[1] + sy * half, 0.0])
    uv, depth = geometry.project_points(
        np.asarray(corners, dtype=float), rig.rotation, rig.left_position,
        rig.cx, rig.cy, rig.f, rig.fy)
    assert np.all(depth > 0.05)
    polygon = np.round(uv[[0, 1, 3, 2]]).astype(np.int32)
    cv2 = __import__("cv2")
    cv2.fillPoly(image, [polygon], (40, 160, 60))
    return image, polygon


def test_green_mask_selects_green_and_rejects_red_blue():
    image = np.zeros((20, 30, 3), dtype=np.uint8)
    image[2:8, 2:10] = (40, 160, 60)
    image[10:18, 12:20] = (200, 30, 30)
    image[10:18, 22:29] = (30, 30, 200)
    mask = ground.green_mask(image)
    assert int(mask.sum()) > 0
    assert mask[5, 5] == 255
    assert mask[12, 15] == 0
    assert mask[12, 25] == 0


def test_pixel_to_ground_roundtrip():
    rig = make_rig()
    world = np.array([[0.75, 0.20, 0.0], [0.60, 0.10, 0.0], [0.90, 0.30, 0.0]])
    uv, depth = geometry.project_points(
        world, rig.rotation, rig.left_position, rig.cx, rig.cy, rig.f, rig.fy)
    assert np.all(depth > 0.05)
    for (u, v), expected in zip(uv.tolist(), world.tolist()):
        actual = ground.pixel_to_ground(u, v, rig)
        assert actual is not None
        assert np.allclose(actual, expected, atol=1e-6)


def test_detect_ground_center_recovers_square_center():
    rig = make_rig()
    image, _ = render_green_quad(rig)
    result = ground.detect_ground_center(image, rig)
    assert result is not None
    assert np.allclose(result.center[:2], [0.75, 0.20], atol=0.02)
    assert result.center[2] == 0.0
    assert result.area_px > 500


def test_detect_ground_center_rejects_small_or_missing_region():
    rig = make_rig()
    empty = np.zeros((rig.height, rig.width, 3), dtype=np.uint8)
    assert ground.detect_ground_center(empty, rig) is None

    image = np.zeros((rig.height, rig.width, 3), dtype=np.uint8)
    image[10:20, 10:20] = (40, 160, 60)
    assert ground.detect_ground_center(image, rig, params={"min_area_px": 500}) is None


def test_depth_check_accepts_consistent_disparity_and_rejects_spike():
    rig = make_rig()
    image, _ = render_green_quad(rig)
    result = ground.detect_ground_center(image, rig)
    assert result is not None

    disparity = np.zeros((rig.height, rig.width), dtype=np.float32)
    u = int(round(result.pixel[0]))
    v = int(round(result.pixel[1]))
    relative = result.center - rig.left_position
    camera_z = -float((rig.rotation.T @ relative)[2])
    disparity[v - 3 : v + 4, u - 3 : u + 4] = rig.f * rig.baseline / max(camera_z, 1e-6)
    checked = ground.detect_ground_center(image, rig, disparity)
    assert checked is not None
    assert checked.depth_error_m is not None
    assert checked.depth_error_m < 0.05

    bad = np.zeros((rig.height, rig.width), dtype=np.float32)
    bad[v - 3 : v + 4, u - 3 : u + 4] = 1.0
    assert ground.detect_ground_center(image, rig, bad) is None