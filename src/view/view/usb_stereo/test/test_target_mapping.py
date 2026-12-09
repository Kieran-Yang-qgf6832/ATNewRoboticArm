"""big/sky 两种面语义与 +Z 指向箱内的约定测试。"""

import numpy as np

from view.usb_stereo import target


class FakeDetection:

    def __init__(self, category, position, size, mask_pixels=100):
        self.category = category
        self.position = np.array(position, dtype=float)
        self.size = list(size)
        self.quaternion = [1.0, 0.0, 0.0, 0.0]
        self.mask = np.ones((4, 4), dtype=np.uint8) * mask_pixels


def test_big_uses_front_facing_face_and_z_points_inward():
    det = FakeDetection('big', [0.8, 0.0, 0.175], [0.35, 0.35, 0.35])
    face = target.face_from_detection(det, [0.7, 0.0, 0.175], 3, 2)
    assert face.category == 'big'
    assert face.position_source == 2
    assert np.allclose(face.normal, [-1.0, 0.0, 0.0])
    assert np.allclose(face.center, [0.625, 0.0, 0.175])
    assert np.allclose(face.rotation[:, 2], -face.normal)


def test_sky_uses_top_face_and_z_points_down():
    det = FakeDetection('sky', [0.0, 0.0, 0.1], [0.2, 0.2, 0.2])
    face = target.face_from_detection(det, [0.7, 0.0, 0.175], 3, 2)
    assert face.category == 'sky'
    assert face.position_source == 3
    assert np.allclose(face.center, [0.0, 0.0, 0.2])
    assert np.allclose(face.normal, [0.0, 0.0, 1.0])
    assert np.allclose(face.rotation[:, 2], [0.0, 0.0, -1.0])


def test_select_detection_priority_and_fallback():
    big = FakeDetection('big', [0.2, 0, 0.1], [0.35] * 3, 50)
    sky = FakeDetection('sky', [0.4, 0, 0.1], [0.2] * 3, 200)
    assert target.select_detection([big, sky], 'big') is big
    assert target.select_detection([big, sky], 'sky') is sky
    assert target.select_detection([big], 'sky') is big
    assert target.select_detection([], 'big') is None
