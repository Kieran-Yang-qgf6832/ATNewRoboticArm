"""big/sky 两种面语义与 +Z 指向箱内的约定测试。"""

import numpy as np
import pytest

from view.usb_stereo import target


class FakeDetection:

    def __init__(self, category, position, size, mask_pixels=100, quaternion=None):
        self.category = category
        self.position = np.array(position, dtype=float)
        self.size = list(size)
        self.quaternion = [1.0, 0.0, 0.0, 0.0] if quaternion is None else quaternion
        self.mask = np.ones((4, 4), dtype=np.uint8) * mask_pixels


def test_big_frontal_mode_uses_front_facing_face_and_z_points_inward():
    det = FakeDetection('big', [0.8, 0.0, 0.175], [0.35, 0.35, 0.35])
    face = target.face_from_detection(
        det, [0.7, 0.0, 0.175], [0.0, 0.0, 0.0], 3, 2, 'frontal')
    assert face.category == 'big'
    assert face.position_source == 2
    assert np.allclose(face.normal, [-1.0, 0.0, 0.0])
    assert np.allclose(face.center, [0.625, 0.0, 0.175])
    assert np.allclose(face.rotation[:, 2], -face.normal)


def test_big_single_layer_uses_top_face():
    det = FakeDetection('big', [0.8, 0.0, 0.175], [0.35, 0.35, 0.35])
    face = target.face_from_detection(
        det, [0.7, 0.0, 0.175], [0.0, 0.0, 0.0], 3, 2)
    assert face.category == 'big'
    assert face.position_source == 3
    assert np.allclose(face.center, [0.8, 0.0, 0.35])
    assert np.allclose(face.normal, [0.0, 0.0, 1.0])
    assert np.allclose(face.rotation[:, 2], [0.0, 0.0, -1.0])


def test_big_upper_layer_uses_side_face_toward_base():
    det = FakeDetection('big', [0.25, 0.20, 0.525], [0.35, 0.35, 0.35])
    face = target.face_from_detection(
        det, [0.7, 0.0, 0.175], [0.0, 0.0, 0.0], 3, 2)
    assert face.category == 'big'
    assert face.position_source == 2
    assert np.allclose(face.center, [0.075, 0.20, 0.525])
    assert np.allclose(face.normal, [-1.0, 0.0, 0.0])
    assert np.allclose(face.rotation[:, 2], -face.normal)


def test_big_three_layers_middle_and_top_use_side_bottom_uses_top():
    base = [0.0, 0.0, 0.0]
    camera = [0.7, 0.0, 0.175]
    bottom = FakeDetection('big', [0.25, 0.20, 0.175], [0.35, 0.35, 0.35])
    middle = FakeDetection('big', [0.25, 0.20, 0.525], [0.35, 0.35, 0.35])
    top = FakeDetection('big', [0.25, 0.20, 0.875], [0.35, 0.35, 0.35])
    for det in (middle, top):
        face = target.face_from_detection(det, camera, base, 3, 2)
        assert face.position_source == 2
        assert np.allclose(face.normal, [-1.0, 0.0, 0.0])
    face = target.face_from_detection(bottom, camera, base, 3, 2)
    assert face.position_source == 3
    assert np.allclose(face.center, [0.25, 0.20, 0.35])
    assert np.allclose(face.normal, [0.0, 0.0, 1.0])


def test_big_side_face_follows_block_yaw():
    yaw = np.pi / 6.0
    det = FakeDetection(
        'big', [0.5, 0.4, 0.525], [0.35, 0.35, 0.35],
        quaternion=[np.cos(yaw / 2.0), 0.0, 0.0, np.sin(yaw / 2.0)])
    face = target.face_from_detection(
        det, [0.7, 0.0, 0.175], [0.0, 0.0, 0.0], 3, 2)
    assert np.allclose(face.normal, [-np.cos(yaw), -np.sin(yaw), 0.0])


def test_layer_index_uses_block_height():
    assert target.layer_index(
        FakeDetection('big', [0.0, 0.0, 0.175], [0.35, 0.35, 0.35])) == 0
    assert target.layer_index(
        FakeDetection('big', [0.0, 0.0, 0.525], [0.35, 0.35, 0.35])) == 1
    assert target.layer_index(
        FakeDetection('big', [0.0, 0.0, 0.875], [0.35, 0.35, 0.35])) == 2


def test_face_from_detection_rejects_unknown_big_face_mode():
    det = FakeDetection('big', [0.8, 0.0, 0.175], [0.35, 0.35, 0.35])
    with pytest.raises(ValueError):
        target.face_from_detection(
            det, [0.7, 0.0, 0.175], [0.0, 0.0, 0.0], 3, 2, 'bogus')


def test_sky_uses_top_face_and_z_points_down():
    det = FakeDetection('sky', [0.0, 0.0, 0.05], [0.2, 0.2, 0.1])
    face = target.face_from_detection(
        det, [0.7, 0.0, 0.175], [0.0, 0.0, 0.0], 3, 2)
    assert face.category == 'sky'
    assert face.position_source == 3
    assert np.allclose(face.center, [0.0, 0.0, 0.1])
    assert np.allclose(face.normal, [0.0, 0.0, 1.0])
    assert np.allclose(face.rotation[:, 2], [0.0, 0.0, -1.0])


def test_middle_big_layered_side_but_big_top_always_top():
    det = FakeDetection('big', [0.75, 0.20, 0.525], [0.35, 0.35, 0.35])

    layered = target.face_from_detection(
        det, [0.7, 0.0, 0.175], [0.0, 0.0, 0.0], 3, 2)
    assert layered.position_source == 2
    assert np.allclose(layered.normal, [-1.0, 0.0, 0.0])

    top = target.big_top_face(det, 3)
    assert top.position_source == 3
    assert np.allclose(top.center, [0.75, 0.20, 0.70])
    assert np.allclose(top.normal, [0.0, 0.0, 1.0])
    assert np.allclose(top.rotation[:, 2], [0.0, 0.0, -1.0])


def test_big_top_face_ignores_layer_for_three_layers():
    bottom = FakeDetection('big', [0.75, 0.20, 0.175], [0.35, 0.35, 0.35])
    middle = FakeDetection('big', [0.75, 0.20, 0.525], [0.35, 0.35, 0.35])
    top = FakeDetection('big', [0.75, 0.20, 0.875], [0.35, 0.35, 0.35])
    for det, center_z in ((bottom, 0.35), (middle, 0.70), (top, 1.05)):
        face = target.big_top_face(det, 3)
        assert face.position_source == 3
        assert np.allclose(face.center, [0.75, 0.20, center_z])
        assert np.allclose(face.normal, [0.0, 0.0, 1.0])


ZONE = [0.65, 0.0, 0.0]


def test_select_by_order_is_per_category_without_fallback():
    big = FakeDetection('big', [0.2, 0, 0.1], [0.35] * 3, 50)
    sky = FakeDetection('sky', [0.4, 0, 0.1], [0.2] * 3, 200)
    assert target.select_by_order([big, sky], 'big', ZONE) is big
    assert target.select_by_order([big, sky], 'sky', ZONE) is sky
    assert target.select_by_order([big], 'sky', ZONE) is None
    assert target.select_by_order([], 'big', ZONE) is None


def test_select_by_order_uses_near_left_top_keys():
    far = FakeDetection('big', [0.7, 0.0, 0.2], [0.35] * 3)
    near_right = FakeDetection('big', [0.6, -0.1, 0.2], [0.35] * 3)
    near_left = FakeDetection('big', [0.6, 0.1, 0.2], [0.35] * 3)
    near_left_top = FakeDetection('big', [0.6, 0.1, 0.4], [0.35] * 3)
    pool = [far, near_right, near_left, near_left_top]
    assert target.select_by_order(pool, 'big', ZONE) is near_left_top


def test_select_by_order_treats_same_stack_and_column_as_ties():
    bottom = FakeDetection('big', [0.600, 0.10, 0.175], [0.35] * 3)
    top = FakeDetection('big', [0.605, 0.10, 0.525], [0.35] * 3)
    assert target.select_by_order([bottom, top], 'big', ZONE) is top

    right = FakeDetection('sky', [0.430, -0.18, 0.1], [0.2] * 3)
    left = FakeDetection('sky', [0.429, 0.18, 0.1], [0.2] * 3)
    assert target.select_by_order([right, left], 'sky', ZONE) is left


def test_select_by_order_prefers_near_group_before_height():
    near_low = FakeDetection('big', [0.60, 0.0, 0.2], [0.35] * 3)
    far_left_top = FakeDetection('big', [0.70, 0.5, 0.9], [0.35] * 3)
    assert target.select_by_order([far_left_top, near_low], 'big', ZONE) is near_low
