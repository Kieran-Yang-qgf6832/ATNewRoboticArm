"""检测块排序与 UI 序号标签测试。"""

import numpy as np

from usb_view.detection_ui.render import detection_label
from usb_view.detection_ui.runtime import ViewDetection
from usb_view.ordering import assign_labels, order_by_priority, select_by_order

ZONE = [0.65, 0.0, 0.0]


class FakeDetection:
    def __init__(self, category, position, bbox=(0, 0, 10, 10)):
        self.category = category
        self.position = np.asarray(position, dtype=float)
        self.bbox = bbox
        self.label = ""


def test_order_by_priority_matches_repeated_select_by_order():
    far = FakeDetection("big", [0.70, 0.0, 0.20])
    near_right = FakeDetection("big", [0.60, -0.10, 0.20])
    near_left = FakeDetection("big", [0.60, 0.10, 0.20])
    near_left_top = FakeDetection("big", [0.60, 0.10, 0.40])
    detections = [far, near_right, near_left, near_left_top]

    assert select_by_order(detections, "big", ZONE) is near_left_top
    assert order_by_priority(detections, "big", ZONE) == [
        near_left_top, near_left, near_right, far
    ]

    remaining = list(detections)
    expected = []
    while remaining:
        chosen = select_by_order(remaining, "big", ZONE)
        expected.append(chosen)
        remaining.remove(chosen)
    assert order_by_priority(detections, "big", ZONE) == expected


def test_stacked_blocks_are_ordered_top_first():
    bottom = FakeDetection("big", [0.600, 0.10, 0.175])
    top = FakeDetection("big", [0.605, 0.10, 0.525])
    assert order_by_priority([bottom, top], "big", ZONE) == [top, bottom]


def test_z_tolerance_groups_near_equal_heights():
    low_left = FakeDetection("big", [0.60, 0.10, 0.20])
    high_right = FakeDetection("big", [0.60, -0.10, 0.24])
    # 高差 4cm ≤5cm：同一排，先按 y 左→右，低的左块反而在前。
    assert order_by_priority([high_right, low_left], "big", ZONE) == [
        low_left, high_right
    ]
    # 高差 6cm >5cm：高块单独成排，优先。
    lower_left = FakeDetection("big", [0.60, 0.10, 0.20])
    higher_right = FakeDetection("big", [0.60, -0.10, 0.26])
    assert order_by_priority([lower_left, higher_right], "big", ZONE) == [
        higher_right, lower_left
    ]


def test_y_tolerance_groups_near_equal_columns():
    left_low = FakeDetection("big", [0.62, 0.10, 0.20])
    near_left = FakeDetection("big", [0.60, 0.06, 0.20])
    # 左右差 4cm ≤5cm：同一列，按 x 升序，近 base 的 near_left 在前。
    assert order_by_priority([left_low, near_left], "big", ZONE) == [
        near_left, left_low
    ]
    # 左右差 8cm >5cm：分列，左列优先。
    left_only = FakeDetection("big", [0.62, 0.10, 0.20])
    right_only = FakeDetection("big", [0.60, 0.02, 0.20])
    assert order_by_priority([right_only, left_only], "big", ZONE) == [
        left_only, right_only
    ]


def test_near_group_precedes_far_group():
    far_top = FakeDetection("big", [0.70, 0.0, 0.90])
    near_low = FakeDetection("big", [0.60, 0.0, 0.10])
    assert order_by_priority([far_top, near_low], "big", ZONE) == [
        near_low, far_top
    ]


def test_far_group_is_fallback_when_near_group_empty():
    far_big = FakeDetection("big", [0.70, 0.0, 0.20])
    near_sky = FakeDetection("sky", [0.60, 0.0, 0.10])
    assert select_by_order([far_big, near_sky], "big", ZONE) is far_big
    assert select_by_order([far_big, near_sky], "sky", ZONE) is near_sky


def test_no_zone_center_keeps_single_group():
    far_top = FakeDetection("big", [0.70, 0.0, 0.90])
    near_low = FakeDetection("big", [0.60, 0.0, 0.10])
    assert order_by_priority([near_low, far_top], "big", None) == [
        far_top, near_low
    ]


def test_labels_are_per_category_and_zero_based():
    big_near = FakeDetection("big", [0.60, 0.10, 0.20])
    big_far = FakeDetection("big", [0.70, 0.10, 0.20])
    sky_near = FakeDetection("sky", [0.50, -0.30, 0.10])
    assign_labels([big_far, sky_near, big_near], ZONE)

    assert big_near.label == "big_0"
    assert big_far.label == "big_1"
    assert sky_near.label == "sky_0"


def test_view_detection_label_is_writable():
    detection = ViewDetection(
        "big", [0.5, 0.0, 0.2], [0.0, 0.0, 0.0, 1.0], [0.35, 0.35, 0.35],
        (0, 0, 10, 10),
    )
    assign_labels([detection], None)
    assert detection.label == "big_0"


def test_detection_label_falls_back_to_category():
    detection = FakeDetection("big", [0.5, 0.0, 0.2])
    assert detection_label(detection) == "big (0.50,0.00,0.20)"
    detection.label = "big_1"
    assert detection_label(detection) == "big_1 (0.50,0.00,0.20)"


def test_select_by_order_rejects_unknown_category_and_handles_empty():
    assert select_by_order([], "big", ZONE) is None
    try:
        select_by_order([], "other", ZONE)
    except ValueError:
        return
    raise AssertionError("unknown category must raise ValueError")
