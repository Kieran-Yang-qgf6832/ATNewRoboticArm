"""LatestStereoPairBuffer 的纯逻辑测试（不依赖 ROS）。"""

from types import SimpleNamespace

from view.usb_stereo.latest_pair import LatestStereoPairBuffer


def make_image(sec: int, nanosec: int = 0):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)))


def test_take_returns_newest_pair_and_does_not_repeat():
    buffer = LatestStereoPairBuffer()
    left = make_image(10)
    right = make_image(10)
    buffer.update_left(left)
    buffer.update_right(right)

    pair = buffer.take(max_skew_s=0.1)
    assert pair is not None
    assert pair.left is left
    assert pair.right is right
    assert pair.skew_s == 0.0
    assert pair.frame_age_s == 0.0

    assert buffer.take(max_skew_s=0.1) is None


def test_take_returns_new_pair_after_update():
    buffer = LatestStereoPairBuffer()
    buffer.update_left(make_image(10))
    buffer.update_right(make_image(10))
    assert buffer.take(max_skew_s=0.1) is not None

    new_left = make_image(11)
    new_right = make_image(11)
    buffer.update_left(new_left)
    buffer.update_right(new_right)
    pair = buffer.take(max_skew_s=0.1)
    assert pair is not None
    assert pair.left is new_left
    assert pair.right is new_right


def test_take_rejects_pair_with_too_much_skew():
    buffer = LatestStereoPairBuffer()
    buffer.update_left(make_image(10, 0))
    buffer.update_right(make_image(10, 200_000_000))

    assert buffer.take(max_skew_s=0.1) is None
    assert buffer.dropped_pairs == 1
    assert buffer.last_drop_reason == 'skew'


def test_take_rejects_stale_pair():
    buffer = LatestStereoPairBuffer()
    buffer.update_left(make_image(10, 0))
    buffer.update_right(make_image(10, 50_000_000))

    assert buffer.take(max_skew_s=0.1, max_age_s=0.02) is None
    assert buffer.dropped_pairs == 1
    assert buffer.last_drop_reason == 'age'


def test_take_rejects_zero_stamp():
    buffer = LatestStereoPairBuffer()
    buffer.update_left(make_image(0))
    buffer.update_right(make_image(0))

    assert buffer.take(max_skew_s=0.1) is None
    assert buffer.dropped_pairs == 1
    assert buffer.last_drop_reason == 'zero-stamp'


def test_processing_updates_during_take():
    buffer = LatestStereoPairBuffer()
    first_left = make_image(10)
    first_right = make_image(10)
    buffer.update_left(first_left)
    buffer.update_right(first_right)
    first = buffer.take(max_skew_s=0.1)
    assert first is not None
    assert first.left is first_left

    second_left = make_image(10, 100_000_000)
    second_right = make_image(10, 100_000_000)
    buffer.update_left(second_left)
    buffer.update_right(second_right)
    second = buffer.take(max_skew_s=0.1)
    assert second is not None
    assert second.left is second_left
    assert second.right is second_right

    assert buffer.take(max_skew_s=0.1) is None