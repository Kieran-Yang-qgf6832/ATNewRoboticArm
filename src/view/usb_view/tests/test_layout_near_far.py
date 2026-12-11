"""近/远两侧分组布局的单元测试。"""

import math

import numpy as np

from usb_view import constants
from usb_view.scene.layout import place_blocks_near_far


def _blocks(big_count, sky_count, max_layers=3, seed=42, **kwargs):
    rng = np.random.default_rng(seed)
    return place_blocks_near_far(
        rng,
        big_count=big_count,
        sky_count=sky_count,
        max_big_layers=max_layers,
        **kwargs,
    )


def _aabb(entry):
    block, x, y, z, angle, _ = entry
    half = block["half"]
    aabb_half = half * (abs(math.cos(angle)) + abs(math.sin(angle)))
    z_half = constants.SKY_HALF_Z * 2.0 if block["kind"] == "sky" else half
    return (
        x - aabb_half,
        x + aabb_half,
        y - aabb_half,
        y + aabb_half,
        z - z_half,
        z + z_half,
    )


def _assert_no_overlap(blocks):
    boxes = [_aabb(block) for block in blocks]
    for index, first in enumerate(boxes):
        for second in boxes[index + 1:]:
            assert not (
                first[0] < second[1] - 1e-3
                and second[0] < first[1] - 1e-3
                and first[2] < second[3] - 1e-3
                and second[2] < first[3] - 1e-3
                and first[4] < second[5] - 1e-3
                and second[4] < first[5] - 1e-3
            )


def test_baseline_allocates_one_pile_and_one_sky_per_side():
    blocks = _blocks(4, 2)
    near = [block for block in blocks if block[1] > 0]
    far = [block for block in blocks if block[1] < 0]
    assert len(near) == len(far) == 3
    assert sum(block[0]["kind"] == "big" for block in near) == 2
    assert sum(block[0]["kind"] == "big" for block in far) == 2
    assert sum(block[0]["kind"] == "sky" for block in near) == 1
    assert sum(block[0]["kind"] == "sky" for block in far) == 1
    big_z = sorted(block[3] for block in near if block[0]["kind"] == "big")
    assert np.allclose(big_z, [0.175, 0.525])
    sky = [block for block in near if block[0]["kind"] == "sky"][0]
    assert abs(sky[3] - 0.1) < 1e-9
    assert abs(abs(sky[2]) - 0.30) < 1e-9


def test_count_split_for_all_matrix_cases():
    for big_count, sky_count in ((2, 1), (4, 2), (6, 3), (10, 5), (4, 3), (6, 2)):
        blocks = _blocks(big_count, sky_count)
        near = [block for block in blocks if block[1] > 0]
        far = [block for block in blocks if block[1] < 0]
        assert sum(block[0]["kind"] == "big" for block in near) == (big_count + 1) // 2
        assert sum(block[0]["kind"] == "big" for block in far) == big_count // 2
        assert sum(block[0]["kind"] == "sky" for block in near) == (sky_count + 1) // 2
        assert sum(block[0]["kind"] == "sky" for block in far) == sky_count // 2
        for side in (near, far):
            big_layers = [block[3] for block in side if block[0]["kind"] == "big"]
            assert len(big_layers) <= 3 * 3
            sky_layers = [block[3] for block in side if block[0]["kind"] == "sky"]
            if sky_layers:
                assert max(sky_layers) <= 0.3 + 1e-9


def test_layout_has_no_block_overlap():
    for big_count, sky_count in ((2, 1), (4, 2), (6, 3), (10, 5), (4, 3), (6, 2)):
        _assert_no_overlap(_blocks(big_count, sky_count))


def test_layout_is_deterministic_for_same_seed():
    first = _blocks(4, 2, seed=7)
    second = _blocks(4, 2, seed=7)
    assert first == second


def test_stack_offset_changes_upper_layers():
    aligned = _blocks(4, 2)
    offset = _blocks(4, 2, stack_offset=0.1, stack_yaw_jitter=math.radians(10.0))
    assert aligned != offset


def test_sky_edge_moves_sky_blocks_to_edge():
    blocks = _blocks(4, 3, sky_edge=True)
    sky = [block for block in blocks if block[0]["kind"] == "sky"]
    assert sky
    assert all(abs(abs(block[2]) - 0.40) < 1e-9 for block in sky)


def test_sky_side_swap_mirrors_sky_y():
    alternate = _blocks(4, 2)
    swap = _blocks(4, 2, sky_side="swap")
    alt_sky = sorted(block[2] for block in alternate if block[0]["kind"] == "sky")
    swap_sky = sorted(block[2] for block in swap if block[0]["kind"] == "sky")
    assert np.allclose(alt_sky, [-0.30, -0.30])
    assert np.allclose(swap_sky, [0.30, 0.30])
    alt_near = [block[2] for block in alternate if block[0]["kind"] == "sky" and block[1] > 0]
    swap_near = [block[2] for block in swap if block[0]["kind"] == "sky" and block[1] > 0]
    assert alt_near == [-0.30]
    assert swap_near == [0.30]


def test_layout_bounds_and_height():
    for big_count, sky_count in ((2, 1), (4, 2), (6, 3), (10, 5), (4, 3), (6, 2)):
        for block in _blocks(big_count, sky_count):
            assert abs(block[1]) <= 0.56
            assert abs(block[2]) <= 0.56
            assert block[3] >= 0.1 - 1e-9
            assert block[3] <= 1.05 + 1e-9