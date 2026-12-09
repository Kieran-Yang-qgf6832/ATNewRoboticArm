"""场景布局: 条目生成、防重叠采样与分层堆叠。"""

import numpy as np

from usb_view.constants import BIG_HALF, SKY_HALF

DEFAULT_SEED = 42
HANDOVER_HALF = 0.5
MARGIN = 0.05
MAX_PILE_TOP = 0.40


def z_quat(angle):
    return [float(np.cos(angle / 2.0)), 0.0, 0.0, float(np.sin(angle / 2.0))]


def make_entries(big_count=4, sky_count=2):
    entries = []
    for i in range(int(big_count)):
        entries.append({"kind": "big", "idx": i, "half": BIG_HALF, "mass": 1.0})
    for i in range(int(sky_count)):
        entries.append(
            {
                "kind": "sky",
                "idx": i,
                "half": SKY_HALF,
                "mass": 0.5,
                "red_top": None,
            }
        )
    return entries


def sample_position(rng, half, piles, margin=0.02):
    """在交接区内采样一个与已有堆不重叠的位置。"""
    lim = HANDOVER_HALF - half - MARGIN
    for _ in range(300):
        x = float(rng.uniform(-lim, lim))
        y = float(rng.uniform(-lim, lim))
        ang = float(rng.uniform(-np.pi / 12.0, np.pi / 12.0))
        aabb_half = half * (abs(np.cos(ang)) + abs(np.sin(ang)))
        ok = True
        for p in piles:
            if (
                abs(x - p["x"]) < aabb_half + p["aabb_half"] + margin
                and abs(y - p["y"]) < aabb_half + p["aabb_half"] + margin
            ):
                ok = False
                break
        if ok:
            return x, y, ang, aabb_half
    return None


def pile_grid_centers(rng, count, spread=0.24, jitter=0.01):
    """在大方块堆数量变化时给出稳定的栅格中心。"""
    cols = int(np.ceil(np.sqrt(count)))
    rows = int(np.ceil(count / cols))
    xs = np.linspace(-spread, spread, cols)
    ys = np.linspace(-spread, spread, rows)
    centers = []
    for index in range(count):
        row, col = divmod(index, cols)
        centers.append(
            (
                float(xs[col] + rng.uniform(-jitter, jitter)),
                float(ys[row] + rng.uniform(-jitter, jitter)),
            )
        )
    return centers


def sky_grid_position(rng, index):
    """天空块摆放在近端两列, 保持每个块都能看到两个面。"""
    slots = [
        (0.25, -0.30),
        (0.25, -0.08),
        (0.25, 0.14),
        (0.25, 0.36),
        (0.40, -0.30),
        (0.40, -0.08),
        (0.40, 0.14),
        (0.40, 0.36),
    ]
    if index >= len(slots):
        return None
    x, y = slots[index]
    ang = float(rng.uniform(-np.pi / 12.0, np.pi / 12.0))
    return x, y, ang, SKY_HALF


def grid_position(half, piles, margin=0.01):
    """随机采样失败时, 用细栅格找一个不与已有堆重叠的位置。"""
    aabb_half = half
    for y in np.linspace(-0.38, 0.38, 9):
        for x in np.linspace(-0.38, 0.38, 9):
            if all(
                abs(x - p["x"]) >= aabb_half + p["aabb_half"] + margin
                or abs(y - p["y"]) >= aabb_half + p["aabb_half"] + margin
                for p in piles
            ):
                return float(x), float(y), 0.0, aabb_half
    return None


def legacy_place_blocks(rng, stack_offset=0.0, stack_yaw_jitter=0.0):
    """保留原 4 big + 2 sky、两个双层柱的可复现布局。"""
    entries = make_entries(4, 2)
    big_entries = [e for e in entries if e["kind"] == "big"]
    sky_entries = [e for e in entries if e["kind"] == "sky"]
    rng.shuffle(big_entries)
    rng.shuffle(sky_entries)

    out = []
    jitter = 0.03
    centers = [
        (float(rng.uniform(-jitter, jitter)), 0.25 + float(rng.uniform(-jitter, jitter))),
        (float(rng.uniform(-jitter, jitter)), -0.25 + float(rng.uniform(-jitter, jitter))),
    ]
    for i, (x, y) in enumerate(centers):
        ang = float(rng.uniform(-np.pi / 12.0, np.pi / 12.0))
        upper_x, upper_y, upper_ang = x, y, ang
        if stack_offset > 0:
            upper_x += float(rng.uniform(-stack_offset, stack_offset))
            upper_y += float(rng.uniform(-stack_offset, stack_offset))
        if stack_yaw_jitter > 0:
            upper_ang += float(rng.uniform(-stack_yaw_jitter, stack_yaw_jitter))
        out.append((big_entries[2 * i], x, y, BIG_HALF, ang, None))
        out.append((big_entries[2 * i + 1], upper_x, upper_y, 3.0 * BIG_HALF, upper_ang, None))

    first_red_top = bool(rng.integers(0, 2))
    for index, entry in enumerate(sky_entries):
        entry["red_top"] = first_red_top if index == 0 else not first_red_top
        x, y = (0.32, 0.18) if index == 0 else (0.32, -0.18)
        ang = float(rng.uniform(-np.pi / 12.0, np.pi / 12.0))
        out.append((entry, x, y, SKY_HALF, ang, entry["red_top"]))
    return out


def place_blocks(
    rng,
    big_count=4,
    sky_count=2,
    max_big_layers=3,
    stack_offset=0.0,
    stack_yaw_jitter=0.0,
):
    """按数量生成防重叠布局; 大块分层堆叠, 天空块平铺且颜色朝向独立随机。"""
    if int(big_count) == 4 and int(sky_count) == 2 and int(max_big_layers) == 3:
        return legacy_place_blocks(rng, stack_offset, stack_yaw_jitter)

    entries = make_entries(big_count, sky_count)
    big_entries = [e for e in entries if e["kind"] == "big"]
    sky_entries = [e for e in entries if e["kind"] == "sky"]

    # 天空块也要留出平铺空间: 大块堆数多时自动加高, 而不是把地面占满。
    pile_limit = max(1, int((0.75 - 0.05 * len(sky_entries)) / 0.20))
    max_layers = max(1, int(max_big_layers), int(np.ceil(len(big_entries) / pile_limit)))
    pile_count = max(1, int(np.ceil(len(big_entries) / max_layers)))
    base, extra = divmod(len(big_entries), pile_count)
    pile_sizes = [base + (1 if i < extra else 0) for i in range(pile_count)]
    centers = pile_grid_centers(rng, pile_count)

    piles = []
    out = []
    for (x, y), size in zip(centers, pile_sizes):
        base_ang = float(rng.uniform(-np.pi / 12.0, np.pi / 12.0))
        aabb_half = BIG_HALF * (abs(np.cos(base_ang)) + abs(np.sin(base_ang)))
        piles.append({"x": x, "y": y, "aabb_half": aabb_half})
        for layer in range(size):
            entry = big_entries.pop(0)
            layer_x = x + float(rng.uniform(-stack_offset, stack_offset)) * layer
            layer_y = y + float(rng.uniform(-stack_offset, stack_offset)) * layer
            layer_ang = base_ang + float(rng.uniform(-stack_yaw_jitter, stack_yaw_jitter)) * layer
            z = BIG_HALF + 2.0 * layer * BIG_HALF
            out.append((entry, layer_x, layer_y, z, layer_ang, None))

    for sky_index, entry in enumerate(sky_entries):
        entry["red_top"] = bool(rng.integers(0, 2))
        position = sample_position(rng, SKY_HALF, piles, margin=0.01)
        if position is None:
            position = grid_position(SKY_HALF, piles, margin=0.0)
        if position is None:
            position = sample_position(rng, SKY_HALF, piles, margin=-0.06)
        if position is None:
            position = (float(rng.uniform(-0.3, 0.3)), float(rng.uniform(-0.3, 0.3)), 0.0, SKY_HALF)
        x, y, ang, aabb_half = position
        piles.append({"x": x, "y": y, "aabb_half": aabb_half})
        out.append((entry, x, y, SKY_HALF, ang, entry["red_top"]))
    return out