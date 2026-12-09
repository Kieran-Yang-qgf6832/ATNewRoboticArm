"""vision 子包共享的算法常量与统计工具。"""

import numpy as np

from usb_view.constants import BIG_HALF, BIG_HEIGHT, SKY_HALF

BIG_LAYER_BOUNDARY = 0.01
SINGLE_BIG_SPAN = 0.27
BIG_XY_SPAN_MIN = 0.28
CLUSTER_MIN_POINTS = 10
SKY_MIN_POINTS = 120
SKY_XY_SPAN_MIN = 0.12
SKY_MERGE_GAP = 0.12
SKY_MAX_SPAN = 0.24
SKY_MIN_REP_POINTS = 12
COLUMN_RADIUS = 0.25
COLUMN_MIN_POINTS = 12
COLUMN_MAX_OFFSET = 0.12
COLUMN_MIN_MASK_PIXELS = 300
VALIDATE_MIN_INSIDE = {"big": 0.50, "sky": 0.35}
VALIDATE_MIN_COVERAGE = {"big": 0.015, "sky": 0.030}
VALIDATE_MIN_PIXELS = {"big": 50, "sky": 25}
WORLD_XY_LIMIT = 0.45
VOXEL_SIZE = 0.008
PIXEL_STRIDE = 2
PIXEL_SAMPLES = PIXEL_STRIDE * PIXEL_STRIDE
ROI_LEFT_MARGIN = 96
ROI_EDGE_MARGIN = 24
CLUSTER_CELL = 0.012
FIT_MAX_POINTS = 900
FIT_ITERATIONS = 16


def _percentile_pair_1d(values, low, high):
    """一次分区计算两个分位数(线性插值), 与 np.percentile 等价。"""
    values = np.asarray(values, dtype=float)
    n = values.size
    if n == 0:
        return 0.0, 0.0
    if n == 1:
        return float(values[0]), float(values[0])
    pos_low = low / 100.0 * (n - 1)
    pos_high = high / 100.0 * (n - 1)
    indices = sorted({int(np.floor(pos_low)), int(np.ceil(pos_low)),
                      int(np.floor(pos_high)), int(np.ceil(pos_high))})
    part = np.partition(values, indices)

    def value_at(pos):
        k = int(np.floor(pos))
        frac = pos - k
        return part[k] if frac == 0 else part[k] * (1.0 - frac) + part[k + 1] * frac

    return float(value_at(pos_low)), float(value_at(pos_high))


def _percentile_pair_axis0(values, low, high):
    """按列求两个分位数(线性插值), 等价于 np.percentile(..., axis=0)。"""
    values = np.asarray(values, dtype=float)
    n = values.shape[0]
    if n == 0:
        return None, None
    if n == 1:
        return values[0], values[0]
    pos_low = low / 100.0 * (n - 1)
    pos_high = high / 100.0 * (n - 1)
    indices = sorted({int(np.floor(pos_low)), int(np.ceil(pos_low)),
                      int(np.floor(pos_high)), int(np.ceil(pos_high))})
    part = np.partition(values, indices, axis=0)

    def value_at(pos):
        k = int(np.floor(pos))
        frac = pos - k
        return part[k] if frac == 0 else part[k] * (1.0 - frac) + part[k + 1] * frac

    return value_at(pos_low), value_at(pos_high)


def big_layer_ranges(z_high):
    """按已知块高生成所有非空层的 (z_low, z_high, z_center)。"""
    usable = max(0.0, float(z_high) - BIG_LAYER_BOUNDARY)
    count = max(1, int(np.ceil(usable / BIG_HEIGHT)))
    return tuple(
        (
            k * BIG_HEIGHT + BIG_LAYER_BOUNDARY,
            (k + 1) * BIG_HEIGHT - BIG_LAYER_BOUNDARY,
            (k + 0.5) * BIG_HEIGHT,
        )
        for k in range(count)
    )