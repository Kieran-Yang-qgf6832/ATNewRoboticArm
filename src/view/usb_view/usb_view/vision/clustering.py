"""点云聚类、分层与颜色分割。"""

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from usb_view.vision.common import (
    BIG_HEIGHT,
    CLUSTER_CELL,
    CLUSTER_MIN_POINTS,
    SKY_MERGE_GAP,
    SKY_MAX_SPAN,
    VOXEL_SIZE,
    _percentile_pair_axis0,
)

_NEIGHBORHOOD = np.ones((3, 3, 3), dtype=bool)


def cluster_points(points):
    """12mm 网格 26 邻接连通域聚类。"""
    if len(points) == 0:
        return np.empty(0, dtype=np.int64)
    extent = float(np.max(points.max(axis=0) - points.min(axis=0)))
    cell = max(CLUSTER_CELL, extent / 128.0)
    keys = np.floor(points / cell).astype(np.int64)
    keys -= keys.min(axis=0)
    shape = tuple(int(v) + 1 for v in keys.max(axis=0))
    grid = np.zeros(shape, dtype=bool)
    grid[keys[:, 0], keys[:, 1], keys[:, 2]] = True
    labels_grid, count = ndimage.label(grid, structure=_NEIGHBORHOOD)
    if count == 0:
        return np.zeros(len(points), dtype=np.int64)
    return labels_grid[keys[:, 0], keys[:, 1], keys[:, 2]].astype(np.int64) - 1


def split_oversized_cluster(points, indices, depth=0, max_span=None):
    """递归按密度谷切开同层粘连的多个块，直到每份接近单块宽度。"""
    if depth >= 5 or len(indices) < 2 * CLUSTER_MIN_POINTS:
        return [indices]
    p = points[indices]
    low, high = _percentile_pair_axis0(p[:, :2], 1, 99)
    spans = high - low
    axis = int(np.argmax(spans))
    limit = BIG_HEIGHT * 1.5 if max_span is None else float(max_span)
    if spans[axis] <= limit:
        return [indices]

    values = p[:, axis]
    bin_width = 0.02
    bins = np.arange(low[axis], high[axis] + bin_width, bin_width)
    split_value = 0.5 * (low[axis] + high[axis])
    if len(bins) >= 5:
        hist, _ = np.histogram(values, bins=bins)
        smoothed = np.convolve(hist, np.ones(3), mode="same")
        centers = 0.5 * (bins[:-1] + bins[1:])
        margin = 0.2 * (high[axis] - low[axis])
        interior = np.where(
            (centers >= low[axis] + margin) & (centers <= high[axis] - margin)
        )[0]
        if len(interior) > 0:
            split_value = float(centers[interior[int(np.argmin(smoothed[interior]))]])

    left = indices[values < split_value]
    right = indices[values >= split_value]
    if len(left) < CLUSTER_MIN_POINTS or len(right) < CLUSTER_MIN_POINTS:
        middle = 0.5 * (low[axis] + high[axis])
        left, right = indices[values < middle], indices[values >= middle]
    if len(left) < CLUSTER_MIN_POINTS or len(right) < CLUSTER_MIN_POINTS:
        return [indices]
    return split_oversized_cluster(points, left, depth + 1, max_span=limit) + split_oversized_cluster(
        points, right, depth + 1, max_span=limit
    )


def merge_blue_groups(points, is_blue, groups):
    """合并同一天空块被遮挡切开的邻近蓝色小簇, 合并后跨度不得超单块宽度。"""
    blue_groups = []
    red_groups = []
    for indices, has_blue in groups:
        indices = np.asarray(indices, dtype=np.int64)
        if has_blue:
            blue_groups.append(indices)
        else:
            red_groups.append((indices, False))
    if len(blue_groups) <= 1:
        return [(indices, True) for indices in blue_groups] + red_groups

    blue_points = []
    trees = []
    boxes = []
    for indices in blue_groups:
        blue = points[indices[is_blue[indices]]]
        blue_points.append(blue)
        trees.append(None)
        if len(blue) > 0:
            boxes.append((
                float(blue[:, 0].min()),
                float(blue[:, 1].min()),
                float(blue[:, 0].max()),
                float(blue[:, 1].max()),
            ))
        else:
            boxes.append(None)

    def box_gap(first, second):
        if first is None or second is None:
            return float("inf")
        dx = max(first[0] - second[2], second[0] - first[2], 0.0)
        dy = max(first[1] - second[3], second[1] - first[3], 0.0)
        return max(dx, dy)

    changed = True
    while changed and len(blue_groups) > 1:
        changed = False
        for i in range(len(blue_groups)):
            blue_first = blue_points[i]
            if len(blue_first) == 0:
                continue
            for j in range(i + 1, len(blue_groups)):
                blue_second = blue_points[j]
                if len(blue_second) == 0:
                    continue
                if box_gap(boxes[i], boxes[j]) >= SKY_MERGE_GAP:
                    continue
                tree = trees[i]
                if tree is None:
                    tree = cKDTree(blue_first)
                    trees[i] = tree
                gap = float(tree.query(blue_second, k=1)[0].min())
                if gap >= SKY_MERGE_GAP:
                    continue
                merged_blue = np.concatenate([blue_first, blue_second])
                low, high = _percentile_pair_axis0(merged_blue, 1, 99)
                span = float(max(high[0] - low[0], high[1] - low[1]))
                if span <= SKY_MAX_SPAN:
                    blue_groups[i] = np.concatenate([blue_groups[i], blue_groups[j]])
                    blue_points[i] = merged_blue
                    trees[i] = None
                    boxes[i] = (
                        float(merged_blue[:, 0].min()),
                        float(merged_blue[:, 1].min()),
                        float(merged_blue[:, 0].max()),
                        float(merged_blue[:, 1].max()),
                    )
                    del blue_groups[j]
                    del blue_points[j]
                    del trees[j]
                    del boxes[j]
                    changed = True
                    break
            if changed:
                break
    return [(indices, True) for indices in blue_groups] + red_groups


def segment_by_color(points, is_blue, merge_distance=0.04):
    """颜色感知分割: 蓝簇与邻近红点合并为天空块, 其余红点单独聚类。"""
    groups = []
    red_used = np.zeros(len(points), dtype=bool)
    blue_indices = np.where(is_blue)[0]
    red_indices = np.where(~is_blue)[0]
    if len(blue_indices) > 0:
        blue_labels = cluster_points(points[blue_indices])
        blue_order = np.argsort(blue_labels, kind="stable")
        sorted_blue_labels = blue_labels[blue_order]
        if len(red_indices) > 0:
            tree = cKDTree(points[blue_indices])
            distances, nearest = tree.query(
                points[red_indices], k=1, distance_upper_bound=merge_distance
            )
            near = distances < merge_distance
            blue_of_red = np.full(len(red_indices), -1, dtype=np.int64)
            blue_of_red[near] = blue_labels[nearest[near]]
            red_order = np.argsort(blue_of_red, kind="stable")
            sorted_red_labels = blue_of_red[red_order]
        else:
            blue_of_red = np.empty(0, dtype=np.int64)
            red_order = np.empty(0, dtype=np.int64)
            sorted_red_labels = np.empty(0, dtype=np.int64)
        for label in np.unique(blue_labels):
            if label < 0:
                continue
            start = int(np.searchsorted(sorted_blue_labels, label, side="left"))
            end = int(np.searchsorted(sorted_blue_labels, label, side="right"))
            blue_ids = blue_indices[blue_order[start:end]]
            if len(red_indices) > 0:
                red_start = int(np.searchsorted(sorted_red_labels, label, side="left"))
                red_end = int(np.searchsorted(sorted_red_labels, label, side="right"))
                near_red = red_indices[red_order[red_start:red_end]]
            else:
                near_red = np.empty(0, dtype=int)
            groups.append((np.concatenate([blue_ids, near_red]), True))
            red_used[near_red] = True
    rest = np.where(~is_blue & ~red_used)[0]
    if len(rest) > 0:
        # 红点只作为后续按层重新聚类的点池, 此处无需先分组。
        groups.append((rest, False))
    return groups


def voxel_group(points, voxel_size=VOXEL_SIZE):
    """体素分组: 打包整数键后去重, 返回代表点索引与所有点的体素编号。"""
    keys = np.floor(points / voxel_size).astype(np.int64)
    keys -= keys.min(axis=0)
    span = keys.max(axis=0) + 1
    packed = (keys[:, 0] * span[1] + keys[:, 1]) * span[2] + keys[:, 2]
    _, first_indices, inverse = np.unique(
        packed, return_index=True, return_inverse=True
    )
    return first_indices, inverse


def split_z_layers(points, z_low, layer_height=BIG_HEIGHT, min_points=500):
    """按已知方块高度把竖直堆叠的同色物块分层, 返回 (层掩码, 层中心高度)。"""
    z = points[:, 2]
    z_high = float(np.percentile(z, 99))
    span = z_high - z_low
    count = max(1, int(np.ceil(span / layer_height)))
    layers = []
    for k in range(count):
        lo = z_low + k * layer_height
        hi = z_low + (k + 1) * layer_height
        mask = (z >= lo) & (z <= hi)
        if int(mask.sum()) >= min_points:
            layers.append((mask, z_low + (k + 0.5) * layer_height))
    return layers