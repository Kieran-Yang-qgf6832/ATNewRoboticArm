"""双目识别主流程: 视差 -> 点云 -> 聚类/分层 -> 候选补测 -> 校验去重。"""

import numpy as np

from usb_view.vision import candidates as candidates_module
from usb_view.vision import detection as detection_module
from usb_view.vision.candidates import (
    column_augment,
    detect_red_sky,
    filter_big_near_sky,
    filter_weak_big_detections,
    monocular_sky_candidates,
    snap_column_positions,
    validate_detection,
)
from usb_view.vision.clustering import (
    cluster_points,
    merge_blue_groups,
    segment_by_color,
    split_oversized_cluster,
    voxel_group,
)
from usb_view.vision.common import (
    BIG_XY_SPAN_MIN,
    CLUSTER_MIN_POINTS,
    FIT_MAX_POINTS,
    PIXEL_SAMPLES,
    SINGLE_BIG_SPAN,
    SKY_MAX_SPAN,
    SKY_MIN_POINTS,
    SKY_XY_SPAN_MIN,
    _percentile_pair_axis0,
    big_layer_ranges,
)
from usb_view.vision.detection import build_detection, suppress_duplicates
from usb_view.vision.stereo import (
    SGBM_BLOCK_SIZE,
    SGBM_NUM_DISPARITIES,
    color_masks,
    compute_disparity_roi,
    masked_points,
)


def recognize(model, data, rig, images=None, params=None):
    if images is None:
        left, right = rig.render(model, data)
    else:
        left, right = images
    params = params or {}
    zone_xy = np.asarray((params.get("zone_center") or (0.0, 0.0))[:2], dtype=float)
    detection_module.WORLD_XY_CENTER = zone_xy
    candidates_module.WORLD_XY_CENTER = zone_xy
    color = params.get("color") or {}
    sgbm = params.get("sgbm") or {}
    red, blue = color_masks(
        left, color.get("red_ranges"), color.get("blue_ranges")
    )
    disparity = compute_disparity_roi(
        left,
        right,
        red,
        blue,
        int(sgbm.get("num_disparities", SGBM_NUM_DISPARITIES)),
        int(sgbm.get("block_size", SGBM_BLOCK_SIZE)),
    )
    extracted = masked_points(rig, disparity, red, blue)
    detections = []
    if extracted is None:
        return detections, left, disparity
    points, is_blue, ys, xs = extracted
    first_indices, inverse = voxel_group(points)
    down_points = points[first_indices]
    down_blue = is_blue[first_indices]

    voxel_order = np.argsort(inverse, kind="stable")
    voxel_bounds = np.searchsorted(
        inverse[voxel_order], np.arange(len(first_indices) + 1)
    )
    voxel_point_ids = [
        voxel_order[voxel_bounds[index] : voxel_bounds[index + 1]]
        for index in range(len(first_indices))
    ]

    down_groups = segment_by_color(down_points, down_blue)
    down_groups = merge_blue_groups(down_points, down_blue, down_groups)

    group_of_voxel = np.full(len(first_indices), -1, dtype=int)
    items = []
    group_rep_ids = {}
    next_group_id = 0
    red_groups = []
    for indices, group_has_blue in down_groups:
        indices = np.asarray(indices, dtype=np.int64)
        if not group_has_blue:
            red_groups.append(indices)
            continue
        for part_ids in split_oversized_cluster(
            down_points, indices, max_span=SKY_MAX_SPAN
        ):
            if len(part_ids) < CLUSTER_MIN_POINTS:
                continue
            group_of_voxel[part_ids] = next_group_id
            items.append((next_group_id, True, None))
            group_rep_ids[next_group_id] = np.asarray(part_ids, dtype=np.int64)
            next_group_id += 1

    red_rep_ids = (
        np.concatenate(red_groups) if red_groups else np.empty(0, dtype=np.int64)
    )

    layer_points = {}
    layer_clusters = {}
    layer_ranges = (
        big_layer_ranges(np.percentile(down_points[red_rep_ids, 2], 99.5))
        if len(red_rep_ids) > 0
        else ()
    )
    for z_low, z_high, layer_center_z in layer_ranges:
        z = down_points[red_rep_ids, 2]
        layer_rep_ids = red_rep_ids[(z >= z_low) & (z <= z_high)]
        layer_points[layer_center_z] = layer_rep_ids
        layer_clusters[layer_center_z] = []
        if len(layer_rep_ids) < CLUSTER_MIN_POINTS:
            continue
        labels = cluster_points(down_points[layer_rep_ids])
        label_order = np.argsort(labels, kind="stable")
        sorted_labels = labels[label_order]
        for label in np.unique(labels):
            if label < 0:
                continue
            start = int(np.searchsorted(sorted_labels, label, side="left"))
            end = int(np.searchsorted(sorted_labels, label, side="right"))
            cluster_rep_ids = layer_rep_ids[label_order[start:end]]
            if len(cluster_rep_ids) < CLUSTER_MIN_POINTS:
                continue
            layer_clusters[layer_center_z].append(np.asarray(cluster_rep_ids, dtype=np.int64))
            low, high = _percentile_pair_axis0(
                down_points[cluster_rep_ids, :3], 1, 99
            )
            spans = high - low
            if spans[2] < 0.24 and max(spans[0], spans[1]) < 0.30:
                continue
            for part_ids in split_oversized_cluster(down_points, cluster_rep_ids):
                group_of_voxel[part_ids] = next_group_id
                items.append((next_group_id, False, float(layer_center_z)))
                group_rep_ids[next_group_id] = np.asarray(part_ids, dtype=np.int64)
                next_group_id += 1

    labels_all = group_of_voxel[inverse]
    group_slices = {}
    full_order = np.argsort(labels_all, kind="stable")
    sorted_labels = labels_all[full_order]
    for group_id, _, _ in items:
        start = int(np.searchsorted(sorted_labels, group_id, side="left"))
        end = int(np.searchsorted(sorted_labels, group_id, side="right"))
        group_slices[group_id] = (start, end)

    sky_min_points = max(1, SKY_MIN_POINTS // PIXEL_SAMPLES)

    def build_item(item):
        group_id, group_has_blue, layer_center_z = item
        start, end = group_slices[group_id]
        idx = full_order[start:end]
        cluster_points_ = points[idx]
        if len(cluster_points_) < 30:
            return []
        cluster_blue = is_blue[idx]
        cluster_ys, cluster_xs = ys[idx], xs[idx]

        if group_has_blue:
            if len(cluster_points_) >= sky_min_points:
                det = build_detection(
                    cluster_points_, cluster_blue, "sky", rig, cluster_ys, cluster_xs
                )
                if det:
                    det.group_id = group_id
                    return [det]
            return []

        stat_points = cluster_points_[
            :: max(1, int(np.ceil(len(cluster_points_) / FIT_MAX_POINTS)))
        ]
        box_low, box_high = _percentile_pair_axis0(stat_points[:, :3], 1, 99)
        spans = box_high - box_low
        is_big = bool(
            spans[2] > SINGLE_BIG_SPAN or max(spans[0], spans[1]) > BIG_XY_SPAN_MIN
        )
        if is_big:
            det = build_detection(
                cluster_points_,
                cluster_blue,
                "big",
                rig,
                cluster_ys,
                cluster_xs,
                z_center=layer_center_z,
            )
        else:
            det = None
            if (
                len(cluster_points_) >= sky_min_points
                and max(spans[0], spans[1]) > SKY_XY_SPAN_MIN
            ):
                det = build_detection(
                    cluster_points_, cluster_blue, "sky", rig, cluster_ys, cluster_xs
                )
        if det:
            det.group_id = group_id
            if det.category == "big" and det.visible_pixels >= 1000:
                det.validate_result = True
            return [det]
        return []

    built = [build_item(item) for item in items]
    detections = [det for group in built for det in group]
    strong_bigs = [
        det
        for det in detections
        if det.category == "big" and det.visible_pixels >= 1000
    ]
    # 交接区可以整体平移到机械臂前方；simple_scene 判据要相对交接区中心，
    # 不能写死世界原点。未传 zone_center 时保持原行为。
    zone_center = params.get("zone_center") or (0.0, 0.0, 0.0)
    zone_x = float(zone_center[0])
    simple_scene = bool(strong_bigs) and all(
        abs(float(det.position[0]) - zone_x) <= 0.16 for det in strong_bigs
    )
    # stack 模式的天空块可能在塔顶只露出红面，不能按 simple_scene 跳过红面找回。
    stack_mode = bool(params.get("stack_mode", False))
    used_rep = set()
    for det in detections:
        group_id = getattr(det, "group_id", None)
        rep_ids = group_rep_ids.get(group_id) if group_id is not None else None
        if rep_ids is not None:
            used_rep.update(np.asarray(rep_ids).tolist())

    def red_sky(used):
        return detect_red_sky(
            detections,
            red_rep_ids,
            used,
            down_points,
            points,
            is_blue,
            ys,
            xs,
            voxel_point_ids,
            rig,
        )

    if stack_mode:
        # 先让天空块认领自己的红点，再由柱状补测补大块，避免天空块被补成高位大块。
        detections.extend(red_sky(used_rep))
        extra_big, used_rep = column_augment(
            detections,
            layer_points,
            layer_clusters,
            group_rep_ids,
            down_points,
            points,
            is_blue,
            ys,
            xs,
            voxel_point_ids,
            rig,
        )
        detections.extend(extra_big)
    elif simple_scene:
        detections = [
            det
            for det in detections
            if det.category != "sky" or det.visible_pixels >= 500
        ]
    else:
        extra_big, used_rep = column_augment(
            detections,
            layer_points,
            layer_clusters,
            group_rep_ids,
            down_points,
            points,
            is_blue,
            ys,
            xs,
            voxel_point_ids,
            rig,
        )
        detections.extend(extra_big)
        detections.extend(red_sky(used_rep))
    if stack_mode or not simple_scene:
        detections = [
            det
            for det in detections
            if getattr(det, "prior", False)
            or getattr(det, "force_keep", False)
            or validate_detection(det, rig)
        ]
        if not stack_mode:
            detections.extend(monocular_sky_candidates(detections, red, blue, rig))
        detections = [det for det in detections if not getattr(det, "superseded", False)]
        detections = filter_weak_big_detections(detections, points, rig)
        if not stack_mode:
            detections = filter_big_near_sky(detections)
        snap_column_positions(detections)
    return suppress_duplicates(detections), left, disparity
