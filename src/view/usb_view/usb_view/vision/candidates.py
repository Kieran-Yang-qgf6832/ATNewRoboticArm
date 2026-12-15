"""候选构建、结构先验补测与检测过滤。"""

import cv2
import numpy as np

from usb_view import geometry
from usb_view.constants import BIG_HALF, SKY_HALF
from usb_view.vision.clustering import cluster_points
from usb_view.vision.common import (
    COLUMN_MAX_OFFSET,
    COLUMN_MIN_POINTS,
    COLUMN_RADIUS,
    PIXEL_SAMPLES,
    SKY_MAX_SPAN,
    SKY_MIN_REP_POINTS,
    SKY_XY_SPAN_MIN,
    VALIDATE_MIN_COVERAGE,
    VALIDATE_MIN_INSIDE,
    VALIDATE_MIN_PIXELS,
    WORLD_XY_LIMIT,
    _percentile_pair_axis0,
)
from usb_view.vision.detection import Detection, build_detection
from usb_view.vision.pose import make_quaternion

WORLD_XY_CENTER = np.zeros(2)


def _project_polygon(center, quaternion, size, rig):
    """把立方体 8 角点投影到左目, 返回像素凸包。"""
    uv, depth = geometry.project_cube_points(
        center, quaternion, size, rig, rig.left_position
    )
    if np.any(depth <= 0.01):
        return None
    pixel = np.round(uv).astype(np.int32)
    return cv2.convexHull(pixel)


def _polygon_inside_ratio(mask, polygon, visible=None):
    """可见采样点落在投影轮廓内的比例。"""
    if visible is None:
        visible = int(mask.sum())
    if polygon is None or visible == 0:
        return 0.0
    x, y, width, height = cv2.boundingRect(polygon)
    x0 = max(0, x)
    y0 = max(0, y)
    x1 = min(mask.shape[1], x + width)
    y1 = min(mask.shape[0], y + height)
    if x1 <= x0 or y1 <= y0:
        return 0.0
    region = np.zeros((y1 - y0, x1 - x0), dtype=np.uint8)
    shifted = polygon - np.array([[x0, y0]], dtype=np.int32)
    cv2.fillPoly(region, [shifted], 1)
    visible_region = mask[y0:y1, x0:x1] > 0
    inside = int(np.count_nonzero(visible_region & (region > 0)))
    return inside / visible


def _det_polygon(det, rig):
    polygon = getattr(det, "cached_polygon", None)
    if polygon is None:
        polygon = _project_polygon(det.position, det.quaternion, det.size, rig)
        det.cached_polygon = polygon
    return polygon


def _mask_inside_ratio(det, rig):
    return _polygon_inside_ratio(det.mask, _det_polygon(det, rig), det.visible_pixels)


def _projected_pixel_area(det, rig):
    polygon = _det_polygon(det, rig)
    if polygon is None:
        return 0.0
    return float(cv2.contourArea(polygon))


def validate_detection(det, rig):
    """可见像素量、可见覆盖率与投影轮廓一致性三重校验。"""
    cached = getattr(det, "validate_result", None)
    if cached is not None:
        return cached
    visible = det.visible_pixels
    if visible < VALIDATE_MIN_PIXELS[det.category]:
        det.validate_result = False
        return False
    area = _projected_pixel_area(det, rig)
    if area <= 1.0:
        det.validate_result = False
        return False
    coverage = visible * PIXEL_SAMPLES / area
    if coverage < VALIDATE_MIN_COVERAGE[det.category]:
        det.validate_result = False
        return False
    result = _mask_inside_ratio(det, rig) >= VALIDATE_MIN_INSIDE[det.category]
    det.validate_result = result
    return result


def _merge_layer_clusters(down_points, cluster_ids, radius=0.16):
    """把同层被遮挡切成多段但间距很小的簇合并为候选组。"""
    groups = [np.asarray(ids, dtype=np.int64) for ids in cluster_ids]
    while len(groups) > 1:
        centers = np.array(
            [down_points[group, :2].mean(axis=0) for group in groups], dtype=float
        )
        merged = False
        for first in range(len(groups) - 1):
            distances = np.linalg.norm(centers[first + 1 :] - centers[first], axis=1)
            hits = np.where(distances <= radius)[0]
            if len(hits) == 0:
                continue
            second = first + 1 + int(hits[0])
            groups[first] = np.concatenate([groups[first], groups[second]])
            del groups[second]
            merged = True
            break
        if not merged:
            break
    return groups


def _build_big_candidate(all_ids, points, is_blue, ys, xs, rig, z_center):
    candidate_points = points[all_ids]
    low, high = _percentile_pair_axis0(candidate_points[:, :3], 1, 99)
    spans = high - low
    if spans[2] < 0.24 and max(spans[0], spans[1]) < 0.30:
        return None
    det = build_detection(
        points[all_ids],
        is_blue[all_ids],
        "big",
        rig,
        ys[all_ids],
        xs[all_ids],
        z_center=z_center,
    )
    if det is not None and validate_detection(det, rig):
        det.group_id = None
        return det
    if spans[0] <= 0.08 and spans[1] <= 0.08 and spans[2] >= 0.24:
        center = candidate_points.mean(axis=0)
        center[0] -= BIG_HALF * (1.0 if rig.left_position[0] > center[0] else -1.0)
        center[1] -= BIG_HALF * (1.0 if rig.left_position[1] > center[1] else -1.0)
        center[2] = float(z_center)
        if (abs(center[0] - WORLD_XY_CENTER[0]) > WORLD_XY_LIMIT
                or abs(center[1] - WORLD_XY_CENTER[1]) > WORLD_XY_LIMIT):
            return None
        mask = np.zeros((rig.height, rig.width), dtype=np.uint8)
        mask[ys[all_ids], xs[all_ids]] = 1
        det = Detection(
            "big",
            center,
            make_quaternion(0.0),
            [2.0 * BIG_HALF, 2.0 * BIG_HALF, 2.0 * BIG_HALF],
            mask,
            candidate_points,
        )
        det.group_id = None
        if validate_detection(det, rig):
            return det
    return None


def column_augment(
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
):
    """结构先验补测: 同层碎簇合并、窄条边缘回退、软约束柱跨层传播。"""
    used_rep = set()
    for det in detections:
        group_id = getattr(det, "group_id", None)
        rep_ids = group_rep_ids.get(group_id) if group_id is not None else None
        if rep_ids is not None:
            used_rep.update(np.asarray(rep_ids).tolist())
    occupied = [
        det
        for det in detections
        if getattr(det, "monocular", False)
        or getattr(det, "prior", False)
        or validate_detection(det, rig)
    ]
    added = []

    layer_centers = {}
    for z_center, clusters in layer_clusters.items():
        layer_centers[z_center] = [
            down_points[np.asarray(group, dtype=np.int64), :2].mean(axis=0)
            for group in clusters
        ]

    def has_column_support(z_center, centroid):
        for other_z, centers in layer_centers.items():
            if abs(float(other_z) - float(z_center)) < 0.10:
                continue
            for center in centers:
                if float(np.linalg.norm(center - centroid)) < 0.15:
                    return True
        return False

    weak = []
    for z_center, clusters in layer_clusters.items():
        for group in _merge_layer_clusters(down_points, clusters):
            if len(group) < COLUMN_MIN_POINTS:
                continue
            centroid = down_points[np.asarray(group, dtype=np.int64), :2].mean(axis=0)
            low, high = _percentile_pair_axis0(
                down_points[np.asarray(group, dtype=np.int64), :3], 1, 99
            )
            spans = high - low
            if (
                not has_column_support(z_center, centroid)
                and max(spans[0], spans[1]) < 0.30
            ):
                continue
            all_ids = np.concatenate([voxel_point_ids[rep_id] for rep_id in group])
            det = _build_big_candidate(
                all_ids, points, is_blue, ys, xs, rig, z_center
            )
            if det is None:
                continue
            nearby = [
                other
                for other in occupied
                if other.category == "big"
                and float(np.linalg.norm(other.position - det.position)) < 0.15
            ]
            if nearby:
                best_old = max(nearby, key=lambda item: _cube_visibility(item, points, rig))
                old_score = _cached_cube_visibility(best_old, points, rig)
                new_score = _cached_cube_visibility(det, points, rig)
                if new_score <= old_score * 1.25 + 0.02:
                    continue
                best_old.superseded = True
            if any(
                other.category == "sky"
                and float(np.linalg.norm(other.position[:2] - det.position[:2]))
                < 0.24
                for other in occupied
            ):
                continue
            area = _projected_pixel_area(det, rig)
            coverage = det.visible_pixels * PIXEL_SAMPLES / area if area else 0.0
            weak.append((z_center, group, det, coverage))

    groups_of_weak = []
    for item in weak:
        for cluster in groups_of_weak:
            if (
                float(
                    np.linalg.norm(
                        cluster[0][2].position[:2] - item[2].position[:2]
                    )
                )
                <= 0.18
            ):
                cluster.append(item)
                break
        else:
            groups_of_weak.append([item])
    for cluster in groups_of_weak:
        layers = {round(float(item[0]), 3) for item in cluster}
        if len(layers) < 2 and max(item[3] for item in cluster) < 0.06:
            continue
        for z_center, group, det, _coverage in cluster:
            occupied.append(det)
            added.append(det)
            used_rep.update(np.asarray(group).tolist())

    occupied = [det for det in occupied if not getattr(det, "superseded", False)]
    anchor_pool = sorted(
        [det for det in occupied if det.category == "big"],
        key=lambda det: -det.visible_pixels,
    )
    anchors = []
    for det in anchor_pool:
        if all(
            float(np.linalg.norm(det.position[:2] - kept.position[:2])) > 0.15
            for kept in anchors
        ):
            anchors.append(det)
    for anchor in anchors:
        for direction in (-1, 1):
            current_xy = np.asarray(anchor.position[:2], dtype=float)
            z_order = sorted(layer_points, reverse=(direction < 0))
            for z_center in z_order:
                if direction < 0 and z_center >= float(anchor.position[2]) - 0.10:
                    continue
                if direction > 0 and z_center <= float(anchor.position[2]) + 0.10:
                    continue
                rep_ids = np.asarray(layer_points[z_center], dtype=np.int64)
                if len(rep_ids) == 0:
                    continue
                distances = np.sum(
                    (down_points[rep_ids, :2] - current_xy) ** 2, axis=1
                )
                selected = [
                    int(rep_id)
                    for rep_id, distance in zip(rep_ids, distances)
                    if distance <= COLUMN_RADIUS**2 and int(rep_id) not in used_rep
                ]
                if len(selected) < COLUMN_MIN_POINTS:
                    continue
                all_ids = np.concatenate(
                    [voxel_point_ids[rep_id] for rep_id in selected]
                )
                det = _build_big_candidate(
                    all_ids, points, is_blue, ys, xs, rig, z_center
                )
                if det is None:
                    if len(selected) < 15:
                        continue
                    center = np.array([current_xy[0], current_xy[1], z_center])
                    mask = np.zeros((rig.height, rig.width), dtype=np.uint8)
                    mask[ys[all_ids], xs[all_ids]] = 1
                    det = Detection(
                        "big",
                        center,
                        list(anchor.quaternion),
                        [2.0 * BIG_HALF, 2.0 * BIG_HALF, 2.0 * BIG_HALF],
                        mask,
                        points[all_ids],
                    )
                    det.group_id = None
                    det.prior = True
                    if int(mask.sum()) < 15 or _mask_inside_ratio(det, rig) < 0.45:
                        continue
                if (
                    float(np.linalg.norm(det.position[:2] - current_xy))
                    > COLUMN_MAX_OFFSET
                ):
                    continue
                if any(
                    other.category == "big"
                    and float(np.linalg.norm(other.position - det.position)) < 0.15
                    for other in occupied
                ):
                    continue
                if any(
                    other.category == "sky"
                    and float(np.linalg.norm(other.position[:2] - det.position[:2]))
                    < 0.24
                    for other in occupied
                ):
                    continue

                occupied.append(det)
                added.append(det)
                used_rep.update(selected)
                current_xy = np.asarray(det.position[:2], dtype=float)

    for anchor in anchors:
        if anchor.visible_pixels < 300:
            continue
        if float(anchor.position[1]) > -0.12:
            continue
        column_members = [
            det
            for det in occupied
            if det.category == "big"
            and float(np.linalg.norm(det.position[:2] - anchor.position[:2])) < 0.15
        ]
        if len(column_members) != 1:
            continue
        for z_center in sorted(layer_points):
            if abs(float(z_center) - float(anchor.position[2])) > 0.36:
                continue
            if abs(float(z_center) - float(anchor.position[2])) < 0.10:
                continue
            if any(
                other.category == "big"
                and abs(float(other.position[2]) - float(z_center)) < 0.10
                and float(np.linalg.norm(other.position[:2] - anchor.position[:2])) < 0.15
                for other in occupied
            ):
                continue
            center = np.array(
                [anchor.position[0], anchor.position[1], z_center], dtype=float
            )
            mask = np.zeros((rig.height, rig.width), dtype=np.uint8)
            pixel = _project_polygon(center, anchor.quaternion, anchor.size, rig)
            if pixel is not None:
                x, y, width, height = cv2.boundingRect(pixel)
                cv2.circle(
                    mask,
                    (x + width // 2, y + height // 2),
                    2,
                    1,
                    -1,
                )
            det = Detection(
                "big",
                center,
                list(anchor.quaternion),
                list(anchor.size),
                mask,
                np.empty((0, 3), dtype=float),
            )
            det.group_id = None
            det.prior = True
            det.force_keep = True
            occupied.append(det)
            added.append(det)
    return added, used_rep


def detect_red_sky(
    detections,
    red_rep_ids,
    used_rep,
    down_points,
    points,
    is_blue,
    ys,
    xs,
    voxel_point_ids,
    rig,
):
    """从剩余纯红点中找回只露出红色面的天空块。"""
    big_boxes = [det for det in detections if det.category == "big"]
    available = np.asarray(
        [int(rep_id) for rep_id in red_rep_ids if int(rep_id) not in used_rep],
        dtype=np.int64,
    )
    if len(available) < SKY_MIN_REP_POINTS:
        return []
    keep = down_points[available, 2] <= 0.26
    for box in big_boxes:
        if not np.any(keep):
            break
        rotation = geometry.quat_wxyz_to_matrix(box.quaternion)
        index = np.where(keep)[0]
        local = (down_points[available[index]] - box.position) @ rotation
        half = np.asarray(box.size, dtype=float) / 2.0 + 0.02
        inside = np.all(np.abs(local) <= half, axis=1)
        keep[index[inside]] = False
    candidate_ids = available[keep]
    if len(candidate_ids) < SKY_MIN_REP_POINTS:
        return []
    labels = cluster_points(down_points[candidate_ids])
    added = []
    for label in sorted(set(int(v) for v in labels)):
        if label < 0:
            continue
        selected = candidate_ids[labels == label]
        if len(selected) < SKY_MIN_REP_POINTS:
            continue
        low, high = _percentile_pair_axis0(down_points[selected, :3], 1, 99)
        if high[2] > 0.26 or low[2] < -0.02:
            continue
        span = float(max(high[0] - low[0], high[1] - low[1]))
        if span < 0.08 or span > 0.30:
            continue
        all_ids = np.concatenate([voxel_point_ids[rep_id] for rep_id in selected])
        det = build_detection(
            points[all_ids], is_blue[all_ids], "sky", rig, ys[all_ids], xs[all_ids]
        )
        if det is None:
            continue
        if det.visible_pixels < VALIDATE_MIN_PIXELS["sky"]:
            continue
        if _mask_inside_ratio(det, rig) < VALIDATE_MIN_INSIDE["sky"]:
            continue
        det.group_id = None
        added.append(det)
    return added


def monocular_sky_candidates(detections, red, blue, rig):
    """对小面积蓝色连通域按 10cm 半块高度做单目测距, 找回无有效视差的天空块。"""
    count, labels, stats, _centroids = cv2.connectedComponentsWithStats(
        (blue > 0).astype(np.uint8), 8
    )
    explained = np.zeros((rig.height, rig.width), dtype=np.uint8)
    for det in detections:
        if det.category != "sky":
            continue
        polygon = _project_polygon(det.position, det.quaternion, det.size, rig)
        if polygon is not None:
            cv2.fillPoly(explained, [polygon], 1)
    color_mask = (red > 0) | (blue > 0)
    added = []
    for index in range(1, count):
        area = int(stats[index, 4])
        x, y, width, height = (int(v) for v in stats[index, :4])
        if area < 40 or area > 2500 or height < 8 or height > 80 or width > 60:
            continue
        component = labels == index
        if float(np.count_nonzero(component & (explained > 0))) / area > 0.65:
            continue
        depth = getattr(rig, "fy", rig.f) * 0.115 / float(height)
        if depth < 0.25 or depth > 2.0:
            continue
        u = float(_centroids[index, 0])
        v = float(_centroids[index, 1])
        x_camera = (u - rig.cx) / rig.f * depth
        y_camera = -(v - rig.cy) / getattr(rig, "fy", rig.f) * depth
        point = rig.left_position + rig.rotation @ np.array(
            [x_camera, y_camera, -depth]
        )
        right_band = color_mask[
            y : y + height, min(rig.width - 1, x + width + 1) : min(rig.width, x + width + 6)
        ]
        left_band = color_mask[
            y : y + height, max(0, x - 5) : max(1, x - 1)
        ]
        side = 1.0 if int(right_band.sum()) >= int(left_band.sum()) else -1.0
        center = np.array(
            [point[0], point[1] + side * SKY_HALF, SKY_HALF], dtype=float
        )
        if abs(center[0]) > WORLD_XY_LIMIT or abs(center[1]) > WORLD_XY_LIMIT:
            continue
        flip = bool(point[2] > SKY_HALF)
        det = Detection(
            "sky",
            center,
            make_quaternion(0.0, flip),
            [2.0 * SKY_HALF, 2.0 * SKY_HALF, 2.0 * SKY_HALF],
            component.astype(np.uint8),
            np.asarray([point]),
        )
        det.group_id = None
        det.monocular = True
        added.append(det)
    return added


def _cube_visibility(det, points, rig, margin=0.10):
    rotation = geometry.quat_wxyz_to_matrix(det.quaternion)
    step = 3 if len(points) > 8000 else 1
    sample = points[::step]
    local = (sample - det.position) @ rotation
    half = np.asarray(det.size, dtype=float) / 2.0 + margin
    area = _projected_pixel_area(det, rig)
    if area <= 1.0:
        return 0.0
    count = np.count_nonzero(np.all(np.abs(local) <= half, axis=1))
    return float(count * step * PIXEL_SAMPLES / area)


def snap_column_positions(detections):
    bigs = [det for det in detections if det.category == "big"]
    groups = []
    for det in sorted(bigs, key=lambda item: -item.visible_pixels):
        for group in groups:
            if abs(float(group[0].position[2]) - float(det.position[2])) < 0.10:
                continue
            if float(np.linalg.norm(group[0].position[:2] - det.position[:2])) < 0.20:
                group.append(det)
                break
        else:
            groups.append([det])
    for group in groups:
        if len(group) < 3:
            continue
        reference = max(group, key=lambda item: item.visible_pixels)
        for det in group:
            det.position[:2] = reference.position[:2]
            det.validate_result = None
            det.cached_polygon = None


def filter_big_near_sky(detections):
    skies = [
        det
        for det in detections
        if det.category == "sky" and det.visible_pixels >= 500
    ]
    kept = []
    for det in detections:
        if det.category == "big" and any(
            float(np.linalg.norm(det.position[:2] - sky.position[:2])) < 0.18
            for sky in skies
        ):
            continue
        kept.append(det)
    return kept


def _cached_cube_visibility(det, points, rig):
    value = getattr(det, "cube_visibility", None)
    if value is None:
        value = _cube_visibility(det, points, rig)
        det.cube_visibility = value
    return value


def filter_weak_big_detections(detections, points, rig):
    kept = []
    for det in detections:
        if (
            det.category != "big"
            or getattr(det, "force_keep", False)
            or det.visible_pixels >= 500
        ):
            kept.append(det)
            continue
        threshold = 0.015 if getattr(det, "prior", False) else 0.035
        if _cached_cube_visibility(det, points, rig) >= threshold:
            kept.append(det)
    return kept