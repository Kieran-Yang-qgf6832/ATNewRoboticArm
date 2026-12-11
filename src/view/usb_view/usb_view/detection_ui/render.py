"""检测结果的可视化: 白底立方体框与相机视图叠加。"""

import cv2
import numpy as np

from usb_view import geometry

CUBE_FACES = (
    (0, 1, 3, 2),
    (4, 6, 7, 5),
    (0, 4, 5, 1),
    (2, 3, 7, 6),
    (0, 2, 6, 4),
    (1, 5, 7, 3),
)
CUBE_ALPHA = 0.15
BIG_BOX_COLOR = (0, 0, 255)
SKY_BOX_COLOR = (255, 0, 0)
BACKGROUND_COLOR = (255, 255, 255)


def project_box(det, rig, camera_position):
    """把检测到的 3D 立方体投影到指定相机, 返回像素 bbox。"""
    size = [float(det.size[0])] * 3
    uv, depth = geometry.project_cube_points(
        det.position, det.quaternion, size, rig, camera_position
    )
    valid = depth > 0.01
    if not np.any(valid):
        return None
    u, v = uv[:, 0], uv[:, 1]
    x0, x1 = int(np.min(u[valid])), int(np.max(u[valid]))
    y0, y1 = int(np.min(v[valid])), int(np.max(v[valid]))
    return x0, y0, x1 - x0, y1 - y0


def project_point(point, rig, camera_position):
    """把 3D 点投影到指定相机图像坐标。"""
    uv, depth = geometry.project_points(
        [point],
        rig.rotation,
        camera_position,
        rig.cx,
        rig.cy,
        rig.f,
        getattr(rig, "fy", rig.f),
    )
    if depth[0] <= 0.01:
        return None
    return int(round(uv[0, 0])), int(round(uv[0, 1]))


def project_cube(det, rig, camera_position):
    """把检测立方体的 8 个角点投影到指定相机, 返回像素坐标与深度。"""
    uv, depth = geometry.project_cube_points(
        det.position, det.quaternion, det.size, rig, camera_position
    )
    if np.any(depth <= 0.01):
        return None
    return uv, depth


def fill_polygon_alpha(canvas, polygon, color, alpha):
    """在画布上以指定透明度填充多边形。"""
    height, width = canvas.shape[:2]
    x, y, w, h = cv2.boundingRect(polygon)
    x0, y0 = max(x, 0), max(y, 0)
    x1, y1 = min(x + w, width), min(y + h, height)
    if x1 <= x0 or y1 <= y0:
        return
    region = canvas[y0:y1, x0:x1]
    mask = np.zeros((y1 - y0, x1 - x0), dtype=np.uint8)
    shifted = polygon - np.array([[x0, y0]], dtype=np.int32)
    cv2.fillPoly(mask, [shifted], 255)
    color_layer = np.empty_like(region)
    color_layer[:] = color
    blended = cv2.addWeighted(region, 1.0 - alpha, color_layer, alpha, 0)
    cv2.copyTo(blended, mask, region)


def detection_label(det):
    """标签文本：优先用统一编号（big_0/sky_1），缺省回退到类别名。"""
    name = getattr(det, "label", "") or det.category
    return (
        f"{name} ({det.position[0]:.2f},"
        f"{det.position[1]:.2f},{det.position[2]:.2f})"
    )


def render_cube_view(detections, rig, camera_position):
    """白色背景上以半透明立方体框绘制检测结果。"""
    canvas = np.full((rig.height, rig.width, 3), BACKGROUND_COLOR, dtype=np.uint8)
    faces = []
    labels = []
    for det in detections:
        projected = project_cube(det, rig, camera_position)
        if projected is None:
            continue
        points, depth = projected
        color = BIG_BOX_COLOR if det.category == "big" else SKY_BOX_COLOR
        labels.append((points, det))
        for face in CUBE_FACES:
            polygon = np.round(points[list(face)]).astype(np.int32)
            faces.append((float(np.mean(depth[list(face)])), polygon, color))
    faces.sort(key=lambda item: item[0], reverse=True)
    for _, polygon, color in faces:
        fill_polygon_alpha(canvas, polygon, color, CUBE_ALPHA)
        cv2.polylines(canvas, [polygon], True, color, 1, cv2.LINE_AA)
    for points, det in labels:
        x = max(0, int(np.min(points[:, 0])))
        y = max(14, int(np.min(points[:, 1])) - 6)
        cv2.putText(
            canvas, detection_label(det), (x, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1,
            cv2.LINE_AA,
        )
    return canvas


def draw_pose_axes(canvas, det, rig, camera_position):
    """在块心处绘制检测位姿坐标系: X 红 / Y 绿 / Z 蓝。"""
    rotation = geometry.quat_wxyz_to_matrix(det.quaternion)
    half = det.size[0] / 2.0
    origin_px = project_point(det.position, rig, camera_position)
    if origin_px is None:
        return
    colors = ((255, 0, 0), (0, 255, 0), (0, 0, 255))
    for axis_index, label in enumerate(("X", "Y", "Z")):
        endpoint = np.asarray(det.position, dtype=float) + rotation[:, axis_index] * half
        endpoint_px = project_point(endpoint, rig, camera_position)
        if endpoint_px is None:
            continue
        cv2.line(canvas, origin_px, endpoint_px, colors[axis_index], 2)
        cv2.putText(
            canvas,
            label,
            (endpoint_px[0] + 2, endpoint_px[1] - 2),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.4,
            colors[axis_index],
            1,
        )


def draw_detection(canvas, det, box):
    x, y, w, h = box
    color = (0, 255, 0) if det.category == "big" else (255, 255, 0)
    cv2.rectangle(canvas, (x, y), (x + w, y + h), color, 2)
    cv2.putText(
        canvas, detection_label(det), (x, max(14, y - 6)),
        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1,
    )


def render_view(image, detections, rig, camera_position, use_mask):
    canvas = image.copy()
    for det in detections:
        if use_mask:
            box = getattr(det, "bbox", None)
            if box is None:
                box = cv2.boundingRect(det.mask)
        else:
            box = project_box(det, rig, camera_position)
        if box is not None:
            draw_detection(canvas, det, box)
        draw_pose_axes(canvas, det, rig, camera_position)
    return cv2.cvtColor(canvas, cv2.COLOR_RGB2BGR)