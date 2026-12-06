"""在检测使用的彩色图像上标出本帧的分类和抓取点。"""

import cv2
import numpy as np

from .geometry import backproject
from .grasp import MIN_TOP_UP_DOT, cube_top_candidate
from .rules import EARTH, SKY, UNKNOWN


def label(image, value, origin, color):
    style = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(image, value, origin, style, 0.52, (15, 15, 15), 4, cv2.LINE_AA)
    cv2.putText(image, value, origin, style, 0.52, color, 1, cv2.LINE_AA)


def draw_faces(image, block, intrinsics, up_cam):
    top = cube_top_candidate(block, up_cam)
    for face in block.verified_faces:
        name, color = "FACE", (255, 195, 70)
        if up_cam is not None:
            alignment = float(face.normal @ up_cam)
            if face is top and alignment > np.sqrt(0.5):
                name = "TOP" if alignment >= MIN_TOP_UP_DOT else "TOP?"
                color = (255, 220, 35)
            elif abs(alignment) <= .35:
                name, color = "SIDE", (25, 170, 255)
        # Fit in the face plane, then project its four corners back into the image.
        corners = np.rint(np.column_stack(backproject(face.corner_3d, intrinsics))).astype(np.int32)
        cv2.polylines(image, [corners], True, color, 2, cv2.LINE_AA)
        x, y = np.rint(corners.mean(axis=0)).astype(int)
        if block.decision.label == SKY:
            # Keep the top face's centre clear for the suction point marker.
            value = name
            y += 16 if name.startswith("TOP") else 0
        else:
            value = f"{name} {100 * face.edge_est:.1f} cm"
        text_width, _ = cv2.getTextSize(value, cv2.FONT_HERSHEY_SIMPLEX, .52, 1)[0]
        origin = (int(np.clip(x - text_width // 2, 4, image.shape[1] - text_width - 4)),
                  int(np.clip(y, 40, image.shape[0] - 6)))
        label(image, value, origin, color)


def draw_preview(result, targets, status, up_cam=None, show_reasons=False):
    image = result.frame.color.copy()
    height, width = image.shape[:2]
    for block in result.blocks:
        if block.skybox is None:
            continue
        target = targets.get(block.index)
        kind = block.decision.label
        if kind == SKY and target is not None:
            name, color = f"SKY {target.support_faces} faces", (65, 235, 90)
        elif kind == SKY:
            name, color = "SKY candidate", (40, 220, 255)
        elif kind == EARTH:
            name, color = "EARTH candidate", (255, 195, 70)
            if target is not None:
                name = f"EARTH {block.index + 1} ({target.support_faces} faces)"
        elif kind == UNKNOWN:
            name, color = "Rejected", (155, 155, 155)
        else:
            continue
        corners = np.array(block.skybox.corners_xy, dtype=np.int32)
        # Validated face fits can be inspected before the grasp pose passes its checks.
        if kind in (EARTH, SKY) and block.verified_faces:
            draw_faces(image, block, result.frame.K, up_cam)
        else:
            cv2.polylines(image, [corners], True, color, 2, cv2.LINE_AA)
        if kind == SKY and target is not None:
            u, v = backproject(target.top_center_cam[None, :], result.frame.K)
            if 0 <= u[0] < width and 0 <= v[0] < height:
                center = (int(u[0]), int(v[0]))
                cv2.circle(image, center, 7, (20, 20, 20), 3, cv2.LINE_AA)
                cv2.drawMarker(image, center, color, cv2.MARKER_CROSS, 15, 2, cv2.LINE_AA)
        x, y = corners[np.argmin(corners[:, 1])]
        origin = (max(4, min(int(x), width - 180)), max(40, int(y) - 6))
        value = name if kind == EARTH else f"{name}  {block.edge_est * 100:.1f} cm"
        label(image, value, origin, color)
        if show_reasons and target is None:
            if kind != UNKNOWN:
                reason = "Pose geometry failed"
                if kind == SKY and up_cam is None:
                    reason = "Waiting for camera-to-base TF"
                elif kind == SKY:
                    top = cube_top_candidate(block, up_cam)
                    if top is not None:
                        alignment = float(top.normal @ up_cam)
                        if alignment < MIN_TOP_UP_DOT:
                            angle = np.degrees(np.arccos(np.clip(alignment, -1.0, 1.0)))
                            reason = f"Normal to up: {angle:.0f} deg (>25)"
            elif block.boundary.truncated:
                reason = "Image edge"
            elif block.boundary.occluded:
                reason = "Depth discontinuity"
            elif len(block.faces) < 2:
                reason = f"Only {len(block.faces)} fitted faces"
            elif not block.boundary.face_complete:
                reason = "Face incomplete"
            else:
                reason = "Size or face geometry"
            label(image, reason, (origin[0], origin[1] + 17), color)
    label(image, status, (10, 21), (250, 250, 250))
    return image
