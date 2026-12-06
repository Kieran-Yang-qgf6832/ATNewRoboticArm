"""抓取目标 -> robot_msgs/TargetFace 与 TF 的映射。

位姿一律在相机光学系表达（X 右、Y 下、Z 前）。面心与工具姿态的约定与
view/red_quad_detector 一致：pose.position 是顶面中心，pose.orientation 的
+Z 指向箱内（即 -normal），normal 是朝相机的顶面外法线。
"""
from __future__ import annotations

import math

import numpy as np
from geometry_msgs.msg import Point, Quaternion, TransformStamped, Vector3
from robot_msgs.msg import TargetFace
from std_msgs.msg import Header

MODE_BY_FACES = {
    1: TargetFace.MODE_SINGLE,
    2: TargetFace.MODE_DUAL,
    3: TargetFace.MODE_TRIPLE,
}


def rotation_matrix(quaternion) -> np.ndarray:
    """ROS 四元数（x, y, z, w）转 3x3 旋转矩阵。"""
    x, y, z, w = (float(quaternion.x), float(quaternion.y),
                  float(quaternion.z), float(quaternion.w))
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        return np.eye(3)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def up_cam_from_world_rotation(rotation: np.ndarray) -> np.ndarray:
    """世界 +Z 在相机系的单位向量；rotation 是 world -> camera 的旋转。"""
    up = np.asarray(rotation, dtype=np.float64).T @ np.array([0.0, 0.0, 1.0])
    return up / max(float(np.linalg.norm(up)), 1e-12)


def box_center_cam(top_center, up_cam, edge: float) -> np.ndarray:
    """由顶面中心沿重力反方向下移半个边长得到箱心。"""
    return (np.asarray(top_center, dtype=np.float64)
            - 0.5 * float(edge) * np.asarray(up_cam, dtype=np.float64))


def mode_from_faces(count: int) -> int:
    return MODE_BY_FACES.get(int(count), TargetFace.MODE_NONE)


def _header(stamp, parent_frame: str, child_frame_id: str) -> Header:
    header = Header()
    header.stamp = stamp
    header.frame_id = parent_frame
    return header


def invalid_target(stamp, parent_frame: str, child_frame_id: str,
                   issues) -> TargetFace:
    msg = TargetFace()
    msg.header = _header(stamp, parent_frame, child_frame_id)
    msg.child_frame_id = child_frame_id
    msg.valid = False
    msg.mode = TargetFace.MODE_NONE
    msg.position_source = TargetFace.POS_BOX_TOP
    msg.hysteresis_count = 0
    msg.issues = list(issues)
    return msg


def _plane_rms(block, up_cam: np.ndarray) -> float:
    if block is None:
        return 0.0
    faces = list(getattr(block, "faces", ()))
    if not faces:
        return 0.0
    top = max(faces, key=lambda face: float(face.normal @ up_cam))
    return float(getattr(top, "residual_rms", 0.0))


def target_face_from_grasp(target, block, stamp, parent_frame: str,
                           child_frame_id: str) -> TargetFace:
    """把 r1 的 GraspTarget（相机系）映射成 TargetFace。"""
    top_center = np.asarray(target.top_center_cam, dtype=np.float64)
    up_cam = np.asarray(target.up_cam, dtype=np.float64)
    up_cam = up_cam / max(float(np.linalg.norm(up_cam)), 1e-12)
    edge = float(target.edge_m)
    center = box_center_cam(top_center, up_cam, edge)
    qx, qy, qz, qw = (float(value) for value in target.quaternion)

    msg = TargetFace()
    msg.header = _header(stamp, parent_frame, child_frame_id)
    msg.child_frame_id = child_frame_id
    msg.valid = True
    msg.mode = mode_from_faces(target.support_faces)
    msg.pose.position = Point(x=float(top_center[0]), y=float(top_center[1]),
                              z=float(top_center[2]))
    msg.pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)
    msg.normal = Vector3(x=float(up_cam[0]), y=float(up_cam[1]),
                         z=float(up_cam[2]))
    msg.size = Vector3(x=edge, y=edge, z=0.0)
    msg.reprojection_error_px = 0.0
    msg.plane_rms_m = _plane_rms(block, up_cam)
    msg.incidence_deg = float(np.degrees(
        np.arccos(np.clip(float(up_cam[2]), -1.0, 1.0))))
    msg.position_source = TargetFace.POS_BOX_TOP
    msg.hysteresis_count = 0
    msg.issues = [reason for reason in target.reasons
                  if "未配置 T_base_cam" not in reason]
    msg.has_box = True
    msg.box_center = Point(x=float(center[0]), y=float(center[1]),
                           z=float(center[2]))
    msg.box_size = Vector3(x=edge, y=edge, z=edge)
    return msg


def transform_from_target(msg: TargetFace) -> TransformStamped:
    """与消息同 stamp 的动态 TF：父帧是相机光学帧，子帧是目标帧。"""
    transform = TransformStamped()
    transform.header = _header(msg.header.stamp, msg.header.frame_id,
                               msg.child_frame_id)
    transform.child_frame_id = msg.child_frame_id
    transform.transform.translation.x = float(msg.pose.position.x)
    transform.transform.translation.y = float(msg.pose.position.y)
    transform.transform.translation.z = float(msg.pose.position.z)
    transform.transform.rotation.x = float(msg.pose.orientation.x)
    transform.transform.rotation.y = float(msg.pose.orientation.y)
    transform.transform.rotation.z = float(msg.pose.orientation.z)
    transform.transform.rotation.w = float(msg.pose.orientation.w)
    return transform