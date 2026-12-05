"""TargetFace / TF 映射的纯函数单测。"""

import math

import numpy as np
import pytest
from robot_msgs.msg import TargetFace
from std_msgs.msg import Header

from r1_block_pick.target_face import (box_center_cam, invalid_target,
                                       mode_from_faces,
                                       target_face_from_grasp,
                                       transform_from_target,
                                       up_cam_from_world_rotation)


class _Face:
    def __init__(self, normal, rms):
        self.normal = np.asarray(normal, dtype=np.float64)
        self.residual_rms = float(rms)


class _Block:
    def __init__(self, faces):
        self.faces = list(faces)


class _Grasp:
    def __init__(self, **kwargs):
        self.label = "sky"
        self.block_index = 0
        self.top_center_cam = np.array([0.1, -0.2, 0.6])
        self.up_cam = np.array([0.0, 0.0, 1.0])
        self.edge_m = 0.2
        self.quaternion = np.array([0.0, 0.0, 0.0, 1.0])
        self.support_faces = 2
        self.reasons = ["未配置 T_base_cam，坐标仍在相机系", "双色拼块"]
        self.__dict__.update(kwargs)


def _stamp():
    header = Header()
    header.stamp.sec = 12
    header.stamp.nanosec = 345
    return header.stamp


def test_up_cam_from_identity_is_world_z():
    up = up_cam_from_world_rotation(np.eye(3))
    assert np.allclose(up, [0.0, 0.0, 1.0])


def test_up_cam_from_flipped_camera():
    flipped = np.diag([1.0, -1.0, -1.0])
    assert np.allclose(up_cam_from_world_rotation(flipped), [0.0, 0.0, -1.0])


def test_box_center_is_half_edge_below_top():
    center = box_center_cam([0.1, -0.2, 0.6], [0.0, 0.0, 1.0], 0.2)
    assert np.allclose(center, [0.1, -0.2, 0.5])


def test_mode_from_faces():
    assert mode_from_faces(1) == TargetFace.MODE_SINGLE
    assert mode_from_faces(2) == TargetFace.MODE_DUAL
    assert mode_from_faces(3) == TargetFace.MODE_TRIPLE
    assert mode_from_faces(0) == TargetFace.MODE_NONE


def test_target_face_fields_are_filtered_and_consistent():
    target = _Grasp()
    block = _Block([_Face([0.0, 0.0, 1.0], 0.003),
                    _Face([1.0, 0.0, 0.0], 0.009)])
    msg = target_face_from_grasp(target, block, _stamp(),
                                 "camera_color_optical_frame", "target_face")

    assert msg.valid
    assert msg.mode == TargetFace.MODE_DUAL
    assert msg.position_source == TargetFace.POS_BOX_TOP
    assert msg.header.frame_id == "camera_color_optical_frame"
    assert msg.child_frame_id == "target_face"
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (12, 345)
    assert np.allclose(
        [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z],
        [0.1, -0.2, 0.6])
    assert np.allclose([msg.normal.x, msg.normal.y, msg.normal.z],
                       [0.0, 0.0, 1.0])
    assert msg.incidence_deg == pytest.approx(0.0)
    assert msg.plane_rms_m == pytest.approx(0.003)
    assert msg.has_box
    assert np.allclose(
        [msg.box_center.x, msg.box_center.y, msg.box_center.z],
        [0.1, -0.2, 0.5])
    assert np.allclose([msg.box_size.x, msg.box_size.y, msg.box_size.z],
                       [0.2, 0.2, 0.2])
    assert msg.issues == ["双色拼块"]


def test_transform_matches_message():
    target = _Grasp(quaternion=np.array([0.0, 0.0, math.sin(math.pi / 4),
                                         math.cos(math.pi / 4)]))
    msg = target_face_from_grasp(
        target, _Block([_Face([0.0, 0.0, 1.0], 0.0)]), _stamp(),
        "camera_color_optical_frame", "target_face")
    tf = transform_from_target(msg)
    assert tf.header.frame_id == msg.header.frame_id
    assert tf.child_frame_id == msg.child_frame_id
    assert (tf.header.stamp.sec, tf.header.stamp.nanosec) == (
        msg.header.stamp.sec, msg.header.stamp.nanosec)
    assert tf.transform.translation.x == msg.pose.position.x
    assert tf.transform.translation.y == msg.pose.position.y
    assert tf.transform.translation.z == msg.pose.position.z
    assert tf.transform.rotation.w == msg.pose.orientation.w
    assert tf.transform.rotation.z == msg.pose.orientation.z


def test_invalid_target_carries_issues_and_no_box():
    msg = invalid_target(_stamp(), "camera_color_optical_frame",
                         "target_face", ["tf-missing", "no-target"])
    assert not msg.valid
    assert msg.mode == TargetFace.MODE_NONE
    assert msg.position_source == TargetFace.POS_BOX_TOP
    assert not msg.has_box
    assert msg.issues == ["tf-missing", "no-target"]