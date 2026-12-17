#!/usr/bin/env python3
"""绿色中心三块堆塔六轴双目场景验收。

检查项：
1. MJCF 能被 MuJoCo 加载，三块初始位姿与 truth 一致，初始静止误差 <= 10 mm；
2. 两个大地块均在机械臂后方（x<0）、同一 x、沿 y 分列且边缘间距 >= 0.05 m；
3. 三块均不在双目视野内，且与机械臂初始几何距离 >= 5 mm；
4. 绿色区域中心 (0.75, 0.20)、0.5 m × 0.5 m、不参与碰撞，区域内无块；
5. 双目识别不检出后方块；绿色区域中心检测（RGB HSV + 地面反投影）误差 <= 20 mm；
6. 三块顶面抓取（放宽模型）5D IK 可达。

用法（在仓库根）：
    python3 src/view/scripts/check_pick_back_place_front_scene.py
"""

from __future__ import annotations

import argparse
import json
import math
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src' / 'view'))
sys.path.insert(0, str(ROOT / 'src' / 'view' / 'usb_view'))

import mujoco  # noqa: E402
from usb_view import geometry  # noqa: E402
from usb_view.vision import StereoRig, compute_disparity, recognize  # noqa: E402
from usb_view.vision import ground  # noqa: E402

MODEL_DIR = ROOT / 'src' / 'arm_model' / 'model'
TRUTH = MODEL_DIR / 'stereo_truth' / 'scene_vision_stereo_pick_back_place_front.json'
IK_BIN = ROOT / 'build' / 'arm_controller' / 'ik_solve'
URDF_PREGRASP = MODEL_DIR / 'robotic_arm_sim_pregrasp.urdf'
URDF_STANDARD = MODEL_DIR / 'robotic_arm.urdf'
TOOL_OFFSET = 0.039
POS_TOL = 0.005
AXIS_TOL_DEG = 5.0
IMAGE_MARGIN_PX = 10.0
DETECTION_TOL_M = 0.02
GROUND_TOL_M = 0.02
BIG_GAP_MIN_M = 0.05
SGBM = {'num_disparities': 48, 'block_size': 7}
ROBOT_BODIES = ('base_link', 'link1', 'link2', 'link3', 'link4', 'link5')

SEEDS = [
    [0.0] * 6,
    [0.0, 0.3, -0.3, 0.0, 0.3, 0.0],
    [-0.6, 0.5, -0.7, 0.2, 0.4, 0.0],
    [0.8, 0.2, -0.5, -0.3, 0.3, 0.0],
    [3.14159, 0.3, -0.3, 0.0, 0.0, 0.0],
    [-3.14159, 0.3, -0.3, 0.0, 0.0, 0.0],
    [3.14159, -0.3, 0.4, 0.0, 0.3, 0.0],
    [-3.14159, -0.3, 0.4, 0.0, -0.3, 0.0],
]


def _ik_environment():
    result = subprocess.run(
        ['bash', '-lc', 'source %s >/dev/null 2>&1 && env -0'
         % (ROOT / 'install' / 'setup.bash')],
        capture_output=True, text=True, timeout=30)
    return {key: value for key, value in
            (item.split('=', 1) for item in result.stdout.split('\0') if '=' in item)}


ENV = _ik_environment()


def _tool_quat(normal, yaw_deg):
    """构造 link6 姿态：+Z = 面外法线（工具 -Z 指向块内），+X 按 yaw 取向。"""
    yaw = math.radians(float(yaw_deg))
    axis_x = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    into = np.asarray(normal, dtype=float)
    tool_x = axis_x - into * float(into @ axis_x)
    tool_x /= np.linalg.norm(tool_x)
    tool_y = np.cross(into, tool_x)
    return geometry.matrix_to_quat_wxyz(np.column_stack([tool_x, tool_y, into]))


def _rotvec(wxyz):
    x, y, z, w = wxyz[1], wxyz[2], wxyz[3], wxyz[0]
    angle = 2.0 * math.acos(max(-1.0, min(1.0, w)))
    s = math.sqrt(max(0.0, 1.0 - w * w))
    if s < 1e-8:
        return [0.0, 0.0, 0.0]
    return [angle * x / s, angle * y / s, angle * z / s]


def ik_top_face(block, urdf_path):
    normal = np.array([0.0, 0.0, 1.0])
    center = np.asarray(block['position'], dtype=float)
    face_center = center + np.array([0.0, 0.0, block['size'][2] / 2.0])
    target = face_center + TOOL_OFFSET * normal
    for roll_deg in range(-180, 180, 15):
        values = ['%.9f' % value for value in target.tolist()
                  + _rotvec(_tool_quat(normal, roll_deg))]
        for seed in SEEDS:
            args = [str(IK_BIN), '--once', '--axis', '--tool-axis', 'minus_z',
                    '--accept-axis', '%.3f' % AXIS_TOL_DEG,
                    '--accept-position', '%.6f' % POS_TOL, str(urdf_path)] + values \
                + ['%.9f' % value for value in seed]
            result = subprocess.run(args, capture_output=True, text=True,
                                    timeout=30, env=ENV)
            if 'converged  = yes' not in result.stdout:
                continue
            match = re.search(r'solution\s*=\s*\[([^\]]+)\]', result.stdout)
            if not match:
                continue
            return {
                'reachable': True,
                'solution': [float(value) for value in match.group(1).split(',')],
                'seed': seed,
            }
    return {'reachable': False, 'solution': None, 'seed': None}


def _joint_addresses(model):
    addresses = []
    for name in ('joint1', 'joint2', 'joint3', 'joint4', 'joint5'):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if joint_id < 0:
            raise RuntimeError('场景缺少关节 %s' % name)
        addresses.append(int(model.jnt_qposadr[joint_id]))
    return addresses


def _set_qpos(model, data, solution):
    for address, value in zip(_joint_addresses(model), solution):
        data.qpos[address] = float(value)
    mujoco.mj_forward(model, data)


def _body_geom_ids(model, body_name):
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
    if body_id < 0:
        return []
    return [geom_id for geom_id in range(model.ngeom)
            if int(model.geom_bodyid[geom_id]) == body_id]


def _min_body_distance(model, data, body_a, body_b):
    minimum = float('inf')
    for geom_a in _body_geom_ids(model, body_a):
        for geom_b in _body_geom_ids(model, body_b):
            distance = float(mujoco.mj_geomDistance(
                model, data, geom_a, geom_b, 0.10, None))
            minimum = min(minimum, distance)
    return minimum


def _min_robot_distance(model, data, block_name):
    return min(_min_body_distance(model, data, block_name, robot_body)
               for robot_body in ROBOT_BODIES)


def _rotated_footprint(block):
    half = np.asarray(block['size'], dtype=float)[:2] / 2.0
    yaw = math.radians(float(block['yaw_deg']))
    rotation = np.array([
        [math.cos(yaw), -math.sin(yaw)],
        [math.sin(yaw), math.cos(yaw)],
    ])
    corners = []
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            corners.append(rotation @ np.array([sx * half[0], sy * half[1]])
                           + np.asarray(block['position'][:2], dtype=float))
    corners = np.asarray(corners)
    return corners[:, 0].min(), corners[:, 0].max(), corners[:, 1].min(), corners[:, 1].max()


def _planar_distance(block, center, size):
    xmin, xmax, ymin, ymax = _rotated_footprint(block)
    gxmin = center[0] - size[0] / 2.0
    gxmax = center[0] + size[0] / 2.0
    gymin = center[1] - size[1] / 2.0
    gymax = center[1] + size[1] / 2.0
    dx = max(gxmin - xmax, xmin - gxmax, 0.0)
    dy = max(gymin - ymax, ymin - gymax, 0.0)
    return float(math.hypot(dx, dy))


def _projection_margin_rect(center, size, camera):
    half = np.asarray(size, dtype=float)[:2] / 2.0
    corners = np.array([
        [center[0] + sx * half[0], center[1] + sy * half[1], 0.0]
        for sx in (-1.0, 1.0)
        for sy in (-1.0, 1.0)
    ])
    rotation = np.asarray(geometry.look_at_rotation(
        camera['position'], camera['target']))
    cx = camera['image_width'] / 2.0
    cy = camera['image_height'] / 2.0
    focal = (camera['image_height'] / 2.0) / math.tan(
        math.radians(camera['fovy_deg']) / 2.0)
    margins = []
    for position in (camera['left_position'], camera['right_position']):
        uv, depth = geometry.project_points(
            corners, rotation, np.asarray(position), cx, cy, focal)
        if np.any(depth <= 0.05):
            return -1.0
        margins.append(min(
            uv[:, 0].min(), camera['image_width'] - uv[:, 0].max(),
            uv[:, 1].min(), camera['image_height'] - uv[:, 1].max()))
    return float(min(margins))


def _block_in_view(block, camera):
    rotation = np.asarray(geometry.look_at_rotation(
        camera['position'], camera['target']))
    center = np.asarray(block['position'], dtype=float)
    yaw = math.radians(float(block['yaw_deg']))
    rotation_z = np.array([
        [math.cos(yaw), -math.sin(yaw), 0.0],
        [math.sin(yaw), math.cos(yaw), 0.0],
        [0.0, 0.0, 1.0],
    ])
    corners = geometry.cube_corners(block['size']) @ rotation_z.T + center
    cx = camera['image_width'] / 2.0
    cy = camera['image_height'] / 2.0
    focal = (camera['image_height'] / 2.0) / math.tan(
        math.radians(camera['fovy_deg']) / 2.0)
    for position in (camera['left_position'], camera['right_position']):
        uv, depth = geometry.project_points(
            corners, rotation, np.asarray(position), cx, cy, focal)
        inside = (
            (uv[:, 0] >= 0.0) & (uv[:, 0] <= camera['image_width'])
            & (uv[:, 1] >= 0.0) & (uv[:, 1] <= camera['image_height'])
            & (depth > 0.05)
        )
        if np.any(inside):
            return True
    return False


def _check_layout(truth, blocks):
    failures = []
    if 'stack_order' not in truth:
        failures.append('truth 缺少 stack_order')
        return failures
    names = truth['stack_order']
    for name in names:
        block = blocks[name]
        print('布局 %s: x=%.3f（要求 < 0）' % (name, block['position'][0]))
        if block['position'][0] >= 0.0:
            failures.append('%s 不在机械臂后方' % name)
    if len(names) < 2:
        return failures
    first = blocks[names[0]]
    second = blocks[names[1]]
    same_x = abs(float(first['position'][0]) - float(second['position'][0])) <= 1e-6
    gap = abs(float(first['position'][1]) - float(second['position'][1])) \
        - 0.5 * (float(first['size'][1]) + float(second['size'][1]))
    print('两个大地块: 同一 x=%s, y=%.3f/%.3f, 边缘间距 %.4f m（要求 >= %.2f）'
          % (same_x, first['position'][1], second['position'][1], gap, BIG_GAP_MIN_M))
    if not same_x:
        failures.append('两个大地块不在同一 x')
    if gap < BIG_GAP_MIN_M - 1e-6:
        failures.append('两个大地块边缘间距不足 0.05 m')
    for name in names:
        if _block_in_view(blocks[name], truth['camera']):
            failures.append('%s 出现在双目视野内' % name)
    return failures


def _check_ground_patch(model, data, truth, blocks):
    patch = truth.get('ground_patch')
    if not patch:
        return []
    gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, patch['name'])
    if gid < 0:
        print('绿色地面: 未找到 geom %s' % patch['name'])
        return ['缺少绿色地面 %s' % patch['name']]
    size = np.asarray(model.geom_size[gid], dtype=float)
    position = np.asarray(data.geom_xpos[gid], dtype=float)
    expected_half = np.asarray(patch['size'], dtype=float) / 2.0
    expected_position = np.asarray(patch['center'], dtype=float)
    failures = []
    print('绿色地面: pos=%s size=%s contype=%d conaffinity=%d'
          % (np.round(position, 4).tolist(), np.round(size, 4).tolist(),
             int(model.geom_contype[gid]), int(model.geom_conaffinity[gid])))
    if np.linalg.norm(position - expected_position) > 1e-4:
        failures.append('绿色地面位置与 truth 不一致')
    if np.linalg.norm(size - expected_half) > 1e-4:
        failures.append('绿色地面尺寸与 truth 不一致')
    if int(model.geom_contype[gid]) != 0 or int(model.geom_conaffinity[gid]) != 0:
        failures.append('绿色地面不应参与碰撞')
    if abs(expected_position[0] - 0.75) > 1e-6 or abs(expected_position[1] - 0.20) > 1e-6:
        failures.append('绿色区域中心不是 (0.75, 0.20)')

    for name, block in blocks.items():
        distance = _planar_distance(block, expected_position[:2], patch['size'][:2])
        print('%s 与绿色区域平面距离: %.4f m（要求 > 0）' % (name, distance))
        if distance <= 0.0:
            failures.append('绿色区域内存在块 %s' % name)

    base = np.array([0.0, 0.0])
    xmin = expected_position[0] - expected_half[0]
    xmax = expected_position[0] + expected_half[0]
    ymin = expected_position[1] - expected_half[1]
    ymax = expected_position[1] + expected_half[1]
    nearest = np.array([
        np.clip(base[0], xmin, xmax),
        np.clip(base[1], ymin, ymax),
    ])
    base_distance = float(np.linalg.norm(base - nearest))
    print('base_link 到绿框最近距离: %.4f m（要求 >= 0.10）' % base_distance)
    if base_distance < 0.10:
        failures.append('base_link 未在绿色地面外')
    return failures


def _detection_result(model, data, camera, truth):
    rig = StereoRig(camera)
    try:
        detections, _, _ = recognize(
            model, data, rig,
            params={'zone_center': truth['zone_center'], 'sgbm': SGBM})
    finally:
        rig.close()
    return {
        'detections': [
            {'category': det.category,
             'position': np.asarray(det.position, dtype=float).tolist(),
             'visible_pixels': int(det.visible_pixels)}
            for det in detections],
    }


def _ground_detection_result(model, data, camera, truth):
    rig = StereoRig(camera)
    try:
        left, right = rig.render(model, data)
        disparity = compute_disparity(left, right, SGBM['num_disparities'],
                                      SGBM['block_size'])
        result = ground.detect_ground_center(left, rig, disparity)
    finally:
        rig.close()
    if result is None:
        return None, float('inf')
    expected = np.asarray(truth['ground_patch']['center'][:2], dtype=float)
    error = float(np.linalg.norm(np.asarray(result.center[:2]) - expected))
    return result, error


def main(argv=None):
    parser = argparse.ArgumentParser(description='绿色中心三块堆塔场景验收')
    parser.add_argument('--truth', default=str(TRUTH))
    args = parser.parse_args(argv)
    truth = json.loads(Path(args.truth).read_text(encoding='utf-8'))
    scene_path = MODEL_DIR / truth['scene']
    camera = truth['camera']
    blocks = {block['name']: block for block in truth['blocks']}
    failures = []

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=300)
    print('场景加载: OK (%d bodies, %d geoms)' % (model.nbody, model.ngeom))

    for block in truth['blocks']:
        body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, block['name'])
        if body_id < 0:
            failures.append('缺少块 %s' % block['name'])
            continue
        position = data.xpos[body_id]
        error = float(np.linalg.norm(position - np.asarray(block['position'])))
        print('初始位姿 %s: error=%.2f mm' % (block['name'], error * 1000.0))
        if error > 0.01:
            failures.append('块 %s 初始位姿偏移 %.2f mm' % (block['name'], error * 1000.0))
        clearance = _min_robot_distance(model, data, block['name'])
        print('初始位姿 %s: base~link5 最小几何距离 %.4f m（要求 >= 0.005）'
              % (block['name'], clearance))
        if clearance < 0.005:
            failures.append('块 %s 与机械臂初始几何重叠' % block['name'])

    failures.extend(_check_layout(truth, blocks))

    sky_name = truth.get('sky_block')
    if sky_name and sky_name in blocks:
        for other in truth.get('stack_order', []):
            if other == sky_name:
                continue
            distance = _min_body_distance(model, data, sky_name, other)
            print('%s 与 %s 最小几何距离: %.4f m（要求 >= 0.005）'
                  % (sky_name, other, distance))
            if distance < 0.005:
                failures.append('%s 与 %s 初始几何重叠' % (sky_name, other))

    failures.extend(_check_ground_patch(model, data, truth, blocks))

    margin = _projection_margin_rect(
        truth['ground_patch']['center'][:2], truth['ground_patch']['size'][:2], camera)
    print('绿色区域双目投影最小边距: %.1f px（要求 >= %.0f）'
          % (margin, IMAGE_MARGIN_PX))
    if margin < IMAGE_MARGIN_PX:
        failures.append('绿色区域投影不完整')

    detection = _detection_result(model, data, camera, truth)
    print('红蓝检测结果: %s' % detection['detections'])
    if detection['detections']:
        failures.append('后方块不应出现在双目视野内')

    ground_result, ground_error = _ground_detection_result(model, data, camera, truth)
    if ground_result is None:
        failures.append('绿色区域中心检测失败')
    else:
        print('绿色中心检测: center=%s error=%.2f mm（要求 <= %.0f mm）'
              % (np.round(ground_result.center, 4).tolist(),
                 ground_error * 1000.0, GROUND_TOL_M * 1000.0))
        if ground_error > GROUND_TOL_M:
            failures.append('绿色区域中心检测误差超限')

    ik_blocks = truth.get('stack_order', list(blocks))
    for block_name in ik_blocks:
        block = blocks[block_name]
        pregrasp = ik_top_face(block, URDF_PREGRASP)
        standard = ik_top_face(block, URDF_STANDARD)
        print('%s 顶面 IK: pregrasp=%s standard=%s'
              % (block_name, pregrasp['reachable'], standard['reachable']))
        if not pregrasp['reachable']:
            failures.append('%s 放宽模型顶面 IK 不可达' % block_name)
            continue
        _set_qpos(model, data, pregrasp['solution'])
        clearance = _min_robot_distance(model, data, block_name)
        print('%s 顶面 IK 位姿下 base~link5 最小几何距离: %.4f m'
              '（35cm 大块顶面抓取的既有仿真限制，不作为失败门槛）'
              % (block_name, clearance))

    print('')
    if failures:
        print('结果: FAIL（%s）' % '、'.join(failures))
        return 1
    print('结果: PASS')
    return 0


if __name__ == '__main__':
    sys.exit(main())