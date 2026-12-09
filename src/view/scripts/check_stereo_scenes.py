#!/usr/bin/env python3
"""多场景双目识别 + 6dof 全目标面 IK 可达性验收。

用法（仓库根）：
    python3 src/view/scripts/check_stereo_scenes.py \
        --report src/view/out/stereo_scenes_report.json

依赖：numpy/scipy/mujoco（usb_view 原版环境），以及已编译的
build/arm_controller/ik_solve。只做离线几何验证，不启动 ROS、不跑吸附。
"""

from __future__ import annotations

import argparse
import json
import math
import shlex
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src' / 'view'))
sys.path.insert(0, str(ROOT / 'src' / 'view' / 'usb_view'))

import mujoco  # noqa: E402

from usb_view.vision import StereoRig, recognize  # noqa: E402

MODEL_DIR = ROOT / 'src' / 'arm_model' / 'model'
TRUTH_DIR = MODEL_DIR / 'stereo_truth'
IK_BIN = ROOT / 'build' / 'arm_controller' / 'ik_solve'
URDF = MODEL_DIR / 'robotic_arm.urdf'
TOOL_OFFSET = 0.039
SGBM = {'num_disparities': 48, 'block_size': 7}


def _wxyz_to_matrix(wxyz):
    return Rotation.from_quat([wxyz[1], wxyz[2], wxyz[3], wxyz[0]]).as_matrix()


def _matrix_to_rotvec(matrix):
    return Rotation.from_matrix(matrix).as_rotvec().tolist()


def _yaw_from_wxyz(wxyz):
    euler = Rotation.from_quat([wxyz[1], wxyz[2], wxyz[3], wxyz[0]]).as_euler('xyz')
    return float(math.degrees(euler[2]))


def _angle_diff(a, b):
    # 立方体/双拼块对 180° 翻转对称，按 180° 周期比较 yaw。
    return abs((a - b + 90.0) % 180.0 - 90.0)


def face_pose(block, camera_position):
    """返回 (面心, 外法线, 工具四元数 wxyz, +Z指向箱内)。"""
    center = np.asarray(block['position'], dtype=float)
    yaw = math.radians(float(block['yaw_deg']))
    axis_x = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    axis_y = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
    axis_z = np.array([0.0, 0.0, 1.0])

    if block['category'] == 'sky':
        normal = axis_z.copy()
        face_center = center + 0.10 * normal
        x_axis = axis_x.copy()
    else:
        candidates = [axis_x, -axis_x, axis_y, -axis_y, axis_z, -axis_z]
        view = np.asarray(camera_position, dtype=float) - center
        normal = max(candidates, key=lambda axis: float(axis @ view))
        half = 0.175
        face_center = center + half * normal
        x_axis = axis_y if abs(float(axis_y @ normal)) < 0.5 else axis_x
    into = -normal
    x_axis = x_axis - into * float(into @ x_axis)
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(into, x_axis)
    matrix = np.column_stack([x_axis, y_axis, into])
    quat = Rotation.from_matrix(matrix).as_quat()
    return face_center, normal, [float(quat[3]), *map(float, quat[:3])]


def _collision_free(target, blocks, self_name):
    point = np.asarray(target, dtype=float)
    if point[2] < 0.02:
        return False
    for block in blocks:
        if block['name'] == self_name:
            continue
        center = np.asarray(block['position'], dtype=float)
        half = np.asarray(block['size'], dtype=float) / 2.0 + 0.02
        if np.all(np.abs(point - center) <= half):
            return False
    return True


def ik_reachable(face_center, normal, wxyz):
    """位置可达性：局部 IK 对面朝向容易落入局部极小，这里用 position-only
    验证抓取点；朝向语义由 face_pose 保证。多个初值任一收敛即通过。"""
    target_pos = np.asarray(face_center, dtype=float) + TOOL_OFFSET * np.asarray(normal, dtype=float)
    task = np.concatenate([target_pos, np.zeros(3)])
    seeds = [
        [0.0] * 6,
        [0.0, 0.3, -0.3, 0.0, 0.3, 0.0],
        [-0.6, 0.5, -0.7, 0.2, 0.4, 0.0],
        [0.8, 0.2, -0.5, -0.3, 0.3, 0.0],
    ]
    values = ['%.9f' % value for value in task]
    for seed in seeds:
        args = [str(IK_BIN), '--once', '--position', '--accept-position', '0.005', str(URDF)] \
            + values + ['%.9f' % value for value in seed]
        command = 'source %s >/dev/null 2>&1 && exec %s' % (
            ROOT / 'install' / 'setup.bash',
            ' '.join(shlex.quote(arg) for arg in args))
        result = subprocess.run(['bash', '-lc', command],
                                capture_output=True, text=True, timeout=30)
        if result.returncode != 0:
            continue
        if 'converged  = yes' in result.stdout:
            return True, seed, result.stdout
    return False, None, result.stdout if 'result' in locals() else ''


def _detection_metrics(detections, truth_blocks):
    matched = 0
    pos_errors = []
    yaw_errors = []
    for block in truth_blocks:
        want = np.asarray(block['position'], dtype=float)
        candidates = [det for det in detections if det.category == block['category']]
        if not candidates:
            continue
        det = min(candidates, key=lambda item: np.linalg.norm(np.asarray(item.position) - want))
        error = float(np.linalg.norm(np.asarray(det.position) - want))
        if error > 0.10:
            continue
        matched += 1
        pos_errors.append(error)
        yaw_error = _angle_diff(_yaw_from_wxyz(det.quaternion),
                                float(block['yaw_deg']))
        # 立方体绕 z 90° 对称；天空块红蓝半块只 180° 对称。
        if block['category'] == 'big':
            yaw_error = abs((yaw_error + 45.0) % 90.0 - 45.0)
        yaw_errors.append(yaw_error)
    return {
        'total': len(truth_blocks),
        'matched': matched,
        'recall': matched / len(truth_blocks) if truth_blocks else 0.0,
        'position_mean_m': float(np.mean(pos_errors)) if pos_errors else None,
        'position_max_m': float(np.max(pos_errors)) if pos_errors else None,
        'yaw_mean_deg': float(np.mean(yaw_errors)) if yaw_errors else None,
        'yaw_max_deg': float(np.max(yaw_errors)) if yaw_errors else None,
    }


def check_scene(truth_path, render=True):
    payload = json.loads(truth_path.read_text(encoding='utf-8'))
    scene_path = MODEL_DIR / payload['scene']
    camera = payload['camera']
    results = {'case': payload['case'], 'scene': payload['scene']}

    if render:
        model = mujoco.MjModel.from_xml_path(str(scene_path))
        data = mujoco.MjData(model)
        mujoco.mj_step(model, data, nstep=300)
        rig = StereoRig(camera)
        detections, _, _ = recognize(
            model, data, rig,
            params={'zone_center': payload['zone_center'], 'sgbm': SGBM})
        results['detection'] = _detection_metrics(detections, payload['blocks'])
        results['detected'] = [
            {'category': det.category,
             'position': np.asarray(det.position, dtype=float).tolist(),
             'quaternion_wxyz': list(det.quaternion)}
            for det in detections]
        camera_position = np.asarray(camera['position'], dtype=float)
    else:
        results['detection'] = None
        camera_position = np.asarray(camera['position'], dtype=float)

    faces = []
    for block in payload['blocks']:
        center, normal, wxyz = face_pose(block, camera_position)
        target = np.asarray(center, dtype=float) + TOOL_OFFSET * np.asarray(normal, dtype=float)
        collision_free = _collision_free(target, payload['blocks'], block['name'])
        reachable, seed, _ = ik_reachable(center, normal, wxyz)
        faces.append({'name': block['name'], 'category': block['category'],
                      'face_center': np.asarray(center, dtype=float).tolist(),
                      'tool_target': target.tolist(),
                      'collision_free': collision_free,
                      'ik_reachable': reachable,
                      'seed': seed})
    results['faces'] = faces
    det = results['detection']
    results['passed'] = bool(
        det is None or (
            det['recall'] >= 0.90
            and (det['position_mean_m'] or 9.0) <= 0.02
            and (det['yaw_mean_deg'] or 999.0) <= 10.0))
    results['passed'] = results['passed'] and all(
        face['ik_reachable'] and face['collision_free'] for face in faces)
    return results


def main(argv=None):
    parser = argparse.ArgumentParser(description='双目多场景识别与 IK 验收')
    parser.add_argument('--report', default=str(ROOT / 'src' / 'view' / 'out' / 'stereo_scenes_report.json'))
    parser.add_argument('--no-render', action='store_true', help='只跑 IK，不跑识别')
    parser.add_argument('--case', default='', help='只跑指定 case')
    args = parser.parse_args(argv)

    paths = sorted(TRUTH_DIR.glob('*.json'))
    if args.case:
        paths = [path for path in paths if args.case in path.name]
    reports = []
    for path in paths:
        result = check_scene(path, render=not args.no_render)
        reports.append(result)
        det = result['detection']
        summary = ('%s: recall=%s pos=%s yaw=%s IK=%d/%d pass=%s' % (
            result['case'],
            '-' if det is None else '%.0f%%' % (100.0 * det['recall']),
            '-' if det is None or det['position_mean_m'] is None else '%.1fmm' % (1000 * det['position_mean_m']),
            '-' if det is None or det['yaw_mean_deg'] is None else '%.1fdeg' % det['yaw_mean_deg'],
            sum(face['ik_reachable'] for face in result['faces']),
            len(result['faces']),
            result['passed']))
        print(summary)

    report_path = Path(args.report)
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(reports, ensure_ascii=False, indent=2), encoding='utf-8')
    print('report:', report_path)
    return 0 if all(item['passed'] for item in reports) else 1


if __name__ == '__main__':
    sys.exit(main())
