#!/usr/bin/env python3
"""多场景双目识别 + 6dof 5D 抓取验收。

用法（仓库根）：
    python3 src/view/scripts/check_stereo_scenes.py \
        --report src/view/out/stereo_scenes_report.json

验收口径：
  - 视觉：召回 >= 90%，位置均值 <= 20 mm，yaw 均值 <= 10°（90° 对称）。
  - 抓取：顶面 + 四个侧面，每面 3x3 接触偏移；5D tool_axis（位置 <= 5 mm、
    工具轴 <= 5°），抓取点与其它块 AABB 不碰撞，机械臂连杆与其它块
    MuJoCo 几何不碰撞；再沿工具轴抬升 5 cm 复验一次。
  - baseline 近侧全部物块必须通过；其余 case 如实报告。

依赖：numpy/scipy/mujoco（usb_view 原版环境），以及已编译的
build/arm_controller/ik_solve。只做离线几何验证，不启动 ROS、不跑吸附。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
from functools import lru_cache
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

POSITION_TOL_M = 0.005
AXIS_TOL_DEG = 5.0
LIFT_HEIGHT_M = 0.05
COLLISION_MARGIN_M = 0.005
CONTACT_FRACTIONS = (-0.5, 0.0, 0.5)
ROBOT_BODY_PREFIXES = ('base_link', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6')
ROBOT_BODIES = set(ROBOT_BODY_PREFIXES)


def _wxyz_to_matrix(wxyz):
    return Rotation.from_quat([wxyz[1], wxyz[2], wxyz[3], wxyz[0]]).as_matrix()


def _matrix_to_rotvec(matrix):
    return Rotation.from_matrix(matrix).as_rotvec().tolist()


def _yaw_from_wxyz(wxyz):
    euler = Rotation.from_quat([wxyz[1], wxyz[2], wxyz[3], wxyz[0]]).as_euler('xyz')
    return float(math.degrees(euler[2]))


def _angle_diff(a, b, period=180.0):
    return abs((a - b + period / 2.0) % period - period / 2.0)


def _block_axes(block):
    yaw = math.radians(float(block['yaw_deg']))
    axis_x = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    axis_y = np.array([-math.sin(yaw), math.cos(yaw), 0.0])
    axis_z = np.array([0.0, 0.0, 1.0])
    return axis_x, axis_y, axis_z


def _tool_quat(normal, block):
    axis_x, axis_y, axis_z = _block_axes(block)
    into = -np.asarray(normal, dtype=float)
    if abs(float(into[2])) > 0.9:
        tool_x = axis_x.copy()
    else:
        tool_x = axis_z.copy()
    tool_x = tool_x - into * float(into @ tool_x)
    tool_x /= np.linalg.norm(tool_x)
    tool_y = np.cross(into, tool_x)
    matrix = np.column_stack([tool_x, tool_y, into])
    quat = Rotation.from_matrix(matrix).as_quat()
    return [float(quat[3]), *map(float, quat[:3])]


def face_candidates(block):
    """返回顶面+四个侧面的接触点候选（不含底面）。"""
    center = np.asarray(block['position'], dtype=float)
    axis_x, axis_y, axis_z = _block_axes(block)
    half = 0.10 if block['category'] == 'sky' else 0.175
    faces = [
        ('top', center + half * axis_z, axis_z, axis_x, axis_y),
        ('+x', center + half * axis_x, axis_x, axis_y, axis_z),
        ('-x', center - half * axis_x, -axis_x, axis_y, axis_z),
        ('+y', center + half * axis_y, axis_y, axis_x, axis_z),
        ('-y', center - half * axis_y, -axis_y, axis_x, axis_z),
    ]
    candidates = []
    for face_name, face_center, normal, plane_x, plane_y in faces:
        for fx in CONTACT_FRACTIONS:
            for fy in CONTACT_FRACTIONS:
                point = (face_center + plane_x * (fx * half * 0.5)
                         + plane_y * (fy * half * 0.5))
                candidates.append({
                    'face': face_name,
                    'offset_fraction': [fx, fy],
                    'face_center': point.tolist(),
                    'normal': np.asarray(normal, dtype=float).tolist(),
                    'quaternion_wxyz': _tool_quat(normal, block),
                })
    return candidates


@lru_cache(maxsize=1)
def _ik_environment():
    result = subprocess.run(
        ['bash', '-lc', 'source %s >/dev/null 2>&1 && env -0'
         % (ROOT / 'install' / 'setup.bash')],
        capture_output=True, text=True, timeout=30)
    return {
        key: value
        for key, value in (item.split('=', 1) for item in result.stdout.split('\0') if '=' in item)
    }


def _parse_solution(stdout):
    match = re.search(r'solution\s*=\s*\[([^\]]+)\]', stdout)
    if not match:
        return None
    return [float(item) for item in match.group(1).split(',')]


def _parse_errors(stdout):
    position_error = None
    axis_error = None
    match = re.search(r'pos/axis\s*=\s*([0-9.eE+-]+)\s*m\s*/\s*([0-9.eE+-]+)\s*deg', stdout)
    if match:
        position_error = float(match.group(1))
        axis_error = float(match.group(2))
    return position_error, axis_error


def ik_5d(face_center, normal, wxyz, seeds):
    """5D tool_axis IK：位置 3 维 + 工具 z 轴 2 维，滚转自由。"""
    target_pos = np.asarray(face_center, dtype=float) + TOOL_OFFSET * np.asarray(normal, dtype=float)
    task = np.concatenate([target_pos, np.asarray(_matrix_to_rotvec(_wxyz_to_matrix(wxyz)), dtype=float)])
    values = ['%.9f' % value for value in task]
    last_stdout = ''
    for seed in seeds:
        args = [str(IK_BIN), '--once', '--axis', '--accept-axis', '%.3f' % AXIS_TOL_DEG,
                '--accept-position', '%.6f' % POSITION_TOL_M, str(URDF)] + values \
            + ['%.9f' % value for value in seed]
        result = subprocess.run(args, capture_output=True, text=True,
                                timeout=30, env=_ik_environment())
        last_stdout = result.stdout
        if result.returncode != 0 or 'converged  = yes' not in result.stdout:
            continue
        solution = _parse_solution(result.stdout)
        if solution is None:
            continue
        position_error, axis_error = _parse_errors(result.stdout)
        return {
            'reachable': True,
            'seed': [float(value) for value in seed],
            'solution': solution,
            'position_error_m': position_error,
            'axis_error_deg': axis_error,
            'target': target_pos.tolist(),
        }
    return {
        'reachable': False,
        'seed': None,
        'solution': None,
        'position_error_m': None,
        'axis_error_deg': None,
        'target': target_pos.tolist(),
    }


def _block_geom_ids(model):
    result = {}
    for geom_id in range(model.ngeom):
        body_id = int(model.geom_bodyid[geom_id])
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
        if name and (name.startswith('big_') or name.startswith('sky_')):
            result.setdefault(name, []).append(geom_id)
    return result


def _robot_geom_ids(model):
    result = []
    for geom_id in range(model.ngeom):
        body_id = int(model.geom_bodyid[geom_id])
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
        if name in ROBOT_BODIES:
            result.append(geom_id)
    return result


def _joint_qpos_addresses(model):
    addresses = []
    for index in range(1, 7):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, 'joint%d' % index)
        addresses.append(int(model.jnt_qposadr[joint_id]))
    return addresses


def _set_qpos(data, addresses, solution):
    for address, value in zip(addresses, solution):
        data.qpos[address] = float(value)
    mujoco.mj_forward(data.model, data)


def _min_robot_block_distance(model, data, target_name, block_geoms, ignored_names=()):
    robot_geoms = _robot_geom_ids(model)
    minimum = float('inf')
    for robot_geom in robot_geoms:
        for block_name, geom_ids in block_geoms.items():
            if block_name == target_name or block_name in ignored_names:
                continue
            for block_geom in geom_ids:
                distance = float(mujoco.mj_geomDistance(
                    model, data, robot_geom, block_geom, 0.10, None))
                minimum = min(minimum, distance)
    return minimum


def _min_robot_target_distance(model, data, target_name, block_geoms):
    """目标块与机械臂本体的距离；允许 link6（工具）与目标块接触。"""
    minimum = float('inf')
    for body in ('base_link', 'link1', 'link2', 'link3', 'link4', 'link5'):
        body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
        geom_ids = [geom_id for geom_id in range(model.ngeom)
                    if int(model.geom_bodyid[geom_id]) == body_id]
        for geom_id in geom_ids:
            for block_geom in block_geoms.get(target_name, []):
                distance = float(mujoco.mj_geomDistance(
                    model, data, geom_id, block_geom, 0.10, None))
                minimum = min(minimum, distance)
    return minimum


def _aabb_overlap(center_a, half_a, center_b, half_b, margin=0.0):
    return bool(np.all(np.abs(np.asarray(center_a) - np.asarray(center_b))
                       <= np.asarray(half_a) + np.asarray(half_b) + margin))


def _ignored_above(block, all_blocks):
    """按柱自顶向下抓取：下层块验收时，同柱上方块视为已移除。"""
    ignored = set()
    center = np.asarray(block['position'], dtype=float)
    for other in all_blocks:
        if other['name'] == block['name']:
            continue
        other_center = np.asarray(other['position'], dtype=float)
        if (np.linalg.norm(other_center[:2] - center[:2]) < 0.15
                and other_center[2] > center[2] + 0.01):
            ignored.add(other['name'])
    return ignored


def _lift_clearance(model, data, block, face_center, normal, wxyz, seeds,
                    qpos_addresses, block_geoms, obstacles, ignored_names):
    lift_center = np.asarray(block['position'], dtype=float) + float(LIFT_HEIGHT_M) * np.asarray(normal, dtype=float)
    half = np.asarray(block['size'], dtype=float) / 2.0
    if lift_center[2] - half[2] < -0.01:
        return False, None
    for other in obstacles:
        if other['name'] == block['name']:
            continue
        other_half = np.asarray(other['size'], dtype=float) / 2.0
        if _aabb_overlap(lift_center, half, other['position'], other_half, margin=0.005):
            return False, None
    lift_face_center = np.asarray(face_center, dtype=float) + float(LIFT_HEIGHT_M) * np.asarray(normal, dtype=float)
    lift_result = ik_5d(lift_face_center, normal, wxyz, seeds)
    if not lift_result['reachable']:
        return False, None
    _set_qpos(data, qpos_addresses, lift_result['solution'])
    clearance = _min_robot_block_distance(
        model, data, block['name'], block_geoms, ignored_names)
    if clearance < COLLISION_MARGIN_M:
        return False, lift_result
    return True, lift_result


def evaluate_block_grasp(model, data, block, all_blocks, block_geoms, qpos_addresses, seeds):
    ignored_names = _ignored_above(block, all_blocks)
    obstacles = [other for other in all_blocks if other['name'] not in ignored_names]
    candidates = face_candidates(block)
    attempts = 0
    reachable_faces = set()
    stats = {'point_blocked': 0, 'ik_fail': 0, 'ik_ok': 0,
             'target_collision': 0, 'robot_collision': 0, 'lift_fail': 0}
    for candidate in candidates:
        point = np.asarray(candidate['face_center'], dtype=float)
        if point[2] < 0.02:
            stats['point_blocked'] += 1
            continue
        if not _collision_free(point, obstacles, block['name']):
            stats['point_blocked'] += 1
            continue
        attempts += 1
        result = ik_5d(candidate['face_center'], candidate['normal'],
                       candidate['quaternion_wxyz'], seeds)
        if not result['reachable']:
            stats['ik_fail'] += 1
            continue
        stats['ik_ok'] += 1
        reachable_faces.add(candidate['face'])
        _set_qpos(data, qpos_addresses, result['solution'])
        target_clearance = _min_robot_target_distance(
            model, data, block['name'], block_geoms)
        if target_clearance < COLLISION_MARGIN_M:
            stats['target_collision'] += 1
            continue
        robot_clearance = _min_robot_block_distance(
            model, data, block['name'], block_geoms, ignored_names)
        if robot_clearance < COLLISION_MARGIN_M:
            stats['robot_collision'] += 1
            continue
        lift_free, lift_result = _lift_clearance(
            model, data, block, candidate['face_center'], candidate['normal'],
            candidate['quaternion_wxyz'], seeds, qpos_addresses, block_geoms,
            obstacles, ignored_names)
        if not lift_free:
            stats['lift_fail'] += 1
            continue
        return {
            'graspable': True,
            'attempts': attempts,
            'reachable_faces': sorted(reachable_faces),
            'ignored_above': sorted(ignored_names),
            'stats': stats,
            'best': {
                'face': candidate['face'],
                'offset_fraction': candidate['offset_fraction'],
                'face_center': candidate['face_center'],
                'normal': candidate['normal'],
                'target': result['target'],
                'position_error_m': result['position_error_m'],
                'axis_error_deg': result['axis_error_deg'],
                'seed': result['seed'],
                'solution': result['solution'],
                'robot_target_min_distance_m': target_clearance,
                'robot_block_min_distance_m': robot_clearance,
                'lift_ok': True,
                'lift_solution': lift_result['solution'] if lift_result else None,
            },
        }
    return {
        'graspable': False,
        'attempts': attempts,
        'reachable_faces': sorted(reachable_faces),
        'ignored_above': sorted(ignored_names),
        'stats': stats,
        'best': None,
    }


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
        # 大块与天空块都绕 z 轴 90° 对称：大块是立方体，天空块是上下红蓝
        # 半块拼接，四侧面的颜色分割完全相同，因此 yaw 只能定义到 90°。
        yaw_error = _angle_diff(_yaw_from_wxyz(det.quaternion),
                                float(block['yaw_deg']), period=90.0)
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
    blocks = payload['blocks']
    zone_center = payload['zone_center']
    results = {'case': payload['case'], 'scene': payload['scene'], 'grasp_mode': '5d'}

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=300)

    if render:
        rig = StereoRig(camera)
        try:
            detections, _, _ = recognize(
                model, data, rig,
                params={'zone_center': zone_center, 'sgbm': SGBM})
        finally:
            rig.close()
        results['detection'] = _detection_metrics(detections, blocks)
        results['detected'] = [
            {'category': det.category,
             'position': np.asarray(det.position, dtype=float).tolist(),
             'quaternion_wxyz': list(det.quaternion)}
            for det in detections]
    else:
        results['detection'] = None

    near_blocks = [block for block in blocks
                   if float(block['position'][0]) < float(zone_center[0])]
    evaluate_blocks = blocks if payload['case'] == 'baseline' else near_blocks
    block_geoms = _block_geom_ids(model)
    qpos_addresses = _joint_qpos_addresses(model)
    seeds = [
        [0.0] * 6,
        [0.0, 0.3, -0.3, 0.0, 0.3, 0.0],
        [-0.6, 0.5, -0.7, 0.2, 0.4, 0.0],
        [0.8, 0.2, -0.5, -0.3, 0.3, 0.0],
    ]

    grasp = []
    for block in evaluate_blocks:
        outcome = evaluate_block_grasp(
            model, data, block, blocks, block_geoms, qpos_addresses, seeds)
        item = {
            'name': block['name'],
            'category': block['category'],
            'near': block in near_blocks,
            'position': block['position'],
            **outcome,
        }
        grasp.append(item)
        print('  grasp %s (%s): %s attempts=%d faces=%s' % (
            block['name'], 'near' if item['near'] else 'far',
            'OK' if outcome['graspable'] else 'FAIL',
            outcome['attempts'], ','.join(outcome['reachable_faces']) or '-'), flush=True)
    results['grasp'] = grasp
    near_grasp = [item for item in grasp if item['near']]
    results['grasp_passed'] = all(item['graspable'] for item in near_grasp) if near_grasp else True
    results['grasp_hard'] = payload['case'] == 'baseline'

    det = results['detection']
    detection_ok = bool(
        det is None or (
            det['recall'] >= 0.90
            and det['position_mean_m'] is not None
            and det['position_mean_m'] <= 0.02
            and det['yaw_mean_deg'] is not None
            and det['yaw_mean_deg'] <= 10.0))
    hard_grasp_ok = results['grasp_passed'] if results['grasp_hard'] else True
    results['passed'] = detection_ok and hard_grasp_ok
    return results


def main(argv=None):
    parser = argparse.ArgumentParser(description='双目多场景识别与 5D 抓取验收')
    parser.add_argument('--report', default=str(ROOT / 'src' / 'view' / 'out' / 'stereo_scenes_report.json'))
    parser.add_argument('--no-render', action='store_true', help='只跑抓取，不跑识别')
    parser.add_argument('--case', default='', help='只跑指定 case')
    args = parser.parse_args(argv)

    # grasp 场景是动态抓取演示（freejoint + weld + 放置锚点），不参与静态 5D 矩阵；
    # pick_back_place_front 是专用前后布局场景，只要求前方块入镜，由独立检查脚本验收。
    paths = [path for path in sorted(TRUTH_DIR.glob('*.json'))
             if 'grasp' not in path.name and 'pick_back_place_front' not in path.name]
    if args.case:
        paths = [path for path in paths if args.case in path.name]
    reports = []
    for path in paths:
        print('checking', path.name, flush=True)
        result = check_scene(path, render=not args.no_render)
        reports.append(result)
        det = result['detection']
        near_grasp = [item for item in result['grasp'] if item['near']]
        summary = ('%s: recall=%s pos=%s yaw=%s 5D=%d/%d pass=%s' % (
            result['case'],
            '-' if det is None else '%.0f%%' % (100.0 * det['recall']),
            '-' if det is None or det['position_mean_m'] is None else '%.1fmm' % (1000 * det['position_mean_m']),
            '-' if det is None or det['yaw_mean_deg'] is None else '%.1fdeg' % det['yaw_mean_deg'],
            sum(item['graspable'] for item in near_grasp),
            len(near_grasp),
            result['passed']))
        print(summary, flush=True)

    report_path = Path(args.report)
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(reports, ensure_ascii=False, indent=2), encoding='utf-8')
    print('report:', report_path)
    return 0 if all(item['passed'] for item in reports) else 1


if __name__ == '__main__':
    sys.exit(main())
