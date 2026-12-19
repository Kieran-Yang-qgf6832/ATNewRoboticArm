#!/usr/bin/env python3
"""生成“绿色中心三块堆塔”六轴双目场景 MJCF 与真值 JSON。

场景语义：
- 机械臂 base_link 固定在原点，面向 +x；
- place_big（第一层）与 pick_big（第二层）在机械臂后方（-x）沿 y 轴并排，
  同一 x、y 分列且边缘间距 >= 0.05 m，不堆叠；
- sky（第三层）在机械臂后方地面，初始位置自动选点：
  顶面 IK 可达、与两个大地块/机械臂无几何干涉、初始静止稳定、不在双目视野内；
- 绿色区域中心 (0.75, 0.20)、0.5 m × 0.5 m、z=0 平面，初始为空，是视觉引导
  堆塔的目标中心；
- 三块均为可搬块（freejoint），配 suction/hold weld 与专属控制器 overlay。

用法（在仓库根）：
    python3 src/view/scripts/generate_pick_back_place_front_scene.py
    python3 src/view/scripts/generate_pick_back_place_front_scene.py --out-dir src/arm_model/model
"""

from __future__ import annotations

import argparse
import json
import math
import re
import shutil
import subprocess
import sys
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src' / 'view' / 'usb_view'))
sys.path.insert(0, str(ROOT / 'src' / 'view' / 'scripts'))

import generate_stereo_scenes as gen  # noqa: E402
from usb_view import geometry  # noqa: E402


SCENE_NAME = 'scene_vision_stereo_pick_back_place_front.xml'
CASE_NAME = 'pick_back_place_front'
TRUTH_NAME = 'scene_vision_stereo_pick_back_place_front.json'

ZONE = [0.75, 0.20]
CAMERA_POS = [-0.06, 0.30, 0.15]
CAMERA_TARGET = [0.75, 0.20, 0.41]
CAMERA_BASELINE = 0.06
CAMERA_FOVY = 90.0
CAMERA_WIDTH = 800
CAMERA_HEIGHT = 462

# 两个大地块均在机械臂后方沿 y 轴并排：同一 x=-0.65，y=+0.30 / -0.12，
# 中心距 0.42 m，35 cm 块边缘间隙 0.07 m。
PICK_POS = [-0.65, 0.30, 0.175]
PLACE_POS = [-0.65, -0.16, 0.175]
BLOCK_SIZE = [0.35, 0.35, 0.35]
PICK_YAW_DEG = -28.26
PLACE_YAW_DEG = 14.0
YAW_SEED = 20261216

SKY_NAME = 'sky'
SKY_SIZE = [0.2, 0.2, 0.2]
SKY_YAW_DEG = 28.0
SKY_CLEARANCE_M = 0.005
# 天空块初始点搜索顺序：机械臂后方（-x）空位，避开两个大地块与机械臂；
# 同时要求顶面抓取位与上方 0.10 m 抬升位都 IK 可达。
SKY_CANDIDATES = sorted(
    ((x, y)
     for y in (-0.45, -0.50, -0.40, -0.55, -0.35)
     for x in (-0.75, -0.70, -0.65, -0.80, -0.85, -0.60)),
    key=lambda point: point[0] * point[0] + point[1] * point[1])

TOOL_OFFSET = 0.039
LIFT_HEIGHT = 0.10
IK_POS_TOL = 0.005
IK_AXIS_TOL_DEG = 5.0
# 运行时 cart_traj 是 6D 完整位姿，单 seed，混合范数 1e-3。
IK_FULL_TOL = 1e-3
# 竖直顶抓时绕工具轴滚转自由：逐个尝试，避免 IK 卡在单一滚转角。
ROLL_CANDIDATES_DEG = tuple(range(-180, 180, 15))
IK_SEEDS = [
    [0.0] * 6,
    [0.0, 0.3, -0.3, 0.0, 0.3, 0.0],
    [-0.6, 0.5, -0.7, 0.2, 0.4, 0.0],
    [0.8, 0.2, -0.5, -0.3, 0.3, 0.0],
    [3.14159, 0.3, -0.3, 0.0, 0.0, 0.0],
    [-3.14159, 0.3, -0.3, 0.0, 0.0, 0.0],
    [3.14159, -0.3, 0.4, 0.0, 0.3, 0.0],
    [-3.14159, -0.3, 0.4, 0.0, -0.3, 0.0],
]
ROBOT_BODIES = ('base_link', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6')

GROUND_PATCH = {
    'name': 'ground_green',
    'material': 'ground_green',
    'position': [0.75, 0.20, 0.000],
    'half_extents': [0.25, 0.25, 0.001],
    'rgba': [40.0 / 255.0, 100.0 / 255.0, 50.0 / 255.0, 1.0],
}


def _world_block(name, position, yaw_deg, size, category='big', red_top=None):
    block = {
        'name': name,
        'category': category,
        'position': [float(value) for value in position],
        'yaw_deg': float(yaw_deg),
        'size': list(size),
    }
    if red_top is not None:
        block['red_top'] = bool(red_top)
    return block


def _ik_environment():
    result = subprocess.run(
        ['bash', '-lc', 'source %s >/dev/null 2>&1 && env -0'
         % (ROOT / 'install' / 'setup.bash')],
        capture_output=True, text=True, timeout=30)
    return {key: value for key, value in
            (item.split('=', 1) for item in result.stdout.split('\0') if '=' in item)}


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


def _ik_solution(stdout):
    match = re.search(r'solution\s*=\s*\[([^\]]+)\]', stdout)
    if not match:
        return None
    return [float(value) for value in match.group(1).split(',')]


def _ik_top_face(block, urdf_path, env):
    """5D 宽松判据求顶面抓取位，返回 (grasp_joints, rotvec)。"""
    normal = np.array([0.0, 0.0, 1.0])
    center = np.asarray(block['position'], dtype=float)
    face_center = center + np.array([0.0, 0.0, block['size'][2] / 2.0])
    target = face_center + TOOL_OFFSET * normal
    for roll_deg in ROLL_CANDIDATES_DEG:
        rotvec = _rotvec(_tool_quat(normal, roll_deg))
        values = ['%.9f' % value for value in target.tolist() + rotvec]
        for seed in IK_SEEDS:
            args = [str(ROOT / 'build' / 'arm_controller' / 'ik_solve'), '--once',
                    '--axis', '--tool-axis', 'minus_z',
                    '--accept-axis', '%.3f' % IK_AXIS_TOL_DEG,
                    '--accept-position', '%.6f' % IK_POS_TOL, str(urdf_path)] + values \
                + ['%.9f' % value for value in seed]
            result = subprocess.run(args, capture_output=True, text=True,
                                    timeout=30, env=env)
            if 'converged  = yes' not in result.stdout:
                continue
            joints = _ik_solution(result.stdout)
            fk_match = re.search(r'fk\(sol\)\s*=\s*\[([^\]]+)\]', result.stdout)
            if joints is None or fk_match is None:
                continue
            fk = [float(value) for value in fk_match.group(1).split(',')]
            if len(fk) < 6:
                continue
            # 5D 求解会自由选滚转，6D 抬升必须以实际解的姿态为准。
            return joints, fk[3:6]
    return None, None


def _lift_reachable(lifted, grasp_joints, rotvec, urdf_path, env):
    """运行时同款 6D 预检：抓取姿态不变，仅 +Z 抬升 0.10 m；返回抬升位关节角。"""
    center = np.asarray(lifted['position'], dtype=float)
    target = center + np.array([0.0, 0.0, lifted['size'][2] / 2.0 + TOOL_OFFSET])
    values = ['%.9f' % value for value in target.tolist() + list(rotvec)]
    seed = [float(value) for value in grasp_joints] + [0.0]
    args = [str(ROOT / 'build' / 'arm_controller' / 'ik_solve'), '--once',
            '--tool-axis', 'minus_z', str(urdf_path)] + values \
        + ['%.9f' % value for value in seed]
    result = subprocess.run(args, capture_output=True, text=True, timeout=30, env=env)
    if 'converged  = yes' not in result.stdout:
        return None
    match = re.search(r'ik_err\s*=\s*([0-9.eE+-]+)', result.stdout)
    if match is None or float(match.group(1)) > IK_FULL_TOL:
        return None
    return _ik_solution(result.stdout)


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



def _scene_blocks(world_blocks, local_shift=True):
    if not local_shift:
        return [dict(block) for block in world_blocks]
    return [
        dict(block, position=[
            block['position'][0] - ZONE[0],
            block['position'][1] - ZONE[1],
            block['position'][2],
        ])
        for block in world_blocks
    ]


def _build_scene_text(world_blocks, camera, title_suffix=''):
    local_blocks = _scene_blocks(world_blocks)
    movables = tuple(block['name'] for block in world_blocks)
    hold_targets = {block['name']: tuple(block['position']) for block in world_blocks}
    return gen.build_scene(
        CASE_NAME, local_blocks, ZONE, camera,
        title='robotic_arm_vision_stereo_pick_back_place_front%s' % title_suffix,
        movable_names=movables,
        arm_include='robotic_arm_sim_pregrasp.xml',
        hold_targets=hold_targets,
        ground_patch=GROUND_PATCH,

        scenario_label=(
            '绿色中心三块堆塔：机械臂后方 place_big/pick_big 沿 y 并排，'
            'sky 后方自动选点；绿色区域中心 (0.75, 0.20) 为放置目标（seed %d）' % YAW_SEED),
    )


def _select_sky_position(base_blocks, camera, out_dir):
    """在机械臂后方地面自动选一个满足可达/无干涉/静止/不可见约束的天空块位置。"""
    env = _ik_environment()
    urdf_path = ROOT / 'src' / 'arm_model' / 'model' / 'robotic_arm_sim_pregrasp.urdf'
    if not (ROOT / 'build' / 'arm_controller' / 'ik_solve').is_file():
        raise RuntimeError('缺少 build/arm_controller/ik_solve，请先用 ./build.sh 构建')
    temp_scene = out_dir / '_sky_search_scene.xml'
    for x, y in SKY_CANDIDATES:
        block = _world_block(
            SKY_NAME, [x, y, SKY_SIZE[2] / 2.0], SKY_YAW_DEG, SKY_SIZE, 'sky',
            red_top=True)
        # 初始天空块改为 body x 分色：-x 红、+x 蓝；上表面呈红蓝双拼。
        block['visual_split_axis'] = 'x'
        world_blocks = list(base_blocks) + [block]
        temp_scene.write_text(_build_scene_text(world_blocks, camera), encoding='utf-8')
        try:
            model = mujoco.MjModel.from_xml_path(str(temp_scene))
            data = mujoco.MjData(model)
            mujoco.mj_step(model, data, nstep=300)
            body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, SKY_NAME)
            position_error = float(np.linalg.norm(
                data.xpos[body_id] - np.asarray(block['position'])))
            if position_error > 0.01:
                continue
            if any(_min_body_distance(model, data, SKY_NAME, other['name']) < SKY_CLEARANCE_M
                   for other in base_blocks):
                continue
            if any(_min_body_distance(model, data, SKY_NAME, body) < SKY_CLEARANCE_M
                   for body in ROBOT_BODIES):
                continue
            if _block_in_view(block, camera):
                continue
            grasp_joints, rotvec = _ik_top_face(block, urdf_path, env)
            if grasp_joints is None:
                continue
            lifted = dict(block)
            lifted['position'] = [block['position'][0], block['position'][1],
                                  block['position'][2] + LIFT_HEIGHT]
            above_joints = _lift_reachable(lifted, grasp_joints, rotvec, urdf_path, env)
            if above_joints is None:
                continue
            return block, grasp_joints, above_joints
        finally:
            temp_scene.unlink(missing_ok=True)
    raise RuntimeError('机械臂后方找不到满足条件的天空块初始点')


def build_payload(sky_position=None):
    world_blocks = [
        _world_block('pick_big', PICK_POS, PICK_YAW_DEG, BLOCK_SIZE),
        _world_block('place_big', PLACE_POS, PLACE_YAW_DEG, BLOCK_SIZE),
    ]
    if sky_position is not None:
        world_blocks.append(_world_block(
            SKY_NAME, sky_position, SKY_YAW_DEG, SKY_SIZE, 'sky'))
    return world_blocks


def main(argv=None):
    global YAW_SEED
    parser = argparse.ArgumentParser(description='生成后抓前放六轴双目场景')
    parser.add_argument('--out-dir', default=str(ROOT / 'src' / 'arm_model' / 'model'))
    parser.add_argument('--seed', type=int, default=YAW_SEED)
    args = parser.parse_args(argv)

    YAW_SEED = int(args.seed)
    out_dir = Path(args.out_dir)
    truth_dir = out_dir / 'stereo_truth'
    out_dir.mkdir(parents=True, exist_ok=True)
    truth_dir.mkdir(parents=True, exist_ok=True)
    texture_dir = out_dir / 'stereo_textures'
    texture_dir.mkdir(parents=True, exist_ok=True)
    source_textures = ROOT / 'src' / 'view' / 'usb_view' / 'assets' / 'textures'
    for filename in ('red_noise.png', 'blue_noise.png'):
        shutil.copyfile(source_textures / filename, texture_dir / filename)

    camera = gen._camera_config(
        CAMERA_POS, CAMERA_TARGET, CAMERA_BASELINE,
        CAMERA_FOVY, CAMERA_WIDTH, CAMERA_HEIGHT)
    base_blocks = build_payload()
    sky_block, sky_grasp_joints, sky_above_joints = _select_sky_position(
        base_blocks, camera, out_dir)
    world_blocks = base_blocks + [sky_block]
    sky_position = sky_block['position']

    scene_path = out_dir / SCENE_NAME
    scene_path.write_text(_build_scene_text(world_blocks, camera), encoding='utf-8')

    payload = {
        'case': CASE_NAME,
        'scene': SCENE_NAME,
        'zone_center': ZONE,
        'camera': camera,
        'blocks': world_blocks,
        'movable_blocks': ['place_big', 'pick_big', SKY_NAME],
        'visible_blocks': [],
        'stack_order': ['place_big', 'pick_big', SKY_NAME],
        'pick_block': 'pick_big',
        'place_block': 'place_big',
        'sky_block': SKY_NAME,
        'sky_initial_position': sky_position,
        'yaw_seed': YAW_SEED,
        'ground_patch': {
            'name': GROUND_PATCH['name'],
            'center': GROUND_PATCH['position'],
            'size': [2.0 * GROUND_PATCH['half_extents'][0],
                     2.0 * GROUND_PATCH['half_extents'][1],
                     2.0 * GROUND_PATCH['half_extents'][2]],
            'rgba': GROUND_PATCH['rgba'],
            'collidable': False,
        },
    }
    (truth_dir / TRUTH_NAME).write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')
    print('scene: %s' % scene_path)
    print('truth: %s' % (truth_dir / TRUTH_NAME))
    for block in world_blocks:
        print('  %s pos=%s yaw=%.3f°' % (
            block['name'], block['position'], block['yaw_deg']))
    print('  sky grasp_joints=%s' % sky_grasp_joints)
    print('  sky above_joints=%s' % sky_above_joints)
    return 0


if __name__ == '__main__':
    sys.exit(main())