#!/usr/bin/env python3
"""生成 6dof 双目多场景 MJCF 与真值 JSON（不依赖 ROS，需 numpy/scipy）。

用法（在仓库根）：
    python3 src/view/scripts/generate_stereo_scenes.py \
        --out-dir src/arm_model/model \
        --zone 0.75 0 \
        --camera-pos -0.06 0.30 0.15 \
        --camera-lift 0.41

每个场景写 `scene_vision_stereo_<case>.xml` 与
`stereo_truth/scene_vision_stereo_<case>.json`。baseline 场景名保持
`scene_vision_stereo.xml`，内容与 case=baseline 相同。
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src' / 'view'))
sys.path.insert(0, str(ROOT / 'src' / 'view' / 'usb_view'))

from usb_view import geometry  # noqa: E402
from usb_view.constants import BIG_HALF, SKY_HALF, SKY_HALF_Z  # noqa: E402
from usb_view.scene.layout import place_blocks_near_far, z_quat  # noqa: E402

BASELINE_NAME = 'scene_vision_stereo.xml'

# 抓取演示场景里允许被吸盘搬走的块。其余块保持静态，避免无谓的动力学抖动。
GRASP_MOVABLE_BLOCKS = ('big_0', 'big_1', 'sky_0', 'sky_1')

# 后方放置保持点的静态参考坐标：当前 release 不激活 hold weld，
# 块自由落体，这里的坐标不再决定落点。
# big_1 第一层、big_0 第二层；天空块同理。
GRASP_HOLD_TARGETS = {
    'big_0': (-0.25, 0.20, 0.525),
    'big_1': (-0.25, 0.20, 0.175),
    'sky_0': (-0.55, 0.0, 0.10),
    'sky_1': (-0.55, 0.0, 0.30),
}

# name, big_count, sky_count, seed, kind, params
# 近/远两侧分组布局：4+2 每侧一柱两层；其余按每柱最多 3 层自动分柱。
# offset10/yaw15/yaw_offset 现在表示“天空块相对同侧大块柱”的偏移，不再平移整场。
CASES = [
    ('baseline', 4, 2, 42, 'near_far', {}),
    ('grasp', 4, 2, 42, 'near_far', {}),
    ('offset10', 4, 2, 42, 'near_far', {'sky_offset_y': 0.10}),
    ('yaw15', 4, 2, 42, 'near_far', {'sky_yaw_deg': 15.0}),
    ('yaw_offset', 4, 2, 42, 'near_far', {'sky_offset_x': 0.05, 'sky_offset_y': 0.05, 'sky_yaw_deg': 10.0}),
    ('stack_offset', 4, 2, 42, 'near_far', {'stack_offset': 0.10, 'stack_yaw_deg': 10.0}),
    ('few', 2, 1, 0, 'near_far', {}),
    ('mid', 6, 3, 6, 'near_far', {}),
    ('many', 10, 5, 0, 'near_far', {}),
    ('sky_edge', 4, 3, 3, 'near_far', {'sky_edge': True}),
    ('three_layers', 6, 2, 5, 'near_far', {'max_big_layers': 3}),
]

# 各 case 的场景身份，写进生成 MJCF 的头部注释
SCENARIO_LABELS = {
    'baseline': '交接区基准，4 大块 + 2 天空块（seed 42）',
    'grasp': '交接区抓取演示，4 大块 + 2 天空块（可搬块 big_0/big_1/sky_0/sky_1）',
    'offset10': '天空块相对同侧大块柱沿 y 偏移 0.10 m',
    'yaw15': '天空块 yaw 15°',
    'yaw_offset': '天空块 x/y 各偏移 0.05 m 且 yaw 10°',
    'stack_offset': '堆叠柱偏移 0.10 m 且 yaw 10°',
    'few': '少量块，2 大块 + 1 天空块（seed 0）',
    'mid': '中量块，6 大块 + 3 天空块（seed 6）',
    'many': '大量块，10 大块 + 5 天空块（seed 0）',
    'sky_edge': '天空块靠边布局，4 大块 + 3 天空块（seed 3）',
    'three_layers': '大块最多三层，6 大块 + 2 天空块（seed 5）',
}


def _layout(case):
    name, big, sky, seed, kind, params = case
    del kind
    rng = np.random.default_rng(seed)
    entries = place_blocks_near_far(
        rng, big_count=big, sky_count=sky,
        max_big_layers=int(params.get('max_big_layers', 3)),
        stack_offset=float(params.get('stack_offset', 0.0)),
        stack_yaw_jitter=math.radians(float(params.get('stack_yaw_deg', 0.0))),
        sky_offset_x=float(params.get('sky_offset_x', 0.0)),
        sky_offset_y=float(params.get('sky_offset_y', 0.0)),
        sky_yaw_deg=float(params.get('sky_yaw_deg', 0.0)),
        sky_side=str(params.get('sky_side', 'alternate')),
        sky_edge=bool(params.get('sky_edge', False)),
    )
    blocks = []
    for entry, x, y, z, ang, red_top in entries:
        # 相机在 base 侧后上方（-x/-y 侧）朝 +x 看交接区，近侧天空块必须比
        # 大块更靠近相机，否则会被大块遮住；把布局局部 x 镜像并保持右手朝向。
        x, ang = -x, -ang
        blocks.append({
            'name': '%s_%d' % (entry['kind'], entry['idx']),
            'category': entry['kind'],
            'position': [float(x), float(y), float(z)],
            'yaw_deg': float(math.degrees(ang)),
            'red_top': bool(red_top) if red_top is not None else None,
            'size': ([2.0 * BIG_HALF] * 3 if entry['kind'] == 'big'
                     else [2.0 * SKY_HALF, 2.0 * SKY_HALF, 2.0 * SKY_HALF_Z]),
        })
    return blocks


def _camera_config(position, target, baseline, fovy, width, height):
    rotation = geometry.look_at_rotation(position, target)
    x_axis, y_axis = rotation[:, 0], rotation[:, 1]
    pos = np.asarray(position, dtype=float)
    return {
        'position': pos.tolist(),
        'target': np.asarray(target, dtype=float).tolist(),
        'quaternion_wxyz': list(geometry.matrix_to_quat_wxyz(rotation)),
        'baseline': float(baseline),
        'fovy_deg': float(fovy),
        'image_width': int(width),
        'image_height': int(height),
        'xyaxes': np.concatenate([x_axis, y_axis]).tolist(),
        'left_position': (pos - baseline / 2.0 * x_axis).tolist(),
        'right_position': (pos + baseline / 2.0 * x_axis).tolist(),
    }


def _stereo_calibration(camera):
    """由场景相机参数生成 OpenCV 风格的双目标定 JSON（理想无畸变、平行光轴）。"""
    width = int(camera['image_width'])
    height = int(camera['image_height'])
    fovy = float(camera['fovy_deg'])
    baseline = float(camera['baseline'])
    focal = (height / 2.0) / math.tan(math.radians(fovy) / 2.0)
    cx, cy = width / 2.0, height / 2.0
    k = [[focal, 0.0, cx], [0.0, focal, cy], [0.0, 0.0, 1.0]]
    identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    zeros = [0.0, 0.0, 0.0, 0.0, 0.0]
    return {
        'image_size': [width, height],
        'left': {'K': k, 'D': zeros},
        'right': {'K': k, 'D': zeros},
        'stereo': {
            'R': identity,
            'T': [-baseline, 0.0, 0.0],
            'R1': identity,
            'R2': identity,
            'P1': [k[0] + [0.0], k[1] + [0.0], k[2] + [0.0]],
            'P2': [k[0] + [-focal * baseline], k[1] + [0.0], k[2] + [0.0]],
        },
    }


def _camera_xml(camera):
    lines = []
    for name, key in (('cam_left', 'left_position'),
                      ('cam_right', 'right_position')):
        pos = camera[key]
        axes = ' '.join('%.6f' % value for value in camera['xyaxes'])
        pos_str = ' '.join('%.6f' % value for value in pos)
        lines.append('    <camera name="%s" pos="%s" xyaxes="%s" fovy="%.1f" resolution="%d %d"/>'
                     % (name, pos_str, axes, camera['fovy_deg'],
                        camera['image_width'], camera['image_height']))
    return '\n'.join(lines)


def _block_xml(block, zone, movable=False):
    pos = [float(block['position'][0] + zone[0]),
           float(block['position'][1] + zone[1]),
           float(block['position'][2])]
    quat = z_quat(math.radians(block['yaw_deg']))
    quat_str = ' '.join('%.6f' % value for value in quat)
    body = ['    <body name="%s" pos="%s" quat="%s">'
            % (block['name'], ' '.join('%.6f' % value for value in pos), quat_str)]
    if movable:
        half = BIG_HALF if block['category'] == 'big' else SKY_HALF
        # 演示用轻量块：六轴腕部 joint5 增益较低，1 kg 大块在顶面抓取搬运时
        # 会产生 0.4 rad 级跟踪偏差；降到 0.3 kg 后关节跟得上，落点才可控。
        mass = 0.3 if block['category'] == 'big' else 0.2
        inertia = mass * (2.0 * half) ** 2 / 6.0
        body.append('      <joint type="free" name="%s_freejoint" damping="2.0" armature="0.01"/>' % block['name'])
        body.append('      <inertial pos="0 0 0" mass="%.3f" diaginertia="%.6f %.6f %.6f"/>'
                    % (mass, inertia, inertia, inertia))
    friction = ' friction="0.20 0.005 0.0001" solref="0.05 1"' if movable else ''
    if block['category'] == 'big':
        half = BIG_HALF
        body.append('      <geom name="%s_geom" type="box" size="%.6f %.6f %.6f"'
                    ' material="stereo_red" group="0"%s/>' % (block['name'], half, half, half, friction))
    else:
        top, bottom = ('stereo_red', 'stereo_blue') if block['red_top'] else ('stereo_blue', 'stereo_red')
        for mat, z in ((top, SKY_HALF_Z), (bottom, -SKY_HALF_Z)):
            body.append('      <geom name="%s_%s" type="box" size="%.6f %.6f %.6f"'
                        ' pos="0 0 %.6f" material="%s" group="0"%s/>'
                        % (block['name'], 'top' if z > 0 else 'bottom',
                           SKY_HALF, SKY_HALF, SKY_HALF_Z, z, mat, friction))
    body.append('    </body>')
    return '\n'.join(body)



def _grasp_anchor_xml(movable_names, hold_targets=None):
    """每个可搬块一个静态放置锚点，hold weld 用它作为世界系静态参考。"""
    if not movable_names:
        return ''
    targets = hold_targets or GRASP_HOLD_TARGETS
    lines = []
    for name in movable_names:
        x, y, z = targets[name]
        lines.append('    <body name="place_anchor_%s" pos="%.4f %.4f %.4f"/>' % (name, x, y, z))
    return '\n'.join(lines)


def _grasp_equality_xml(movable_names, hold_targets=None):
    if not movable_names:
        return ''
    lines = ['  <equality>']
    for name in movable_names:
        lines.append('    <weld name="suction_weld_%s" body1="link6" body2="%s"'
                     ' active="false" solref="0.02 1"/>' % (name, name))
        # 放置保持 weld：当前 release 不激活，块自由落体（保留用于回退）。
        lines.append('    <weld name="hold_weld_%s" body1="place_anchor_%s" body2="%s"'
                     ' active="false" solref="0.02 1"/>' % (name, name, name))
    lines.append('  </equality>')
    return '\n'.join(lines)


def _grasp_contact_xml(movable_names):
    if not movable_names:
        return ''
    robot_bodies = ('base_link', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6')
    lines = ['  <contact>']
    for block_name in movable_names:
        for robot_body in robot_bodies:
            lines.append('    <exclude body1="%s" body2="%s"/>' % (robot_body, block_name))


    lines.append('  </contact>')
    return '\n'.join(lines)


def build_scene(name, blocks, zone, camera, title=None, movable_names=(),
                arm_include='robotic_arm.xml', hold_targets=None, scenario_label=None,
                ground_patch=None, block_xml_fn=None):
    movable_names = tuple(movable_names)
    render_block = block_xml_fn or _block_xml
    block_xml = '\n\n'.join(
        render_block(block, zone, movable=block['name'] in movable_names)
        for block in blocks)
    zone_str = ' '.join('%.6f' % value for value in zone) + ' -0.001'
    equality_xml = _grasp_equality_xml(movable_names, hold_targets)
    contact_xml = _grasp_contact_xml(movable_names)
    rack_xml = _grasp_anchor_xml(movable_names, hold_targets)
    patch_material_xml = ''
    if ground_patch is None:
        patch_geom_xml = (
            '    <geom name="handover" type="box" pos="%s" size="0.5 0.5 0.001"\n'
            '          material="handover_yellow" contype="0" conaffinity="0"/>' % zone_str)
    else:
        patch_material = str(ground_patch['material'])
        patch_rgba = ' '.join('%.6f' % float(value) for value in ground_patch['rgba'])
        patch_pos = ' '.join('%.6f' % float(value) for value in ground_patch['position'])
        patch_half = ' '.join('%.6f' % float(value) for value in ground_patch['half_extents'])
        patch_material_xml = (
            '    <material name="%s" rgba="%s" specular="0.15"/>'
            % (patch_material, patch_rgba))
        patch_geom_xml = (
            '    <geom name="%s" type="box" pos="%s" size="%s"\n'
            '          material="%s" contype="0" conaffinity="0"/>'
            % (ground_patch['name'], patch_pos, patch_half, patch_material))
    return """<mujoco model="%s">
  <!--
    场景身份：6dof 双目场景矩阵，%s；机械臂 base_link 保持在原点
    用途：usb_stereo 双目识别与 5D IK 离线验收（场景矩阵或专用检查脚本）
    状态：在用；由 view/scripts 下的场景生成脚本生成，改注释请同步脚本模板
  -->
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <include file="%s"/>

  <statistic center="%.3f 0 0.4" extent="2.0"/>
  <visual>
    <headlight diffuse="0.2 0.2 0.2" ambient="0.45 0.45 0.45" specular="0.1 0.1 0.1"/>
    <rgba haze="0 0 0 0"/>
    <global offwidth="1920" offheight="1080"/>
  </visual>

  <asset>
    <texture name="stereo_red_noise" type="2d" file="stereo_textures/red_noise.png"/>
    <texture name="stereo_blue_noise" type="2d" file="stereo_textures/blue_noise.png"/>
    <material name="stereo_red" texture="stereo_red_noise" texuniform="true"
              texrepeat="3 3" specular="0.2" shininess="0.3"/>
    <material name="stereo_blue" texture="stereo_blue_noise" texuniform="true"
              texrepeat="3 3" specular="0.2" shininess="0.3"/>
    <material name="handover_yellow" rgba="0.95 0.8 0.05 1" specular="0.15"/>
%s

  </asset>

  <worldbody>
    <geom name="ground" type="plane" size="50 50 0.3" pos="0 0 0"
          contype="1" conaffinity="1"/>
%s
    <light name="main_light" pos="0 0 4" dir="0 0 -1" directional="true"/>
    <!-- 放置保持 weld 的静态锚点；无几何、不参与碰撞。 -->


%s

%s
%s
  </worldbody>
%s
%s
</mujoco>
""" % (title or name, scenario_label or SCENARIO_LABELS.get(name, '未登记 case'), arm_include,
       zone[0], patch_material_xml, patch_geom_xml, _camera_xml(camera),
       block_xml, rack_xml, equality_xml, contact_xml)


def main(argv=None):
    parser = argparse.ArgumentParser(description='生成 6dof 双目多场景与真值')
    parser.add_argument('--out-dir', default=str(ROOT / 'src' / 'arm_model' / 'model'))
    parser.add_argument('--zone', nargs=2, type=float, default=[0.75, 0.0],
                        help='交接区中心 x y（机械臂 base 在原点）')
    parser.add_argument('--camera-pos', nargs=3, type=float, default=[-0.06, 0.30, 0.15])
    parser.add_argument('--camera-lift', type=float, default=0.41,
                        help='相机注视点相对交接区中心的 z 抬升')
    parser.add_argument('--baseline', type=float, default=0.06)
    parser.add_argument('--fovy', type=float, default=90.0)
    parser.add_argument('--width', type=int, default=800)
    parser.add_argument('--height', type=int, default=462)
    parser.add_argument('--cases', default='', help='逗号分隔只生成指定 case')
    parser.add_argument(
        '--calibration-out',
        default=str(ROOT / 'src' / 'view' / 'config' / 'usb_stereo'
                    / 'stereo_calibration_sim.json'),
        help='仿真双目标定 JSON 输出路径（空字符串表示不写）')
    args = parser.parse_args(argv)

    out_dir = Path(args.out_dir)
    truth_dir = out_dir / 'stereo_truth'
    texture_dir = out_dir / 'stereo_textures'
    out_dir.mkdir(parents=True, exist_ok=True)
    truth_dir.mkdir(parents=True, exist_ok=True)
    texture_dir.mkdir(parents=True, exist_ok=True)
    source_textures = ROOT / 'src' / 'view' / 'usb_view' / 'assets' / 'textures'
    for filename in ('red_noise.png', 'blue_noise.png'):
        shutil.copyfile(source_textures / filename, texture_dir / filename)
    camera = _camera_config(args.camera_pos,
                            [args.zone[0], args.zone[1], args.camera_lift],
                            args.baseline, args.fovy, args.width, args.height)
    if args.calibration_out:
        calibration_path = Path(args.calibration_out)
        calibration_path.parent.mkdir(parents=True, exist_ok=True)
        calibration_path.write_text(
            json.dumps(_stereo_calibration(camera), ensure_ascii=False, indent=2),
            encoding='utf-8')
        print('calibration: %s' % calibration_path)
    wanted = set(args.cases.split(',')) if args.cases else None
    for case in CASES:
        if wanted and case[0] not in wanted:
            continue
        blocks = _layout(case)
        world_blocks = []
        for block in blocks:
            world_blocks.append(dict(block, position=[
                block['position'][0] + args.zone[0],
                block['position'][1] + args.zone[1],
                block['position'][2]]))
        scene_name = BASELINE_NAME if case[0] == 'baseline' else \
            'scene_vision_stereo_%s.xml' % case[0]
        movable_names = GRASP_MOVABLE_BLOCKS if case[0] == 'grasp' else ()
        arm_include = ('robotic_arm_sim_pregrasp.xml' if case[0] == 'grasp'
                       else 'robotic_arm.xml')
        (out_dir / scene_name).write_text(
            build_scene(case[0], blocks, args.zone, camera,
                        title='robotic_arm_vision_stereo_%s' % case[0],
                        movable_names=movable_names, arm_include=arm_include),
            encoding='utf-8')
        payload = {
            'case': case[0],
            'scene': scene_name,
            'zone_center': args.zone,
            'camera': camera,
            'blocks': world_blocks,
            'movable_blocks': list(movable_names),
        }
        (truth_dir / (scene_name.replace('.xml', '.json'))).write_text(
            json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')
        print('%s: %d blocks (%d big + %d sky)' % (
            scene_name, len(blocks),
            sum(b['category'] == 'big' for b in blocks),
            sum(b['category'] == 'sky' for b in blocks)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
