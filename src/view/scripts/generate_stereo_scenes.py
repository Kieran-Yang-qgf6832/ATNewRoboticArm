#!/usr/bin/env python3
"""生成 6dof 双目多场景 MJCF 与真值 JSON（不依赖 ROS，需 numpy/scipy）。

用法（在仓库根）：
    python3 src/view/scripts/generate_stereo_scenes.py \
        --out-dir src/arm_model/model \
        --zone 0.75 0 \
        --camera-pos 0.0 -0.45 0.55 \
        --camera-lift 0.20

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
from usb_view.scene.layout import place_blocks, z_quat  # noqa: E402

BASELINE_NAME = 'scene_vision_stereo.xml'

# name, big_count, sky_count, seed, kind, params
CASES = [
    ('baseline', 4, 2, 42, 'legacy', {}),
    ('offset10', 4, 2, 42, 'legacy', {'dx': 0.10}),
    ('yaw15', 4, 2, 42, 'legacy', {'yaw': 15.0}),
    ('yaw_offset', 4, 2, 42, 'legacy', {'dx': 0.05, 'yaw': 10.0}),
    ('stack_offset', 4, 2, 42, 'legacy', {'stack_offset': 0.10, 'stack_yaw_deg': 10.0}),
    ('few', 2, 1, 0, 'grid', {}),
    ('mid', 6, 3, 6, 'grid', {}),
    ('many', 10, 5, 0, 'grid', {}),
    ('sky_edge', 4, 3, 3, 'grid', {'sky_edge': True}),
    ('three_layers', 6, 2, 5, 'grid', {'max_big_layers': 3, 'one_column': True}),
]


def _layout(case):
    name, big, sky, seed, kind, params = case
    rng = np.random.default_rng(seed)
    if kind == 'legacy':
        entries = place_blocks(
            rng, big_count=big, sky_count=sky,
            stack_offset=float(params.get('stack_offset', 0.0)),
            stack_yaw_jitter=math.radians(float(params.get('stack_yaw_deg', 0.0))))
    else:
        max_layers = int(params.get('max_big_layers', 3))
        entries = place_blocks(rng, big_count=big, sky_count=sky,
                               max_big_layers=max_layers)
        if params.get('one_column'):
            rewritten = []
            for item in entries:
                if item[0]['kind'] == 'big':
                    layer = int(round((item[3] - BIG_HALF) / (2.0 * BIG_HALF)))
                    rewritten.append((item[0], 0.0, 0.0,
                                      BIG_HALF + 2.0 * BIG_HALF * layer,
                                      item[4], item[5]))
                else:
                    rewritten.append(item)
            entries = rewritten
    blocks = []
    for entry, x, y, z, ang, red_top in entries:
        # 相机固定在 base 附近（-x 侧）朝 +x 看，天块必须比大块更靠近相机，
        # 否则会被大块遮住；把原交接区局部 x 镜像并保持右手朝向。
        x, ang = -x, -ang
        angle = ang + math.radians(float(params.get('yaw', 0.0)))
        x += float(params.get('dx', 0.0))
        if params.get('sky_edge') and entry['kind'] == 'sky':
            y = math.copysign(0.30, y if y else 1.0)
        blocks.append({
            'name': '%s_%d' % (entry['kind'], entry['idx']),
            'category': entry['kind'],
            'position': [float(x), float(y), float(z)],
            'yaw_deg': float(math.degrees(angle)),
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


def _block_xml(block, zone):
    pos = [float(block['position'][0] + zone[0]),
           float(block['position'][1] + zone[1]),
           float(block['position'][2])]
    quat = z_quat(math.radians(block['yaw_deg']))
    quat_str = ' '.join('%.6f' % value for value in quat)
    body = ['    <body name="%s" pos="%s" quat="%s">'
            % (block['name'], ' '.join('%.6f' % value for value in pos), quat_str)]
    if block['category'] == 'big':
        half = BIG_HALF
        body.append('      <geom name="%s_geom" type="box" size="%.6f %.6f %.6f"'
                    ' material="stereo_red" group="0"/>' % (block['name'], half, half, half))
    else:
        top, bottom = ('stereo_red', 'stereo_blue') if block['red_top'] else ('stereo_blue', 'stereo_red')
        for mat, z in ((top, SKY_HALF_Z), (bottom, -SKY_HALF_Z)):
            body.append('      <geom name="%s_%s" type="box" size="%.6f %.6f %.6f"'
                        ' pos="0 0 %.6f" material="%s" group="0"/>'
                        % (block['name'], 'top' if z > 0 else 'bottom',
                           SKY_HALF, SKY_HALF, SKY_HALF_Z, z, mat))
    body.append('    </body>')
    return '\n'.join(body)


def build_scene(name, blocks, zone, camera, title=None):
    block_xml = '\n\n'.join(_block_xml(block, zone) for block in blocks)
    zone_str = ' '.join('%.6f' % value for value in zone) + ' -0.001'
    return """<mujoco model="%s">
  <!-- 由 view/scripts/generate_stereo_scenes.py 生成；机械臂 base_link 保持在原点。 -->
  <option timestep="0.002" gravity="0 0 -9.81"/>
  <include file="robotic_arm.xml"/>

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
  </asset>

  <worldbody>
    <geom name="ground" type="plane" size="50 50 0.3" pos="0 0 0"
          contype="1" conaffinity="1"/>
    <geom name="handover" type="box" pos="%s" size="0.5 0.5 0.001"
          material="handover_yellow" contype="0" conaffinity="0"/>
    <light name="main_light" pos="0 0 4" dir="0 0 -1" directional="true"/>

%s

%s
  </worldbody>
</mujoco>
""" % (title or name, zone[0], zone_str, _camera_xml(camera), block_xml)


def main(argv=None):
    parser = argparse.ArgumentParser(description='生成 6dof 双目多场景与真值')
    parser.add_argument('--out-dir', default=str(ROOT / 'src' / 'arm_model' / 'model'))
    parser.add_argument('--zone', nargs=2, type=float, default=[0.75, 0.0],
                        help='交接区中心 x y（机械臂 base 在原点）')
    parser.add_argument('--camera-pos', nargs=3, type=float, default=[0.0, 0.0, 0.20])
    parser.add_argument('--camera-lift', type=float, default=0.20,
                        help='相机注视点相对交接区中心的 z 抬升')
    parser.add_argument('--baseline', type=float, default=0.06)
    parser.add_argument('--fovy', type=float, default=90.0)
    parser.add_argument('--width', type=int, default=800)
    parser.add_argument('--height', type=int, default=462)
    parser.add_argument('--cases', default='', help='逗号分隔只生成指定 case')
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
        (out_dir / scene_name).write_text(
            build_scene(case[0], blocks, args.zone, camera,
                        title='robotic_arm_vision_stereo_%s' % case[0]),
            encoding='utf-8')
        payload = {
            'case': case[0],
            'scene': scene_name,
            'zone_center': args.zone,
            'camera': camera,
            'blocks': world_blocks,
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
