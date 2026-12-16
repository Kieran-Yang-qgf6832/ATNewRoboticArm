#!/usr/bin/env python3
"""生成“后抓前放”六轴双目场景 MJCF 与真值 JSON。

场景语义：
- 机械臂 base_link 固定在原点，面向 +x；
- pick_big 在机械臂后方（-x）地面，作为顶面抓取源；
- place_big 在机械臂前方（+x）地面，作为顶面放置基座，需完整出现在双目画面内；
- 两块均为 0.35 m 立方体、可搬（freejoint），配 suction/hold weld 与专属控制器 overlay。

用法（在仓库根）：
    python3 src/view/scripts/generate_pick_back_place_front_scene.py
    python3 src/view/scripts/generate_pick_back_place_front_scene.py --out-dir src/arm_model/model
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src' / 'view' / 'usb_view'))
sys.path.insert(0, str(ROOT / 'src' / 'view' / 'scripts'))

import generate_stereo_scenes as gen  # noqa: E402

SCENE_NAME = 'scene_vision_stereo_pick_back_place_front.xml'
CASE_NAME = 'pick_back_place_front'
TRUTH_NAME = 'scene_vision_stereo_pick_back_place_front.json'

ZONE = [0.75, 0.0]
CAMERA_POS = [-0.06, 0.30, 0.15]
CAMERA_TARGET = [0.75, 0.0, 0.41]
CAMERA_BASELINE = 0.06
CAMERA_FOVY = 90.0
CAMERA_WIDTH = 800
CAMERA_HEIGHT = 462

PICK_POS = [-0.65, 0.30, 0.175]
PLACE_POS = [0.75, 0.20, 0.175]
BLOCK_SIZE = [0.35, 0.35, 0.35]
YAW_LIMIT_DEG = 10.0
YAW_SEED = 20261216

GROUND_PATCH = {
    'name': 'ground_green',
    'material': 'ground_green',
    'position': [0.75, 0.20, -0.001],
    'half_extents': [0.25, 0.25, 0.001],
    'rgba': [40.0 / 255.0, 100.0 / 255.0, 50.0 / 255.0, 1.0],
}


def _world_block(name, position, yaw_deg):
    return {
        'name': name,
        'category': 'big',
        'position': [float(value) for value in position],
        'yaw_deg': float(yaw_deg),
        'size': list(BLOCK_SIZE),
    }


def build_payload():
    rng = np.random.default_rng(YAW_SEED)
    pick_yaw = float(rng.uniform(-YAW_LIMIT_DEG, YAW_LIMIT_DEG))
    place_yaw = float(rng.uniform(-YAW_LIMIT_DEG, YAW_LIMIT_DEG))
    world_blocks = [
        _world_block('pick_big', PICK_POS, pick_yaw),
        _world_block('place_big', PLACE_POS, place_yaw),
    ]
    local_blocks = [
        dict(block, position=[
            block['position'][0] - ZONE[0],
            block['position'][1] - ZONE[1],
            block['position'][2],
        ])
        for block in world_blocks
    ]
    camera = gen._camera_config(
        CAMERA_POS, CAMERA_TARGET, CAMERA_BASELINE,
        CAMERA_FOVY, CAMERA_WIDTH, CAMERA_HEIGHT)
    hold_targets = {
        'pick_big': tuple(PICK_POS),
        'place_big': tuple(PLACE_POS),
    }
    return local_blocks, world_blocks, camera, hold_targets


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

    local_blocks, world_blocks, camera, hold_targets = build_payload()
    scene_path = out_dir / SCENE_NAME
    scene_path.write_text(
        gen.build_scene(
            CASE_NAME, local_blocks, ZONE, camera,
            title='robotic_arm_vision_stereo_pick_back_place_front',
            movable_names=('pick_big', 'place_big'),
            arm_include='robotic_arm_sim_pregrasp.xml',
            hold_targets=hold_targets,
            ground_patch=GROUND_PATCH,
            scenario_label=(
                '后抓前放演示：机械臂后方 pick_big 顶面抓取，'
                '前方 place_big 顶面放置；双可搬块（seed %d）' % YAW_SEED),
        ),
        encoding='utf-8',
    )

    payload = {
        'case': CASE_NAME,
        'scene': SCENE_NAME,
        'zone_center': ZONE,
        'camera': camera,
        'blocks': world_blocks,
        'movable_blocks': ['pick_big', 'place_big'],
        'visible_blocks': ['place_big'],
        'pick_block': 'pick_big',
        'place_block': 'place_big',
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
    return 0


if __name__ == '__main__':
    sys.exit(main())