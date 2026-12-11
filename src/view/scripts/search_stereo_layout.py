#!/usr/bin/env python3
"""搜索六轴近/远侧布局的 zone 与相机位姿（视觉识别指标驱动）。

用法（仓库根）：
    python3 src/view/scripts/search_stereo_layout.py \
        --report src/view/out/stereo_layout_search.json

流程：先在 4+2 baseline 上做相机可见性粗筛，再用实际识别指标精筛；
随后固定相机搜索 zone，交替 2~3 轮。搜索只改临时场景文件，不覆盖正式场景。
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src' / 'view'))
sys.path.insert(0, str(ROOT / 'src' / 'view' / 'usb_view'))
sys.path.insert(0, str(ROOT / 'src' / 'view' / 'scripts'))

import mujoco  # noqa: E402

import generate_stereo_scenes as gen  # noqa: E402
from check_stereo_scenes import _detection_metrics  # noqa: E402
from usb_view.vision import StereoRig, recognize  # noqa: E402

MODEL_DIR = ROOT / 'src' / 'arm_model' / 'model'
SEARCH_SCENE = MODEL_DIR / 'scene_vision_stereo_search.xml'
SGBM = {'num_disparities': 48, 'block_size': 7}
BASELINE_CASE = gen.CASES[0]


def _make_world_blocks(case, zone):
    local_blocks = gen._layout(case)
    world_blocks = []
    for block in local_blocks:
        item = dict(block)
        item['position'] = [
            float(block['position'][0] + zone[0]),
            float(block['position'][1] + zone[1]),
            float(block['position'][2]),
        ]
        world_blocks.append(item)
    return local_blocks, world_blocks


def _build_model(zone, camera_position, camera_lift):
    local_blocks, world_blocks = _make_world_blocks(BASELINE_CASE, zone)
    camera = gen._camera_config(
        camera_position,
        [zone[0], zone[1], camera_lift],
        0.06,
        90.0,
        800,
        462,
    )
    xml = gen.build_scene('search_baseline', local_blocks, zone, camera)
    SEARCH_SCENE.write_text(xml, encoding='utf-8')
    model = mujoco.MjModel.from_xml_path(str(SEARCH_SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_step(model, data, nstep=300)
    return model, data, camera, world_blocks


def _visible_stats(model, data):
    renderer = mujoco.Renderer(model, height=231, width=400)
    renderer.enable_segmentation_rendering()
    renderer.update_scene(data, camera='cam_left')
    segmentation = renderer.render()
    renderer.close()
    objid = segmentation[:, :, 0]
    objtype = segmentation[:, :, 1]
    geom_enum = int(mujoco.mjtObj.mjOBJ_GEOM)
    per_body = {}
    for geom_id in range(model.ngeom):
        body_id = int(model.geom_bodyid[geom_id])
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
        if name and (name.startswith('big_') or name.startswith('sky_')):
            count = int(np.sum((objid == geom_id) & (objtype == geom_enum)))
            per_body[name] = per_body.get(name, 0) + count
    visible = [name for name, count in per_body.items() if count >= 150]
    return {
        'visible_blocks': len(visible),
        'visible_pixels': int(sum(per_body[name] for name in visible)),
        'min_visible_pixels': int(min(per_body.values())) if per_body else 0,
        'per_body_pixels': {name: int(count) for name, count in per_body.items()},
    }


def _detection(model, data, camera, world_blocks, zone):
    rig = StereoRig(camera)
    try:
        detections, _, _ = recognize(
            model, data, rig,
            params={'zone_center': zone, 'sgbm': SGBM},
        )
    finally:
        rig.close()
    return _detection_metrics(detections, world_blocks)


def _rank_key(item):
    detection = item.get('detection')
    if detection is None:
        return (False, 0.0, -9.0, -999.0, item.get('visible_blocks', 0),
                item.get('visible_pixels', 0))
    passed = (
        detection['recall'] >= 0.90
        and detection['position_mean_m'] is not None
        and detection['position_mean_m'] <= 0.02
        and detection['yaw_mean_deg'] is not None
        and detection['yaw_mean_deg'] <= 10.0
    )
    return (
        passed,
        detection['recall'],
        -(detection['position_mean_m'] if detection['position_mean_m'] is not None else 9.0),
        -(detection['yaw_mean_deg'] if detection['yaw_mean_deg'] is not None else 999.0),
        item.get('min_visible_pixels', 0),
        item.get('visible_pixels', 0),
    )


def _evaluate(zone, camera_position, camera_lift, with_detection, tag):
    started = time.time()
    model, data, camera, world_blocks = _build_model(zone, camera_position, camera_lift)
    visible = _visible_stats(model, data)
    detection = None
    if with_detection:
        detection = _detection(model, data, camera, world_blocks, zone)
    item = {
        'tag': tag,
        'zone': [float(zone[0]), float(zone[1])],
        'camera_position': [float(v) for v in camera_position],
        'camera_lift': float(camera_lift),
        'visible_blocks': visible['visible_blocks'],
        'visible_pixels': visible['visible_pixels'],
        'min_visible_pixels': visible['min_visible_pixels'],
        'per_body_pixels': visible['per_body_pixels'],
        'detection': detection,
        'elapsed_s': round(time.time() - started, 3),
    }
    return item


def _candidate_grid(xs, ys, zs, lifts):
    return [
        ((float(x), float(y)), (float(x), float(y), float(z)), float(lift))
        for x in xs for y in ys for z in zs for lift in lifts
    ]


def _coarse_camera_search(zone, history):
    candidates = _candidate_grid(
        [-0.6, -0.4, -0.2, 0.0, 0.1],
        [-0.7, -0.45, -0.2, 0.05, 0.3, 0.6],
        [0.25, 0.4, 0.55],
        [0.05, 0.2, 0.35],
    )
    coarse = []
    for index, (camera_xy, camera_position, lift) in enumerate(candidates):
        try:
            item = _evaluate(zone, camera_position, lift, with_detection=False,
                             tag='coarse-%d' % index)
        except Exception as exc:  # noqa: BLE001 - 搜索过程记录坏候选并继续
            print('skip coarse %d: %s' % (index, exc), flush=True)
            continue
        coarse.append(item)
        if (index + 1) % 30 == 0:
            print('coarse camera %d/%d, best visible=%s' % (
                index + 1, len(candidates),
                max((entry['visible_blocks'], entry['visible_pixels']) for entry in coarse)),
                flush=True)
    history.extend(coarse)
    coarse.sort(key=lambda item: (item['visible_blocks'], item['min_visible_pixels'],
                                  item['visible_pixels']), reverse=True)
    finalists = coarse[:12]
    final = []
    for index, item in enumerate(finalists):
        refined = _evaluate(tuple(item['zone']), tuple(item['camera_position']),
                            item['camera_lift'], with_detection=True,
                            tag='coarse-detect-%d' % index)
        final.append(refined)
        history.append(refined)
    final.sort(key=_rank_key, reverse=True)
    return final[0] if final else None


def _refine_camera(best, history, tag_prefix):
    px, py, pz = best['camera_position']
    lift = best['camera_lift']
    zone = tuple(best['zone'])
    offsets = [-0.08, 0.0, 0.08]
    candidates = _candidate_grid(
        [px + dx for dx in offsets],
        [py + dy for dy in offsets],
        [pz + dz for dz in offsets],
        [lift + dl for dl in offsets],
    )
    coarse = []
    for index, (camera_xy, camera_position, candidate_lift) in enumerate(candidates):
        try:
            item = _evaluate(zone, camera_position, candidate_lift,
                             with_detection=False,
                             tag='%s-%d' % (tag_prefix, index))
        except Exception:
            continue
        coarse.append(item)
        history.append(item)
    coarse.sort(key=lambda item: (item['visible_blocks'], item['min_visible_pixels'],
                                  item['visible_pixels']), reverse=True)
    final = []
    for index, item in enumerate(coarse[:8]):
        refined = _evaluate(tuple(item['zone']), tuple(item['camera_position']),
                            item['camera_lift'], with_detection=True,
                            tag='%s-detect-%d' % (tag_prefix, index))
        final.append(refined)
        history.append(refined)
    candidates = [best] + final
    candidates.sort(key=_rank_key, reverse=True)
    return candidates[0]


def _search_zone(best, history):
    camera_position = tuple(best['camera_position'])
    lift = best['camera_lift']
    final = []
    for x in [0.55, 0.625, 0.70, 0.775, 0.85]:
        for y in [-0.15, 0.0, 0.15]:
            item = _evaluate((x, y), camera_position, lift, with_detection=True,
                             tag='zone-%.3f-%.3f' % (x, y))
            final.append(item)
            history.append(item)
    candidates = [best] + final
    candidates.sort(key=_rank_key, reverse=True)
    return candidates[0]


def main(argv=None):
    parser = argparse.ArgumentParser(description='搜索六轴近/远侧布局的 zone 与相机位姿')
    parser.add_argument('--report', default=str(ROOT / 'src' / 'view' / 'out' / 'stereo_layout_search.json'))
    args = parser.parse_args(argv)

    history = []
    zone = (0.75, 0.0)
    camera_position = (-0.15, -0.50, 0.35)
    lift = 0.20

    initial = _evaluate(zone, camera_position, lift, with_detection=True, tag='initial')
    history.append(initial)
    print('initial:', initial['detection'], flush=True)

    best = _coarse_camera_search(zone, history)
    print('best coarse camera:', best['camera_position'], best['camera_lift'],
          best['detection'], flush=True)

    for round_index in range(2):
        best = _refine_camera(best, history, 'camera-r%d' % round_index)
        print('camera round %d:' % round_index, best['camera_position'],
              best['camera_lift'], best['detection'], flush=True)
        best = _search_zone(best, history)
        print('zone round %d:' % round_index, best['zone'], best['detection'], flush=True)

    best = _refine_camera(best, history, 'camera-final')
    print('final:', best['zone'], best['camera_position'], best['camera_lift'],
          best['detection'], flush=True)

    payload = {
        'case': BASELINE_CASE[0],
        'best': best,
        'history': history,
    }
    report_path = Path(args.report)
    report_path.parent.mkdir(parents=True, exist_ok=True)
    report_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')
    print('report:', report_path)
    return 0


if __name__ == '__main__':
    sys.exit(main())