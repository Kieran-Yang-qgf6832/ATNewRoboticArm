#!/usr/bin/env python3
"""把 5D 双目场景验收 JSON 汇总成 Markdown。"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
MODEL_DIR = ROOT / 'src' / 'arm_model' / 'model'


def _fmt_mm(value):
    return '-' if value is None else '%.1f mm' % (1000.0 * value)


def _fmt_deg(value):
    return '-' if value is None else '%.1f°' % value


def main(argv=None):
    parser = argparse.ArgumentParser(description='汇总双目 5D 验收报告')
    parser.add_argument('--json', default=str(ROOT / 'src' / 'view' / 'out' / 'stereo_scenes_report_5d.json'))
    parser.add_argument('--md', default=str(ROOT / 'src' / 'view' / 'out' / 'stereo_scenes_report_5d.md'))
    args = parser.parse_args(argv)

    reports = json.loads(Path(args.json).read_text(encoding='utf-8'))
    by_case = {item['case']: item for item in reports}
    baseline_truth = json.loads(
        (MODEL_DIR / 'stereo_truth' / 'scene_vision_stereo.json').read_text(encoding='utf-8'))
    camera = baseline_truth['camera']
    zone = baseline_truth['zone_center']

    lines = [
        '# 六轴交接区近/远侧场景与 5D 抓取验收',
        '',
        '## 场景与相机参数',
        '',
        '- 交接区中心：`(%.3f, %.3f)`，机械臂 `base_link` 固定在原点。' % (zone[0], zone[1]),
        '- 相机光心：`(%.3f, %.3f, %.3f)`，注视 `(%.3f, %.3f, 0.20)`，基线 6 cm、800×462、fovy 90°。'
        % (camera['position'][0], camera['position'][1], camera['position'][2],
           zone[0], zone[1]),
        '- 布局：4+2 每侧一个大地块柱（2 层）+ 一个天空块；天空块独立成堆、最多 2 层；'
        '其余 case 保持块数，按每柱最多 3 层自动分柱并均分到近/远两侧。',
        '- 验收：离线识别 + 5D tool_axis IK（位置 ≤5 mm、工具轴 ≤5°）+ MuJoCo 连杆碰撞；'
        'link1~link5 必须避开目标块自身，只允许 link6 工具接触；'
        'baseline 近侧全部物块必须通过，其余 case 如实报告。',
        '',
        '## 10 场景结果',
        '',
        '| case | 召回 | 位置均值 | yaw 均值 | 近侧 5D | 视觉判据 | 结论 |',
        '| --- | ---: | ---: | ---: | ---: | --- | --- |',
    ]

    for report in sorted(reports, key=lambda item: item['case']):
        detection = report['detection']
        near = [item for item in report['grasp'] if item['near']]
        grasp_count = sum(item['graspable'] for item in near)
        detection_ok = bool(
            detection['recall'] >= 0.90
            and detection['position_mean_m'] is not None
            and detection['position_mean_m'] <= 0.02
            and detection['yaw_mean_deg'] is not None
            and detection['yaw_mean_deg'] <= 10.0)
        grasp_ok = bool(report.get('grasp_passed', False))
        if not detection_ok:
            conclusion = 'FAIL（视觉+抓取）' if not grasp_ok else 'FAIL（视觉）'
        elif not grasp_ok:
            conclusion = '视觉 PASS / 抓取 FAIL'
        else:
            conclusion = 'PASS'
        lines.append('| %s | %.0f%% | %s | %s | %d/%d | %s | %s |' % (
            report['case'],
            100.0 * detection['recall'],
            _fmt_mm(detection['position_mean_m']),
            _fmt_deg(detection['yaw_mean_deg']),
            grasp_count, len(near),
            'PASS' if detection_ok else 'FAIL',
            conclusion))

    baseline = by_case['baseline']
    lines.extend([
        '',
        '## baseline 近侧逐块抓取',
        '',
        '| 物块 | 抓取面 | 面内偏移 | 位置残差 | 工具轴残差 | 目标块间隙 | 其它块间隙 | 结果 |',
        '| --- | --- | --- | ---: | ---: | ---: | ---: | --- |',
    ])
    for item in baseline['grasp']:
        if not item['near']:
            continue
        best = item['best'] or {}
        stats = item.get('stats', {})
        reason = []
        if stats.get('target_collision'):
            reason.append('目标块碰撞 %d' % stats['target_collision'])
        if stats.get('robot_collision'):
            reason.append('其它块碰撞 %d' % stats['robot_collision'])
        if stats.get('ik_fail') and not best:
            reason.append('IK 失败 %d' % stats['ik_fail'])
        if stats.get('lift_fail'):
            reason.append('抬升失败 %d' % stats['lift_fail'])

        def _distance_text(value):
            if value is None:
                return '-'
            if value >= 0.0999:
                return '≥100 mm'
            return '%.1f mm' % (1000.0 * value)

        lines.append('| %s | %s | %s | %s | %s | %s | %s | %s |' % (
            item['name'],
            best.get('face', '-'),
            best.get('offset_fraction', '-'),
            '-' if best.get('position_error_m') is None else '%.2f mm' % (1000.0 * best['position_error_m']),
            '-' if best.get('axis_error_deg') is None else '%.2f°' % best['axis_error_deg'],
            _distance_text(best.get('robot_target_min_distance_m')),
            _distance_text(best.get('robot_block_min_distance_m')),
            'PASS' if best.get('lift_ok') else ('FAIL（%s）' % '；'.join(reason) if reason else 'FAIL')))

    lines.extend([
        '',
        '> 下层块按柱自顶向下验收：计算下层块时，同柱上方块视为已移除；其余柱仍参与碰撞。',

        '',
        '## 失败与限制',
        '',
        '- baseline 近侧 0/3：IK 位置可达，但 link3~link5 与目标块穿插 0.09~0.19 m；5D 首版漏检目标块导致过误判。',
        '- `mid 6+3`：识别召回 78%，主要受三层柱/密集堆叠遮挡；近侧 5D 0/5。',
        '- `many 10+5`：识别召回 53%，近侧 5D 0/8；两柱+天空块在 1 m 交接区内过密。',
        '- `sky_edge`：识别召回 71%，天空块贴边导致红蓝半块可见比例失衡；近侧 5D 0/4。',
        '- 任务层 `handover_grasp_probe` 复现近侧抓块阻塞：接近段 joint3 残差约 0.19 rad，抓取段轨迹被忽略并退出 1。',
        '- baseline 远侧柱/天空块 5D IK 失败（位置可达但姿态/碰撞不满足），本轮硬门槛只要求近侧。',
        '- 自碰撞沿用 MJCF 的 `<contact><exclude>` 配置，不作为硬判据；连杆与物块碰撞用 MuJoCo 几何距离检查。',
        '- ROS baseline 复核：天空块顶面 5.02mm / 0° PASS；大块可见面 FAIL，原因是 `check_sim_vision` 面标签与检测器“最正对相机面”不一致（观测箱心 3.65mm、边长正确）。',
        '- 离线矩阵仍为主验收链路；ROS 大块面标签问题属于检查工具残留，不影响离线识别与 5D 抓取结论。',
        '',
        '## 复现命令',
        '',
        '```bash',
        'python3 src/view/scripts/generate_stereo_scenes.py --out-dir src/arm_model/model',
        'python3 src/view/scripts/check_stereo_scenes.py \\',
        '  --report src/view/out/stereo_scenes_report_5d.json',
        'python3 src/view/scripts/summarize_stereo_report.py',
        '```',
    ])

    output_path = Path(args.md)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text('\n'.join(lines) + '\n', encoding='utf-8')
    print('markdown:', output_path)
    return 0


if __name__ == '__main__':
    sys.exit(main())