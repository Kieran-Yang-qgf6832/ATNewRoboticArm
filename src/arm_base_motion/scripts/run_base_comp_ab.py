#!/usr/bin/env python3
"""三段 A/B：运动态基座前馈与世界锚定的效果对比。

三段唯一变量是开关：

| 段 | base_ff_motion_enable | base_comp_enable | 预期 |
|---|---|---|---|
| A | false | false | 末端随车体走（世界误差 ≈ 基座行程） |
| B | true  | false | 只剩力矩前馈，世界误差仍然大，但抖动耦合更小 |
| C | true  | true  | world 目标保持，世界误差应为毫米级 |

场景：`cart_traj` 下发一条**静止保持**轨迹（首末点同一位姿），基座同时跑起停梯形。
判断「末端目标位置是否保持不变」，最直接的就是看末端在 world 里的漂移量——静止轨迹
把「轨迹跟踪」这一项消掉，剩下的就是补偿本身的贡献。

指标（窗口跳过进入后的 0.5 s，避开 D22 的速度阶跃）：
- world 系末端位置/姿态偏差的峰值与 RMS（相对窗口起点）
- 2–12 Hz 频带 RMS（防止补偿把高频抖坏）
- 基座行程（太小说明基座没动，样本无效）

用法（当前 shell 需已 source 工作区 install/setup.bash）：
  ROS_DOMAIN_ID=43 ros2 run arm_base_motion run_base_comp_ab.py --output-root /tmp/base_comp_ab
"""

import argparse
import csv
import datetime
import json
import math
import os
import re
import signal
import subprocess
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from robot_msgs.msg import BaseMotionState, CartTrajCmd, Vector
from robot_contracts import PARAMS, TOPICS
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

STAGES = [
    ("A_off", False, False),
    ("B_ff_only", True, False),
    ("C_ff_and_comp", True, True),
]

HOLD_SECONDS = 4.0      # 下发的静止保持轨迹时长
SETTLE_SKIP = 0.5       # 窗口起点跳过的时间（速度阶跃）
WINDOW_SECONDS = 9.0    # 采样窗口
BAND_HZ = (2.0, 12.0)   # 关注的抖动频带


def quaternion_to_rotation_vector(x, y, z, w):
    w = max(-1.0, min(1.0, float(w)))
    angle = 2.0 * math.acos(w)
    norm = math.sqrt(max(1e-12, 1.0 - w * w))
    if angle < 1e-9:
        return [0.0, 0.0, 0.0]
    axis = np.array([x, y, z], dtype=float) / norm
    if angle > math.pi:
        angle = 2.0 * math.pi - angle
        axis = -axis
    return list(angle * axis)


def quaternion_angle(qa, qb):
    """两个四元数之间的最小夹角（rad）。"""
    dot = abs(sum(a * b for a, b in zip(qa, qb)))
    return 2.0 * math.acos(max(-1.0, min(1.0, dot)))


class Probe(Node):
    def __init__(self):
        super().__init__('base_comp_ab', parameter_overrides=[])
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(CartTrajCmd, TOPICS['arm_cart_traj'], 10)

        state_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state = None
        self.create_subscription(String, TOPICS['controller_state_absolute'], self._on_state, state_qos)

        self.base_pose = None
        self.base_origin = None
        self.create_subscription(BaseMotionState, TOPICS['base_motion_state_absolute'], self._on_base, 10)

    def _on_state(self, msg):
        self.state = msg.data

    def _on_base(self, msg):
        self.base_pose = msg.pose

    def spin_for(self, seconds):
        deadline = self.get_clock().now().nanoseconds() + int(seconds * 1e9)
        # 用墙钟兜底：/clock 未到时仿真时间不前进，纯仿真时钟会死等。
        import time as _time
        wall_deadline = _time.monotonic() + seconds * 2.0 + 5.0
        while rclpy.ok() and self.get_clock().now().nanoseconds() < deadline and _time.monotonic() < wall_deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, predicate, timeout_s, what):
        import time as _time
        deadline = _time.monotonic() + timeout_s
        while rclpy.ok() and _time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return True
        print('  [WARN] 等待超时：%s' % what)
        return False

    def world_tip(self):
        try:
            tf = self.tf_buffer.lookup_transform('world', PARAMS['ee_frame'], Time())
        except Exception:
            return None
        t = tf.transform.translation
        r = tf.transform.rotation
        return [t.x, t.y, t.z], [r.x, r.y, r.z, r.w]

    def publish_hold(self):
        tip = self.world_tip()
        if tip is None:
            return None
        start = self.lookup_base_tip()
        if start is None:
            return None
        pos, quat = start
        rv = quaternion_to_rotation_vector(*quat)
        zero6 = [0.0] * 6  # 6 维任务空间：线速度/角速度、线加速度/角加速度

        def make(p):
            v = Vector()
            v.pos = [float(x) for x in p]
            v.vel = list(zero6)
            v.acc = list(zero6)
            return v

        cmd = CartTrajCmd()
        cmd.mode = 0
        cmd.seconds = [0.0, HOLD_SECONDS]
        point = list(pos) + list(rv)
        cmd.position = [make(point), make(point)]
        cmd.position_pass_tolerance = 0.0
        # 等发现完成再发：控制器订阅是每段新起的，太早发布会直接丢包，
        # 表现为「轨迹没被接收、状态一直停着」，但日志里什么都不会报。
        import time as _time
        deadline = _time.monotonic() + 10.0
        while _time.monotonic() < deadline and self.pub.get_subscription_count() == 0:
            rclpy.spin_once(self, timeout_sec=0.05)
        print('  [probe] 发布静止保持轨迹，已匹配订阅者 %d' % self.pub.get_subscription_count())
        for _ in range(5):
            self.pub.publish(cmd)
            _time.sleep(0.2)
            rclpy.spin_once(self, timeout_sec=0.05)
        return pos, quat

    def lookup_base_tip(self):
        """末端位姿（基座系），与控制器规划用的参考系一致。"""
        try:
            tf = self.tf_buffer.lookup_transform(PARAMS['base_frame'], PARAMS['ee_frame'], Time())
        except Exception:
            return None
        t = tf.transform.translation
        r = tf.transform.rotation
        return [t.x, t.y, t.z], [r.x, r.y, r.z, r.w]


def measure_stage(probe, window_seconds):
    """跑一段：等状态、发静止保持轨迹、采样 world 末端与世界基座位姿。"""
    if not probe.wait_until(lambda: probe.state == 'cart_traj', 180.0, '/arm_controller/state == cart_traj'):
        return None
    if not probe.wait_until(lambda: probe.lookup_base_tip() is not None, 30.0, 'TF base_link→link6'):
        return None
    if probe.publish_hold() is None:
        print('  [FAIL] 无法读取末端位姿（TF 不可用）')
        return None

    import time as _time
    start = _time.monotonic()
    while _time.monotonic() - start < SETTLE_SKIP:
        rclpy.spin_once(probe, timeout_sec=0.02)

    samples = []
    start = _time.monotonic()
    while _time.monotonic() - start < window_seconds and rclpy.ok():
        rclpy.spin_once(probe, timeout_sec=0.02)
        tip = probe.world_tip()
        if tip is None or probe.base_pose is None:
            continue
        p, q = tip
        bp = probe.base_pose.position
        t = _time.monotonic() - start
        samples.append((t, p, q, [bp.x, bp.y, bp.z]))
    return samples


def summarize(samples):
    if not samples:
        return None
    p0 = samples[0][1]
    q0 = samples[0][2]
    b0 = samples[0][3]

    pos_err, ori_err, base_travel = [], [], []
    for _, p, q, b in samples:
        pos_err.append(math.sqrt(sum((p[i] - p0[i]) ** 2 for i in range(3))))
        ori_err.append(quaternion_angle(q, q0))
        base_travel.append(math.sqrt(sum((b[i] - b0[i]) ** 2 for i in range(3))))

    n = len(pos_err)
    dt = samples[-1][0] / max(1, n - 1) if samples[-1][0] > 0 else 0.0

    # 2–12 Hz 带内 RMS：先去掉均值，再做单边谱积分。
    band_rms = 0.0
    if n > 16 and dt > 0.0:
        signal = np.asarray(pos_err) - np.mean(pos_err)
        spectrum = np.fft.rfft(signal * np.hanning(n))
        freqs = np.fft.rfftfreq(n, dt)
        mask = (freqs >= BAND_HZ[0]) & (freqs <= BAND_HZ[1])
        if np.any(mask):
            band_rms = float(np.sqrt(np.sum(np.abs(spectrum[mask]) ** 2) * 2.0) / n)

    return {
        'samples': n,
        'position_peak_m': max(pos_err),
        'position_rms_m': float(np.sqrt(np.mean(np.square(pos_err)))),
        'orientation_peak_rad': max(ori_err),
        'orientation_rms_rad': float(np.sqrt(np.mean(np.square(ori_err)))),
        'band_rms_2_12hz_m': band_rms,
        'base_travel_m': max(base_travel),
        'duration_s': samples[-1][0],
    }


def write_overlay(source, target, ff_enable, comp_enable):
    with open(source, 'r', encoding='utf-8') as handle:
        text = handle.read()
    for key, value in (('base_ff_motion_enable', ff_enable), ('base_comp_enable', comp_enable)):
        pattern = r'(?m)^(\s*)%s:.*$' % key
        text, count = re.subn(pattern, r'\g<1>%s: %s' % (key, 'true' if value else 'false'), text)
        if count != 1:
            raise RuntimeError('expected exactly one %s line in %s (got %d)' % (key, source, count))
    with open(target, 'w', encoding='utf-8') as handle:
        handle.write(text)


def run_stage(name, overlay_path, output_dir, log_path, timeout):
    print('[base_comp_ab] stage %s' % name)
    os.makedirs(output_dir, exist_ok=True)
    command = [
        'ros2', 'launch', 'arm_base_motion', 'base_comp_sim.launch.py',
        'headless:=true', 'show_rviz:=false',
        'controller_overlay:=' + overlay_path,
        'switch_to_state:=cart_traj', 'switch_after:=16.0',
    ]
    with open(log_path, 'w', encoding='utf-8') as handle:
        proc = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    # 每段都新建探针：TF 缓冲与仿真时钟是绑定的，跨段复用会把上一段（时间戳更大）
    # 的变换当成「最新」留着，新一段的消息全被判成 TF_OLD_DATA 丢掉，读数直接冻住。
    probe = Probe()
    try:
        samples = measure_stage(probe, WINDOW_SECONDS)
        summary = summarize(samples) if samples else None
        if samples:
            csv_path = os.path.join(output_dir, 'world_error_%s.csv' % name)
            with open(csv_path, 'w', newline='', encoding='utf-8') as handle:
                writer = csv.writer(handle)
                writer.writerow(['t_s', 'x', 'y', 'z', 'base_x', 'base_y', 'base_z'])
                for row in samples:
                    writer.writerow([row[0]] + list(row[1]) + list(row[3]))
        return summary
    finally:
        probe.destroy_node()
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=15.0)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        # 等端口/话题彻底消失，避免下一段抢同名 controller_manager。
        import time as _time
        _time.sleep(8.0)


def write_report(output_dir, results):
    base = results.get('A_off')
    lines = ['# 运动态基座前馈 A/B 报告', '',
             '- 时间：%s' % datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S'),
             '- 场景：cart_traj 静止保持 %.1f s，基座起停梯形；窗口跳过前 %.1f s，采样 %.1f s'
             % (HOLD_SECONDS, SETTLE_SKIP, WINDOW_SECONDS), '',
             '| 段 | 位置峰值 (mm) | 位置 RMS (mm) | 姿态峰值 (deg) | 2–12 Hz RMS (mm) | 基座行程 (mm) |',
             '|---|---:|---:|---:|---:|---:|']
    for name, _, _ in STAGES:
        s = results.get(name)
        if s is None:
            lines.append('| %s | — | — | — | — | — |' % name)
            continue
        lines.append('| %s | %.3f | %.3f | %.3f | %.3f | %.1f |' % (
            name, s['position_peak_m'] * 1e3, s['position_rms_m'] * 1e3,
            s['orientation_peak_rad'] * 57.29577951308232, s['band_rms_2_12hz_m'] * 1e3,
            s['base_travel_m'] * 1e3))
    lines.append('')

    if base is not None and results.get('C_ff_and_comp') is not None:
        c = results['C_ff_and_comp']
        improvement = 0.0
        if base['position_peak_m'] > 1e-9:
            improvement = 1.0 - c['position_peak_m'] / base['position_peak_m']
        band_ok = c['band_rms_2_12hz_m'] <= base['band_rms_2_12hz_m'] * 1.05
        verdict = 'PASS' if (improvement >= 0.5 and band_ok) else 'FAIL'
        lines += [
            '## 判定', '',
            '- 位置峰值改善：%.1f%%（门槛 ≥ 50%%）' % (improvement * 100.0),
            '- 2–12 Hz 带内：%s（C 段 %.3f mm vs A 段 %.3f mm，允许 5%% 波动）'
            % ('未恶化' if band_ok else '恶化', c['band_rms_2_12hz_m'] * 1e3, base['band_rms_2_12hz_m'] * 1e3),
            '- 结论：**%s**' % verdict, '',
            '> 姿态偏差单独看：C 段 %.3f°。位置已收敛但姿态明显偏大时，先查 joint5/6 的 kp/kd'
            % (c['orientation_peak_rad'] * 57.29577951308232),
            '> （默认 joint6 kp=1、kd=0.05，姿态刚度很低），而不是先怀疑补偿公式。', '',
            '> 注：本 runner 只用梯形起停，扫频（chirp）频带对比需把 profile 换成 chirp 后重跑；',
            '> 基座行程 < 20 mm 的段视为无效样本。', '',
        ]

    path = os.path.join(output_dir, 'report.md')
    with open(path, 'w', encoding='utf-8') as handle:
        handle.write('\n'.join(lines))
    print('[base_comp_ab] report: ' + path)
    return path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-root', default='/tmp/base_comp_ab')
    parser.add_argument('--overlay', default=None, help='基础 overlay；默认用安装目录里的 base_comp_overlay.yaml')
    parser.add_argument('--stage-timeout', type=float, default=180.0)
    parser.add_argument('--stages', default='', help='只跑指定段（逗号分隔，如 C_ff_and_comp）')
    args = parser.parse_args()
    wanted = {s.strip() for s in args.stages.split(',') if s.strip()}

    from ament_index_python.packages import get_package_share_directory
    overlay_source = args.overlay or os.path.join(
        get_package_share_directory('arm_base_motion'), 'config', 'base_comp_overlay.yaml')

    run_id = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    output_root = os.path.join(args.output_root, run_id)
    os.makedirs(output_root, exist_ok=True)
    print('[base_comp_ab] output: ' + output_root)

    rclpy.init()
    results = {}
    try:
        for name, ff_enable, comp_enable in STAGES:
            if wanted and name not in wanted:
                continue
            overlay_path = os.path.join(output_root, 'overlay_%s.yaml' % name)
            write_overlay(overlay_source, overlay_path, ff_enable, comp_enable)

            summary = run_stage(name, overlay_path, output_root,
                                os.path.join(output_root, 'launch_%s.log' % name), args.stage_timeout)
            if summary is None:
                print('[base_comp_ab] stage %s: no data' % name)
                results[name] = None
                continue
            if summary['base_travel_m'] < 0.02:
                print('[base_comp_ab] stage %s: 基座行程 %.1f mm，样本无效'
                      % (name, summary['base_travel_m'] * 1e3))
            print('[base_comp_ab] %s: pos peak %.3f mm, rms %.3f mm, band %.3f mm, base %.1f mm'
                  % (name, summary['position_peak_m'] * 1e3, summary['position_rms_m'] * 1e3,
                     summary['band_rms_2_12hz_m'] * 1e3, summary['base_travel_m'] * 1e3))
            results[name] = summary
    finally:
        if rclpy.ok():
            rclpy.shutdown()

    with open(os.path.join(output_root, 'summary.json'), 'w', encoding='utf-8') as handle:
        json.dump({k: v for k, v in results.items()}, handle, indent=2, ensure_ascii=False)
    write_report(output_root, results)
    return 0


if __name__ == '__main__':
    sys.exit(main())
