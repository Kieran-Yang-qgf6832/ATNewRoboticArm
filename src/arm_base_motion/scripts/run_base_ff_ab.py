#!/usr/bin/env python3
"""跑 base_ff_hold 的成对 A/B：先用 gain=0，再用 gain=1，最后比较四项指标。

两轮固定：同一份 elastic MJCF（K/D/armature）、同一初始位形、同一梯形轨迹、
同一仿真时钟；唯一变量是 base_ff_gain。两轮产物分别落在
<output-root>/<run_id>/gain0 与 .../gain1，不允许后轮覆盖前轮。

建议用独立 ROS 域隔离其它仿真（尤其是 /clock 发布者）：
  ROS_DOMAIN_ID=42 ros2 run arm_base_motion run_base_ff_ab.py --output-root /tmp/base_ff_ab

注意：本脚本假设当前 shell 已经 source 过工作区 install/setup.bash。
"""

import argparse
import datetime
import json
import os
import subprocess
import sys

from compare_base_ff_ab import compare


def run_round(gain, output_dir, duration, timeout):
    round_id = ("gain%.2f" % gain).replace(".", "p")
    os.makedirs(output_dir, exist_ok=True)
    log_path = os.path.join(output_dir, "launch.log")
    command = [
        "ros2",
        "launch",
        "arm_base_motion",
        "base_ff_ab.launch.py",
        "gain:=%.6f" % gain,
        "run_id:=" + round_id,
        "output_dir:=" + output_dir,
        "duration:=%.3f" % duration,
        "headless:=true",
        "show_rviz:=false",
    ]
    print("[base_ff_ab] round gain=%.1f -> %s" % (gain, output_dir))
    with open(log_path, "w", encoding="utf-8") as handle:
        try:
            result = subprocess.run(command, stdout=handle, stderr=subprocess.STDOUT, timeout=timeout)
        except subprocess.TimeoutExpired:
            print("[base_ff_ab] round gain=%.1f timed out after %.0f s; see %s" % (gain, timeout, log_path))
            return None
    if result.returncode != 0:
        # launch 的返回码在 Shutdown 路径上可能非 0；以产物是否存在为准。
        print("[base_ff_ab] round gain=%.1f launch exit=%d（以 summary 是否存在为准）" % (gain, result.returncode))

    summary_path = os.path.join(output_dir, "ab_%s.json" % round_id)
    if not os.path.isfile(summary_path):
        print("[base_ff_ab] missing summary: " + summary_path)
        return None
    with open(summary_path, "r", encoding="utf-8") as handle:
        summary = json.load(handle)
    print(
        "[base_ff_ab] gain=%.1f: pos peak %.4f mm, pos rms %.4f mm, ori peak %.4f deg, ori rms %.4f deg"
        % (
            gain,
            summary["position_peak_m"] * 1e3,
            summary["position_rms_m"] * 1e3,
            summary["orientation_peak_rad"] * 57.29577951308232,
            summary["orientation_rms_rad"] * 57.29577951308232,
        )
    )
    return summary_path


def main():
    parser = argparse.ArgumentParser(description="Run the paired base_ff_hold A/B")
    parser.add_argument("--output-root", default=os.path.join(os.getcwd(), "base_ff_ab"))
    parser.add_argument("--gain0", type=float, default=0.0)
    parser.add_argument("--gain1", type=float, default=1.0)
    parser.add_argument("--duration", type=float, default=26.0)
    parser.add_argument("--timeout", type=float, default=240.0, help="per-round wall timeout")
    parser.add_argument("--run-id", default="")
    args = parser.parse_args()

    run_id = args.run_id or datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    root = os.path.join(os.path.abspath(args.output_root), run_id)
    print("[base_ff_ab] run_id=%s root=%s" % (run_id, root))

    baseline = run_round(args.gain0, os.path.join(root, "gain0"), args.duration, args.timeout)
    feedforward = run_round(args.gain1, os.path.join(root, "gain1"), args.duration, args.timeout)
    if baseline is None or feedforward is None:
        print("[base_ff_ab] 至少一轮没有产出 summary，无法比较")
        return 2

    report_path = os.path.join(root, "report.md")
    return compare(baseline, feedforward, report_path, 0.5)


if __name__ == "__main__":
    sys.exit(main())
