#!/usr/bin/env python3
"""比较 base_ff_hold 两轮 A/B 的四项指标，输出 Markdown 报告。

判据：位置峰值 / 位置 RMS / 姿态峰值 / 姿态 RMS 的相对改善都 >= 50% 才 PASS。
绝对值和相对改善都写进报告，避免「基线很小、改善百分比好看」的误读。
"""

import argparse
import json
import os
import sys

METRICS = [
    ("position_peak_m", "位置峰值", 1e3, "mm"),
    ("position_rms_m", "位置 RMS", 1e3, "mm"),
    ("orientation_peak_rad", "姿态峰值", 57.29577951308232, "deg"),
    ("orientation_rms_rad", "姿态 RMS", 57.29577951308232, "deg"),
]


def load(path):
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def compare(baseline_path, feedforward_path, output_path, threshold=0.5):
    baseline = load(baseline_path)
    feedforward = load(feedforward_path)

    rows = []
    passed = True
    for key, label, scale, unit in METRICS:
        base_value = float(baseline.get(key, 0.0)) * scale
        ff_value = float(feedforward.get(key, 0.0)) * scale
        improvement = (base_value - ff_value) / base_value if base_value > 0.0 else 0.0
        ok = improvement >= threshold
        passed = passed and ok
        rows.append((label, base_value, ff_value, improvement, unit, ok))

    gain0 = baseline.get("gain")
    gain1 = feedforward.get("gain")
    label0 = "基线 (gain=%.2f)" % gain0 if gain0 is not None else "基线 (gain=0)"
    label1 = "前馈 (gain=%.2f)" % gain1 if gain1 is not None else "前馈 (gain=1)"

    lines = [
        "# base_ff_hold A/B 验收报告",
        "",
        "- baseline: `%s`" % baseline_path,
        "- feedforward: `%s`" % feedforward_path,
        "- baseline run_id: `%s`，feedforward run_id: `%s`"
        % (baseline.get("run_id", "?"), feedforward.get("run_id", "?")),
        "- 判据: 四项相对改善均 >= %.0f%%" % (threshold * 100.0),
        "",
        "| 指标 | %s | %s | 相对改善 | 判定 |" % (label0, label1),
        "|---|---:|---:|---:|:---:|",
    ]
    for label, base_value, ff_value, improvement, unit, ok in rows:
        lines.append(
            "| %s | %.4f %s | %.4f %s | %.1f%% | %s |"
            % (label, base_value, unit, ff_value, unit, improvement * 100.0, "PASS" if ok else "FAIL")
        )

    lines += [
        "",
        "- **结论: %s**" % ("PASS" if passed else "FAIL"),
        "",
        "## 运行质量",
        "",
        "| 项目 | 基线 | 前馈 |",
        "|---|---:|---:|",
        "| 样本数 | %d | %d |" % (baseline.get("samples", 0), feedforward.get("samples", 0)),
        "| 基座状态有效率 | %.1f%% | %.1f%% |"
        % (100.0 * baseline.get("base_valid_ratio", 0.0), 100.0 * feedforward.get("base_valid_ratio", 0.0)),
        "| 前馈有效占比 | %.1f%% | %.1f%% |"
        % (100.0 * baseline.get("ff_active_ratio", 0.0), 100.0 * feedforward.get("ff_active_ratio", 0.0)),
        "| 基座加速度峰值 (m/s²) | %.3f | %.3f |"
        % (baseline.get("base_accel_peak_mps2", 0.0), feedforward.get("base_accel_peak_mps2", 0.0)),
    ]

    text = "\n".join(lines) + "\n"
    if output_path:
        os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
        with open(output_path, "w", encoding="utf-8") as handle:
            handle.write(text)
    print(text)
    return 0 if passed else 1


def main():
    parser = argparse.ArgumentParser(description="Compare base_ff_hold A/B summaries")
    parser.add_argument("--baseline", required=True, help="gain=0 的 summary json")
    parser.add_argument("--feedforward", required=True, help="gain=1 的 summary json")
    parser.add_argument("--output", default="", help="Markdown 报告路径")
    parser.add_argument("--threshold", type=float, default=0.5)
    args = parser.parse_args()
    sys.exit(compare(args.baseline, args.feedforward, args.output, args.threshold))


if __name__ == "__main__":
    main()
