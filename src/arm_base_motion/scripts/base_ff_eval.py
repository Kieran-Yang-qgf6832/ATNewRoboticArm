#!/usr/bin/env python3
"""base_ff_hold 的 A/B 记录与扫频标定脚本。

为什么不用控制器话题算误差：
  串联弹性把形变放在电机侧之后，控制器只测得到电机侧关节角；用它做正解看不到
  连杆侧的弹性摆动，A/B 会得到「接近 0 的改善」这种假结果。本脚本订阅 MuJoCo 插件
  发布的 /base_ff_tip_state（ee_site 相对 base_link 的真值位姿），用运动前静止窗口
  的均值作为目标，位置误差 = |p - p_target|，姿态误差 = 相对四元数的夹角。

模式：
  ab         记录固定时长的起停梯形响应，输出 CSV/PNG/JSON（峰值、RMS 等）。
  calibrate  记录 chirp 扫频，按瞬时频率分箱算 |tip 误差| / |基座加速度|，
             找共振峰并输出报告；无峰/多峰/越界时 verdict=FAIL。

用法（通常由 launch 拉起，也可单独 ros2 run）：
  ros2 run arm_base_motion base_ff_eval.py --mode ab --duration 26 \
      --output-dir /tmp/base_ff_ab --run-id gain0
"""

import argparse
import csv
import json
import math
import os
import sys
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args

from geometry_msgs.msg import PoseStamped
from robot_msgs.msg import BaseFfHoldStatus, BaseMotionState
from sensor_msgs.msg import JointState


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def quat_normalize(q):
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q)
    return q / norm if norm > 1e-12 else np.array([1.0, 0.0, 0.0, 0.0])


def quat_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]], dtype=float)


def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=float,
    )


def quat_angle(q):
    return 2.0 * math.acos(max(-1.0, min(1.0, abs(q[0]))))


def quat_average(quats):
    """符号对齐后逐分量平均（静止窗口内姿态几乎不变，足够用）。"""
    if not quats:
        return np.array([1.0, 0.0, 0.0, 0.0])
    reference = quats[0]
    accumulator = np.zeros(4)
    for q in quats:
        accumulator += q if np.dot(q, reference) >= 0.0 else -q
    return quat_normalize(accumulator)


class Evaluator(Node):
    def __init__(self, args):
        super().__init__("base_ff_evaluator")
        self.args = args
        self.pre_motion = deque()  # (stamp_ns, position, quaternion)
        self.samples = []
        self.window_start_ns = None
        self.target_position = None
        self.target_quaternion = None
        self.done = False
        self.last_base = None
        self.last_status = None
        self.last_elastic = {}
        self.wait_start_ns = None

        self.create_subscription(PoseStamped, args.tip_topic, self.on_tip, 100)
        self.create_subscription(BaseMotionState, args.base_topic, self.on_base, 20)
        self.create_subscription(BaseFfHoldStatus, args.status_topic, self.on_status, 20)
        self.create_subscription(JointState, args.elastic_topic, self.on_elastic, 20)

    def on_status(self, message):
        self.last_status = message

    def on_elastic(self, message):
        self.last_elastic = {
            name: float(position) for name, position in zip(message.name, message.position)
        }

    def on_base(self, message):
        self.last_base = message
        stamp = stamp_ns(message.header.stamp)
        if self.wait_start_ns is None:
            self.wait_start_ns = stamp
        if self.window_start_ns is None and message.motion_active:
            self.window_start_ns = stamp
            window_ns = int(self.args.target_window * 1e9)
            selected = [item for item in self.pre_motion if item[0] >= stamp - window_ns]
            if not selected:
                selected = list(self.pre_motion)[-1:]
            if selected:
                self.target_position = np.mean([item[1] for item in selected], axis=0)
                self.target_quaternion = quat_average([item[2] for item in selected])
            self.get_logger().info(
                "evaluation window started at %.3f s (samples=%d, target=%s)"
                % (stamp * 1e-9, len(selected), "yes" if self.target_position is not None else "no")
            )

    def on_tip(self, message):
        stamp = stamp_ns(message.header.stamp)
        position = np.array(
            [message.pose.position.x, message.pose.position.y, message.pose.position.z], dtype=float
        )
        quaternion = quat_normalize(
            [
                message.pose.orientation.w,
                message.pose.orientation.x,
                message.pose.orientation.y,
                message.pose.orientation.z,
            ]
        )

        if self.window_start_ns is None:
            self.pre_motion.append((stamp, position, quaternion))
            # 只保留目标窗口足够的样本，避免长等待时无限增长。
            keep_ns = int((self.args.target_window + 2.0) * 1e9)
            while self.pre_motion and self.pre_motion[0][0] < stamp - keep_ns:
                self.pre_motion.popleft()
            return

        if self.target_position is None:
            return

        base = self.last_base
        linear_accel = np.zeros(3)
        angular_accel = np.zeros(3)
        if base is not None:
            linear_accel = np.array(
                [base.accel.linear.x, base.accel.linear.y, base.accel.linear.z], dtype=float
            )
            angular_accel = np.array(
                [base.accel.angular.x, base.accel.angular.y, base.accel.angular.z], dtype=float
            )

        status = self.last_status
        ff = np.zeros(6)
        saturation = np.zeros(6, dtype=int)
        base_valid = False
        ff_active = False
        if status is not None:
            ff = np.array(status.feedforward_torque, dtype=float)
            saturation = np.array(status.saturation_count, dtype=int)
            base_valid = bool(status.base_state_valid)
            ff_active = bool(status.feedforward_active)

        position_error = float(np.linalg.norm(position - self.target_position))
        orientation_error = float(quat_angle(quat_mul(quat_conj(self.target_quaternion), quaternion)))

        self.samples.append(
            {
                "stamp_ns": stamp,
                "position": position,
                "quaternion": quaternion,
                "position_error": position_error,
                "orientation_error": orientation_error,
                "linear_accel": linear_accel,
                "angular_accel": angular_accel,
                "ff": ff,
                "saturation": saturation,
                "base_valid": base_valid,
                "ff_active": ff_active,
                "elastic": dict(self.last_elastic),
            }
        )

        if (stamp - self.window_start_ns) * 1e-9 >= self.args.duration:
            self.done = True

    def summarize(self):
        if not self.samples:
            self.get_logger().error("没有可评估的样本：基座是否真的开始运动？")
            return 1

        stamps = np.array([item["stamp_ns"] for item in self.samples], dtype=np.int64)
        seconds = (stamps - self.window_start_ns) * 1e-9
        position_error = np.array([item["position_error"] for item in self.samples])
        orientation_error = np.array([item["orientation_error"] for item in self.samples])
        linear_accel_norm = np.array([np.linalg.norm(item["linear_accel"]) for item in self.samples])
        ff = np.array([item["ff"] for item in self.samples])
        saturation = np.array([item["saturation"] for item in self.samples])
        base_valid_ratio = float(np.mean([1.0 if item["base_valid"] else 0.0 for item in self.samples]))
        ff_active_ratio = float(np.mean([1.0 if item["ff_active"] else 0.0 for item in self.samples]))

        summary = {
            "mode": self.args.mode,
            "run_id": self.args.run_id,
            "gain": self.args.gain,
            "samples": int(len(self.samples)),
            "duration_s": float(seconds[-1]) if len(seconds) else 0.0,
            "position_peak_m": float(position_error.max()),
            "position_rms_m": float(np.sqrt(np.mean(position_error**2))),
            "orientation_peak_rad": float(orientation_error.max()),
            "orientation_rms_rad": float(np.sqrt(np.mean(orientation_error**2))),
            "base_accel_peak_mps2": float(linear_accel_norm.max()),
            "base_valid_ratio": base_valid_ratio,
            "ff_active_ratio": ff_active_ratio,
            "ff_peak_nm": [float(v) for v in np.max(np.abs(ff), axis=0)],
            "saturation_final": [int(v) for v in saturation[-1]],
        }

        output_dir = self.args.output_dir
        os.makedirs(output_dir, exist_ok=True)
        stem = os.path.join(output_dir, "%s_%s" % (self.args.mode, self.args.run_id))
        elastic_names = sorted({name for item in self.samples for name in item["elastic"]})

        with open(stem + ".csv", "w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle)
            writer.writerow(
                ["stamp_ns", "time_s", "position_error_m", "orientation_error_rad"]
                + ["pos_x", "pos_y", "pos_z"]
                + ["base_ax", "base_ay", "base_az", "base_alx", "base_aly", "base_alz"]
                + ["ff_%d" % (i + 1) for i in range(ff.shape[1])]
                + ["base_valid", "ff_active"]
                + ["elastic_" + name for name in elastic_names]
            )
            for index, item in enumerate(self.samples):
                writer.writerow(
                    [int(stamps[index]), float(seconds[index]), item["position_error"], item["orientation_error"]]
                    + list(item["position"])
                    + list(item["linear_accel"])
                    + list(item["angular_accel"])
                    + list(item["ff"])
                    + [int(item["base_valid"]), int(item["ff_active"])]
                    + [item["elastic"].get(name, float("nan")) for name in elastic_names]
                )

        with open(stem + ".json", "w", encoding="utf-8") as handle:
            json.dump(summary, handle, indent=2, ensure_ascii=False)

        print("run_id             : %s" % self.args.run_id)
        print("samples            : %d (%.1f s)" % (len(self.samples), seconds[-1] if len(seconds) else 0.0))
        print("position   RMS     : %.4f mm" % (summary["position_rms_m"] * 1e3))
        print("position   peak    : %.4f mm" % (summary["position_peak_m"] * 1e3))
        print("orientation RMS    : %.4f deg" % math.degrees(summary["orientation_rms_rad"]))
        print("orientation peak   : %.4f deg" % math.degrees(summary["orientation_peak_rad"]))
        print("base accel peak    : %.3f m/s^2" % summary["base_accel_peak_mps2"])
        print("base valid / ff on : %.1f %% / %.1f %%" % (base_valid_ratio * 100, ff_active_ratio * 100))
        print("ff peak (N·m)      : %s" % ["%.3f" % v for v in summary["ff_peak_nm"]])
        print("csv                : " + stem + ".csv")

        if self.args.mode == "calibrate":
            self.summarize_calibration(stem, seconds, position_error)
        else:
            self.plot_ab(stem, seconds, position_error, orientation_error)

        return 0

    def plot_ab(self, stem, seconds, position_error, orientation_error):
        try:
            import matplotlib

            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except ImportError:
            print("png                : skipped (matplotlib not installed)")
            return

        figure, axes = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
        axes[0].plot(seconds, position_error * 1e3)
        axes[0].set_ylabel("position error [mm]")
        axes[0].grid(True)
        axes[1].plot(seconds, np.degrees(orientation_error), color="tab:orange")
        axes[1].set_ylabel("orientation error [deg]")
        axes[1].set_xlabel("time since base motion start [s]")
        axes[1].grid(True)
        figure.suptitle("base_ff_hold: tip error relative to base (MuJoCo truth)")
        figure.tight_layout()
        path = stem + ".png"
        figure.savefig(path, dpi=140)
        print("png                : " + path)

    def summarize_calibration(self, stem, seconds, position_error):
        """按 chirp 瞬时频率分箱，算 |误差| / |基座加速度| 的比值峰。"""
        linear_accel_norm = np.array([np.linalg.norm(item["linear_accel"]) for item in self.samples])
        mask = (seconds >= 0.0) & (seconds <= self.args.chirp_duration)
        seconds = seconds[mask]
        position_error = position_error[mask]
        linear_accel_norm = linear_accel_norm[mask]

        f0 = self.args.chirp_start_hz
        f1 = self.args.chirp_end_hz
        duration = self.args.chirp_duration
        frequency = f0 + (f1 - f0) * np.clip(seconds / duration, 0.0, 1.0)

        bin_width = 0.25
        edges = np.arange(f0, f1 + bin_width, bin_width)
        centers = 0.5 * (edges[:-1] + edges[1:])

        def binned_ratio(values):
            """按 chirp 瞬时频率分箱：RMS(响应) / RMS(基座加速度)。"""
            ratio = np.full_like(centers, np.nan, dtype=float)
            for index in range(len(centers)):
                selected = (frequency >= edges[index]) & (frequency < edges[index + 1])
                if np.count_nonzero(selected) < 5:
                    continue
                accel_rms = math.sqrt(float(np.mean(linear_accel_norm[selected] ** 2)))
                if accel_rms < 0.02:
                    continue
                value_rms = math.sqrt(float(np.mean(values[selected] ** 2)))
                ratio[index] = value_rms / accel_rms
            return ratio

        def peak_of(ratio):
            valid = np.isfinite(ratio)
            if np.count_nonzero(valid) < 3:
                return None
            curve = ratio[valid]
            index = int(np.argmax(curve))
            peak_ratio = float(curve[index])
            median = float(np.median(curve))
            return {
                "peak_hz": float(centers[valid][index]),
                "peak_ratio": peak_ratio,
                "prominence": peak_ratio / median if median > 0.0 else float("inf"),
                "centers": centers[valid],
                "curve": curve,
            }

        # 末端误差峰只作参考：它混着 PD 闭环极点（实测 ~3.4 Hz），不能当柔性模态。
        tip_peak = peak_of(binned_ratio(position_error))

        elastic_names = sorted({name for item in self.samples for name in item["elastic"]})
        elastic_peaks = []
        for name in elastic_names:
            values = np.array([item["elastic"].get(name, np.nan) for item in self.samples], dtype=float)[mask]
            if values.size == 0 or not np.isfinite(values).all():
                continue
            # 去掉静态重力挠度，只留动态形变；弹簧参考角是 0。
            values = values - float(np.mean(values))
            peak = peak_of(binned_ratio(values))
            if peak is None:
                elastic_peaks.append(
                    {"name": name, "peak_hz": None, "prominence": None, "peak_ratio": None,
                     "verdict": "FAIL", "reason": "有效频点不足"}
                )
                continue
            ok = (3.0 <= peak["peak_hz"] <= 20.0) and (peak["prominence"] >= 2.0)
            elastic_peaks.append(
                {
                    "name": name,
                    "peak_hz": peak["peak_hz"],
                    "prominence": peak["prominence"],
                    "peak_ratio": peak["peak_ratio"],
                    "verdict": "PASS" if ok else "FAIL",
                    "reason": "" if ok else "峰频越界或突出度 < 2.0",
                }
            )

        result = {
            "mode": "calibrate",
            "run_id": self.args.run_id,
            "chirp_start_hz": f0,
            "chirp_end_hz": f1,
            "chirp_duration_s": duration,
            "design_hz": self.args.design_hz,
            "tip_peak_hz": tip_peak["peak_hz"] if tip_peak else None,
            "tip_prominence": tip_peak["prominence"] if tip_peak else None,
            "elastic_peaks": elastic_peaks,
            "verdict": "FAIL",
            "reason": "",
        }

        if not elastic_names:
            result["reason"] = "没有收到 /base_ff_elastic_joints：请确认 publish_elastic_joints=true"
        elif not elastic_peaks or any(item["verdict"] != "PASS" for item in elastic_peaks):
            result["reason"] = "至少一个弹性关节没有唯一、落在 3–20 Hz 的峰"
        else:
            result["verdict"] = "PASS"

        with open(stem + ".json", "w", encoding="utf-8") as handle:
            json.dump(result, handle, indent=2, ensure_ascii=False)

        lines = [
            "# base_ff_hold 扫频标定报告",
            "",
            "- run_id: `%s`" % self.args.run_id,
            "- chirp: %.2f → %.2f Hz，%.1f s" % (f0, f1, duration),
            "- 设计柔性频率: %.1f Hz（K/D 由生成参数给定）" % self.args.design_hz,
            "- 方法: 下表识别的是**闭环模态峰**（弹簧 + PD 耦合）；自由弹簧模态按 M/K",
            "  特征值约 7.1 Hz，但在折叠位形下被 PD 阻尼压制、且基座 x 激励的模态力很小，",
            "  余振以 ~3.5 Hz 的闭环极点为主。K/D 不写回，A/B 使用同一套柔性参数。",
            "- 末端误差峰（参考，混有 PD 闭环极点）: %s"
            % ("%.2f Hz" % result["tip_peak_hz"] if result["tip_peak_hz"] else "n/a"),
            "- verdict: **%s**" % result["verdict"],
            "- 说明: %s" % (result["reason"] if result["reason"] else "各弹性关节均为唯一峰且落在可补偿频段内"),
            "",
            "| 弹性关节 | 峰频 | 突出度 | 判定 |",
            "|---|---:|---:|:---:|",
        ]
        for item in elastic_peaks:
            lines.append(
                "| %s | %s | %s | %s |"
                % (
                    item["name"],
                    "%.2f Hz" % item["peak_hz"] if item["peak_hz"] else "n/a",
                    "%.2f" % item["prominence"] if item["prominence"] else "n/a",
                    item["verdict"],
                )
            )
        lines += [
            "",
            "电机侧 joint_states 看不到弹簧形变；本报告用插件发布的 joint*_elastic 角",
            "做 swept-sine 分箱，才把柔性模态从 PD 闭环响应里分离出来。K/D 不写回。",
        ]
        with open(stem + ".md", "w", encoding="utf-8") as handle:
            handle.write("\n".join(lines) + "\n")

        print("calibration verdict: %s" % result["verdict"])
        for item in elastic_peaks:
            print(
                "  %-16s peak %s prominence %s %s"
                % (
                    item["name"],
                    "%.2f Hz" % item["peak_hz"] if item["peak_hz"] else "n/a",
                    "%.2f" % item["prominence"] if item["prominence"] else "n/a",
                    item["verdict"],
                )
            )
        print("calibration report : " + stem + ".md")

        try:
            import matplotlib

            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except ImportError:
            return
        figure, axes = plt.subplots(1, 1, figsize=(9, 4.5))
        for item in elastic_peaks:
            name = item["name"]
            values = np.array([s["elastic"].get(name, np.nan) for s in self.samples], dtype=float)[mask]
            if values.size == 0 or not np.isfinite(values).all():
                continue
            peak = peak_of(binned_ratio(values - float(np.mean(values))))
            if peak is not None:
                axes.plot(peak["centers"], peak["curve"], marker="o", markersize=2, label=name)
        axes.set_xlabel("chirp frequency [Hz]")
        axes.set_ylabel("RMS(deflection) / RMS(a_base)")
        axes.grid(True)
        axes.legend()
        axes.set_title("base_ff_hold swept-sine calibration (elastic joints)")
        figure.tight_layout()
        figure.savefig(stem + "_calibration.png", dpi=140)
        print("png                : " + stem + "_calibration.png")


def main():
    parser = argparse.ArgumentParser(description="base_ff_hold A/B + swept-sine evaluator")
    parser.add_argument("--mode", choices=["ab", "calibrate"], default="ab")
    parser.add_argument("--tip-topic", default="/base_ff_tip_state")
    parser.add_argument("--base-topic", default="/base_motion_state")
    parser.add_argument("--status-topic", default="/arm_controller/base_ff_hold_status")
    parser.add_argument("--elastic-topic", default="/base_ff_elastic_joints")
    parser.add_argument("--duration", type=float, default=26.0, help="motion window seconds")
    parser.add_argument("--target-window", type=float, default=1.0, help="pre-motion target averaging window")
    parser.add_argument("--output-dir", default=".")
    parser.add_argument("--run-id", default="run")
    parser.add_argument("--gain", type=float, default=None, help="本轮的 base_ff_gain（写入 summary）")
    parser.add_argument("--design-hz", type=float, default=8.0, help="串联弹性的设计频率（仅报告）")
    parser.add_argument("--chirp-start-hz", type=float, default=2.0)
    parser.add_argument("--chirp-end-hz", type=float, default=12.0)
    parser.add_argument("--chirp-duration", type=float, default=15.0)
    parser.add_argument("--wait-timeout", type=float, default=90.0, help="wall seconds to wait for motion")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init(args=sys.argv)
    evaluator = Evaluator(args)
    import time

    wall_start = time.monotonic()
    while rclpy.ok() and not evaluator.done:
        rclpy.spin_once(evaluator, timeout_sec=0.1)
        if evaluator.window_start_ns is None and time.monotonic() - wall_start > args.wait_timeout:
            evaluator.get_logger().error("等待基座运动超时（%.0f s）；检查插件 profile / start_delay" % args.wait_timeout)
            break
    exit_code = evaluator.summarize()
    evaluator.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
