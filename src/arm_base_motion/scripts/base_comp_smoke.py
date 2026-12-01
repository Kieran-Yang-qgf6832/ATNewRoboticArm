#!/usr/bin/env python3
"""cart_traj 基座位姿补偿的集成冒烟。

它不评判补偿效果（那是 A/B 三段对比的事），只回答一个接线问题：
**补偿到底有没有真的生效**。

流程：
  1. 等 TF base_link→link6 可用，读出当前末端位姿（这就是轨迹首点，避免起步跳变）；
  2. 等 /arm_controller/state 变成 cart_traj；
  3. 发一条 3 s、抬升 3 cm 的两点直线轨迹；
  4. 采样 /arm_controller/cart_traj_status，检查：
     - comp_enabled（参数是否读进来）
     - comp_active（锚点是否建立、补偿是否真的在跑）
     - base_state_valid / 通道号（出口是否切到 motion）
     - world_hold_active（轨迹结束后是否进入 world 保持子相）

用法（先起 base_comp_sim.launch.py）：
  ros2 run arm_base_motion base_comp_smoke.py
退出码 0 = 全部通过。
"""

import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from robot_msgs.msg import BaseMotionState, CartTrajCmd, CartTrajStatus, Vector
from robot_contracts import PARAMS, TOPICS
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

FULL_POSE = 0
RISE = 0.03          # 轨迹终点相对起点的 z 抬升（m）
DURATION = 3.0       # 轨迹总时长（s）
SETTLE_AFTER = 6.0   # 轨迹结束后再观察多久（s）：起停梯形有 3 s 停顿，窗口太短会整段落在静止段


def quaternion_to_rotation_vector(x, y, z, w):
    """四元数 → 旋转向量；角度归一到 [0, π]，与 Default6DofTaskSpaceMapping 一致。"""
    w = max(-1.0, min(1.0, float(w)))
    angle = 2.0 * math.acos(w)
    norm = math.sqrt(max(1e-12, 1.0 - w * w))
    if angle < 1e-9:
        return np.zeros(3)
    axis = np.array([x, y, z], dtype=float) / norm
    if angle > math.pi:
        angle = 2.0 * math.pi - angle
        axis = -axis
    return angle * axis


class Smoke(Node):
    def __init__(self):
        super().__init__('base_comp_smoke', parameter_overrides=[])
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.pub = self.create_publisher(CartTrajCmd, TOPICS['arm_cart_traj'], 10)
        self.state_msg = None
        # /arm_controller/state 是 transient_local 且只在状态变化时发布：
        # 用默认的 volatile 订阅会错过订阅之前的那一次，永远等不到。
        state_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.state_sub = self.create_subscription(String, TOPICS['controller_state_absolute'], self._on_state, state_qos)
        self.statuses = []
        self.status_sub = self.create_subscription(
            CartTrajStatus, TOPICS['cart_traj_status_absolute'], self._on_status, 50)
        self.motion_active = False
        self.base_sub = self.create_subscription(
            BaseMotionState, TOPICS['base_motion_state_absolute'], self._on_base, 10)

    def _on_state(self, msg):
        self.state_msg = msg.data

    def _on_status(self, msg):
        self.statuses.append(msg)

    def _on_base(self, msg):
        self.motion_active = bool(msg.motion_active)

    def wait_for_base_motion(self, timeout_s=60.0):
        """等插件开始跑基座轨迹：梯形只在有限时间窗内运动，错过就只能等到下一次启动。"""
        self.get_logger().info('等待基座轨迹启动（motion_active）…')
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.motion_active:
                return True
        return False

    def wait_for_tf(self, timeout_s=120.0):
        # 用墙钟而不是仿真时钟：/clock 还没起来时 now() 恒为 0，仿真时间做 deadline 会死等。
        self.get_logger().info('等待 TF base_link→link6 …')
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                tf = self.tf_buffer.lookup_transform(PARAMS['base_frame'], PARAMS['ee_frame'], Time())
                return tf.transform
            except Exception:
                continue
        return None

    def wait_for_state(self, name, timeout_s=120.0):
        self.get_logger().info('等待 /arm_controller/state == %s …' % name)
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.state_msg == name:
                return True
        return False

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def publish_trajectory(self, start_pose):
        rv = quaternion_to_rotation_vector(
            start_pose.orientation.x, start_pose.orientation.y, start_pose.orientation.z, start_pose.orientation.w)

        def make(pos, vel, acc):
            vector = Vector()
            vector.pos = [float(v) for v in pos]
            vector.vel = [float(v) for v in vel]
            vector.acc = [float(v) for v in acc]
            return vector

        p0 = [start_pose.position.x, start_pose.position.y, start_pose.position.z]
        p1 = [p0[0], p0[1], p0[2] + RISE]
        zero3 = [0.0, 0.0, 0.0]

        cmd = CartTrajCmd()
        cmd.mode = FULL_POSE
        cmd.seconds = [0.0, DURATION]
        cmd.position = [make(p0 + list(rv), zero3 + zero3, zero3 + zero3),
                        make(p1 + list(rv), zero3 + zero3, zero3 + zero3)]
        cmd.position_pass_tolerance = 0.0

        for _ in range(5):
            self.pub.publish(cmd)
            self.spin_for(0.2)
        self.get_logger().info('已下发直线轨迹：z +%.3f m / %.1f s' % (RISE, DURATION))


def main():
    rclpy.init()
    node = Smoke()
    failures = []

    def check(name, ok, detail=''):
        print('  [%s] %-34s %s' % ('PASS' if ok else 'FAIL', name, detail))
        if not ok:
            failures.append(name)

    try:
        tf = node.wait_for_tf()
        if tf is None:
            print('  [FAIL] 等不到 TF base_link→link6（仿真是否已启动？）')
            return 1
        start = Pose()
        start.position.x = float(tf.translation.x)
        start.position.y = float(tf.translation.y)
        start.position.z = float(tf.translation.z)
        start.orientation.x = float(tf.rotation.x)
        start.orientation.y = float(tf.rotation.y)
        start.orientation.z = float(tf.rotation.z)
        start.orientation.w = float(tf.rotation.w)

        if not node.wait_for_state('cart_traj', timeout_s=180.0):
            print('  [FAIL] 控制器没有进入 cart_traj（当前 %r）' % node.state_msg)
            return 1

        node.spin_for(1.0)
        if not node.wait_for_base_motion():
            print('  [WARN] 基座轨迹未启动（motion_active 一直为 false），前馈相关检查将跳过')
        node.publish_trajectory(start)
        node.spin_for(DURATION + SETTLE_AFTER)

        statuses = node.statuses
        if not statuses:
            print('  [FAIL] 没收到 /arm_controller/cart_traj_status')
            return 1

        comp_enabled = all(s.comp_enabled for s in statuses)
        comp_active_seen = any(s.comp_active for s in statuses)
        base_valid_seen = any(s.base_state_valid for s in statuses)
        motion_channel_seen = any(s.base_ff_channel == 2 for s in statuses)
        # 前馈只在基座加速时非零；起停梯形里有大量静止段，直接看「整个窗口有没有非零」
        # 会随采样相位随机失败。这里只统计「基座确实在加速」的那些帧。
        excited = [s for s in statuses if s.base_linear_accel_norm > 0.3]
        ff_nonzero = any(any(abs(v) > 1e-6 for v in s.feedforward_torque) for s in excited)
        ff_skipped = not excited
        hold_seen = any(s.world_hold_active for s in statuses)
        frozen_seen = any(s.world_hold_frozen for s in statuses)

        print('\n采样 %d 帧；最后一帧：comp_enabled=%s comp_active=%s hold=%s frozen=%s channel=%d age=%.1f ms'
              % (len(statuses), statuses[-1].comp_enabled, statuses[-1].comp_active,
                 statuses[-1].world_hold_active, statuses[-1].world_hold_frozen,
                 statuses[-1].base_ff_channel, statuses[-1].base_state_age_ms))

        check('comp_enabled（参数已读入）', comp_enabled)
        check('comp_active（锚点已建立且补偿在跑）', comp_active_seen)
        check('base_state_valid（基座样本可用）', base_valid_seen)
        check('base_ff_channel == 2（运动态通道）', motion_channel_seen)
        if ff_skipped:
            check('feedforward_torque 非零（跳过：窗口内基座未加速）', True,
                  'max|a|=%.3f m/s^2' % max(s.base_linear_accel_norm for s in statuses))
        else:
            check('feedforward_torque 非零（基座加速帧）', ff_nonzero,
                  '激励帧 %d/%d' % (len(excited), len(statuses)))
        check('world_hold_active（轨迹结束后保持）', hold_seen)
        check('未进入冻结', not frozen_seen, '（若基座话题断流会置位）')
        check('IK 无累计失败', int(statuses[-1].ik_failure_count) == 0,
              'count=%d' % int(statuses[-1].ik_failure_count))

    except ExternalShutdownException:
        print('\n仿真侧被关闭（外部 shutdown），冒烟中止。')
        return 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if failures:
        print('\n%d 项检查失败：%s' % (len(failures), ', '.join(failures)))
        return 1
    print('\n冒烟全部通过。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
