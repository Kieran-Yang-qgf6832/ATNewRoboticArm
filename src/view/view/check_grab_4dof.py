#!/usr/bin/env python3
"""4dof 视觉抓块验收：读动态红箱的最终世界位姿，核对是否落在目标点附近。

配合 arm_task_vision_sim.launch.py（arm_type:=4dof，加载
ros2_controller_vision_4dof.yaml 以启用 FreeJointStatePublisherPlugin）使用。
视觉检测本身由 check_sim_vision 验收；本脚本只判「吸住并搬动」的结果。

用法（在仿真跑完 box_move_demo 之后）：
    ros2 run view check_grab_4dof --ros-args \
        -p expected_xy:=[-0.3,0.01] -p tolerance:=0.05

释放点在空中 z≈0.425，箱子随后自由落体到地面 z≈0.175，因此只判 x/y
（吸附失败时箱子仍停在 x=0.35，能区分）。收到第一帧 free_joint_states
后取 red_box 的位置；若 5 s 内无数据则 FAIL。
退出码：0 = 落点 x/y 误差在容差内；1 = 超时 / 找不到 red_box / 超差。
"""

from __future__ import annotations

import math
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from mujoco_ros2_control_msgs.msg import FreeJointStateArray


class GrabCheck(Node):

    def __init__(self):
        super().__init__('check_grab_4dof')
        # FreeJointStatePublisherPlugin 挂在 mujoco_plugins.box_state_publisher
        # 子命名空间下，话题实际是 /box_state_publisher/free_joint_states。
        self.declare_parameter('topic', '/box_state_publisher/free_joint_states')
        self.declare_parameter('body_name', 'red_box')
        self.declare_parameter('expected_xy', [-0.3, 0.01])
        self.declare_parameter('tolerance', 0.05)
        self.declare_parameter('timeout', 5.0)

        self._body = str(self.get_parameter('body_name').value)
        expected = self.get_parameter('expected_xy').value
        if len(expected) != 2:
            raise ValueError('expected_xy 必须恰好 2 个数 [x,y]')
        self._expected = tuple(float(v) for v in expected)
        self._tol = float(self.get_parameter('tolerance').value)
        self._timeout = float(self.get_parameter('timeout').value)
        self._result = None

        topic = str(self.get_parameter('topic').value)
        self.create_subscription(FreeJointStateArray, topic, self._on_states, 10)
        self.get_logger().info(
            '等待 %s 的位姿（topic=%s，期望=%s，容差=%.3f m，超时=%.1f s）'
            % (self._body, topic, self._expected, self._tol, self._timeout))

    def _on_states(self, msg: FreeJointStateArray) -> None:
        if self._result is not None:
            return
        for entry in msg.free_joints:
            if entry.name != self._body:
                continue
            p = entry.pose.pose.position
            actual = (p.x, p.y, p.z)
            error = math.hypot(p.x - self._expected[0], p.y - self._expected[1])
            self._result = (actual, error)
            break

    def spin_until_result(self) -> bool:
        deadline = self.get_clock().now().nanoseconds + int(self._timeout * 1e9)
        while rclpy.ok() and self._result is None:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.get_clock().now().nanoseconds > deadline:
                break
        if self._result is None:
            self.get_logger().error('超时：未收到 %s 的位姿' % self._body)
            return False
        actual, error = self._result
        self.get_logger().info('实测位置 = (%.4f, %.4f, %.4f)，x/y 误差 = %.4f m'
                               % (*actual, error))
        if error <= self._tol:
            self.get_logger().info('PASS：箱子落在目标点附近（<= %.3f m）' % self._tol)
            return True
        self.get_logger().error('FAIL：箱子落点误差 %.4f m > %.3f m' % (error, self._tol))
        return False


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = GrabCheck()
        ok = node.spin_until_result()
        return 0 if ok else 1
    except (ValueError, ExternalShutdownException) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
