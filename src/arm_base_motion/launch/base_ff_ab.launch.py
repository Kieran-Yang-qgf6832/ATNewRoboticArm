"""base_ff_hold 的 A/B 单轮入口：起停梯形 + 真值记录 + 评测节点。

一轮只跑一个 base_ff_gain；两轮由 run_base_ff_ab.py 串起来。评测节点退出后
本 launch 关闭，便于脚本判定「这一轮结束了」。

用法：
  ros2 launch arm_base_motion base_ff_ab.launch.py gain:=0.0 run_id:=gain0 \
      output_dir:=/tmp/base_ff_ab/gain0 headless:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    LogInfo,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arm_base_motion_share = get_package_share_directory("arm_base_motion")

    args = [
        DeclareLaunchArgument("gain", default_value="1.0"),
        DeclareLaunchArgument("run_id", default_value="gain"),
        DeclareLaunchArgument("output_dir", default_value=os.path.join(os.getcwd(), "base_ff_ab")),
        DeclareLaunchArgument("duration", default_value="26.0"),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("show_rviz", default_value="false"),
        DeclareLaunchArgument("switch_hold_after", default_value="15.0"),
        DeclareLaunchArgument(
            "controller_overlay",
            default_value=os.path.join(arm_base_motion_share, "config", "base_ff_overlay.yaml"),
        ),
        DeclareLaunchArgument("elastic_joints", default_value="joint2,joint3,joint4"),
        DeclareLaunchArgument("elastic_stiffness", default_value="1260,790,20"),
        DeclareLaunchArgument("elastic_damping", default_value="7.5,4.7,0.12"),
        DeclareLaunchArgument("elastic_armature", default_value="0.10,0.063,0.0016"),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(arm_base_motion_share, "launch", "base_ff_sim.launch.py")),
        launch_arguments={
            "gain": LaunchConfiguration("gain"),
            "controller_overlay": LaunchConfiguration("controller_overlay"),
            "headless": LaunchConfiguration("headless"),
            "show_rviz": LaunchConfiguration("show_rviz"),
            "record_bag": "false",
            "switch_hold_after": LaunchConfiguration("switch_hold_after"),
            "elastic_joints": LaunchConfiguration("elastic_joints"),
            "elastic_stiffness": LaunchConfiguration("elastic_stiffness"),
            "elastic_damping": LaunchConfiguration("elastic_damping"),
            "elastic_armature": LaunchConfiguration("elastic_armature"),
        }.items(),
    )

    evaluator = Node(
        package="arm_base_motion",
        executable="base_ff_eval.py",
        output="screen",
        parameters=[{"use_sim_time": True}],
        arguments=[
            "--mode",
            "ab",
            "--duration",
            LaunchConfiguration("duration"),
            "--run-id",
            LaunchConfiguration("run_id"),
            "--output-dir",
            LaunchConfiguration("output_dir"),
            "--gain",
            LaunchConfiguration("gain"),
        ],
    )

    # 评测节点写完 CSV/PNG 后关闭整条 launch；MuJoCo 进程先退出也会触发 Shutdown。
    shutdown_on_eval = RegisterEventHandler(
        OnProcessExit(
            target_action=evaluator,
            on_exit=[
                LogInfo(msg="[base_ff_ab] evaluator finished, shutting down the simulation"),
                EmitEvent(event=Shutdown(reason="base_ff_eval finished")),
            ],
        )
    )

    return LaunchDescription(args + [sim, evaluator, shutdown_on_eval])
