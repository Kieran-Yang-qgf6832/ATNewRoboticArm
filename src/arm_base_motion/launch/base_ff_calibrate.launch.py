"""base_ff_hold 的单次扫频标定：chirp 激励 + 真值记录 + 峰识别报告。

控制器停在 idel 保持折叠位形（switch_hold_after 设成很大，不切 base_ff_hold），
基座按 base_ff_calibrate_overlay.yaml 做 2 → 12 Hz 的 x 向 chirp。评测节点按
chirp 瞬时频率分箱算 |tip 误差| / |基座加速度|，找共振峰并出报告。

用法：
  ros2 launch arm_base_motion base_ff_calibrate.launch.py \
      output_dir:=/tmp/base_ff_calib run_id:=calib0 headless:=true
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
        DeclareLaunchArgument("run_id", default_value="calib"),
        DeclareLaunchArgument("output_dir", default_value=os.path.join(os.getcwd(), "base_ff_calib")),
        DeclareLaunchArgument("duration", default_value="18.0"),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("chirp_start_hz", default_value="2.0"),
        DeclareLaunchArgument("chirp_end_hz", default_value="12.0"),
        DeclareLaunchArgument("chirp_duration", default_value="15.0"),
        DeclareLaunchArgument(
            "controller_overlay",
            default_value=os.path.join(arm_base_motion_share, "config", "base_ff_calibrate_overlay.yaml"),
        ),
        DeclareLaunchArgument("elastic_joints", default_value="joint2,joint3,joint4"),
        DeclareLaunchArgument("elastic_stiffness", default_value="1260,790,20"),
        DeclareLaunchArgument("elastic_damping", default_value="7.5,4.7,0.12"),
        DeclareLaunchArgument("elastic_armature", default_value="0.10,0.063,0.0016"),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(arm_base_motion_share, "launch", "base_ff_sim.launch.py")),
        launch_arguments={
            "gain": "0.0",
            "controller_overlay": LaunchConfiguration("controller_overlay"),
            "headless": LaunchConfiguration("headless"),
            "show_rviz": "false",
            "record_bag": "false",
            # 标定不需要 base_ff_hold；给一个足够大的值等价于「不切」。
            "switch_hold_after": "100000.0",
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
            "calibrate",
            "--duration",
            LaunchConfiguration("duration"),
            "--run-id",
            LaunchConfiguration("run_id"),
            "--output-dir",
            LaunchConfiguration("output_dir"),
            "--chirp-start-hz",
            LaunchConfiguration("chirp_start_hz"),
            "--chirp-end-hz",
            LaunchConfiguration("chirp_end_hz"),
            "--chirp-duration",
            LaunchConfiguration("chirp_duration"),
        ],
    )

    shutdown_on_eval = RegisterEventHandler(
        OnProcessExit(
            target_action=evaluator,
            on_exit=[
                LogInfo(msg="[base_ff_calibrate] evaluator finished, shutting down the simulation"),
                EmitEvent(event=Shutdown(reason="base_ff_eval calibration finished")),
            ],
        )
    )

    return LaunchDescription(args + [sim, evaluator, shutdown_on_eval])
