"""
@file handover_pregrasp_sim.launch.py
@brief 自动 box_pregrasp 仿真验收一条龙：joint5 ±1.2 + wide 双目场景 + task_runner

仅用于 `handover_box_pregrasp` 的仿真验收：
- 固定 arm_type=6dof、task_sequence=handover_box_pregrasp；
- URDF=robotic_arm_sim_pregrasp.urdf，MJCF=scene_vision_stereo_pregrasp.xml；
- joint5 放宽到 ±1.2。near-side frontal 目标的 10 cm 外侧点需要 joint5 ≈ 0.997，
  wide ±0.8 与实机/标准模型都不可达；本入口只验证算法，不代表实机可行。

用法：
    ros2 launch launch_pack handover_pregrasp_sim.launch.py
    # 需要 UI / 预览时：
    ros2 launch launch_pack handover_pregrasp_sim.launch.py \
        headless:=false vision_display:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    arm_model_share = get_package_share_directory("arm_model")
    launch_pack_share = get_package_share_directory("launch_pack")
    tasks_share = get_package_share_directory("tasks")

    vision_launch = os.path.join(
        launch_pack_share, "launch", "arm_task_vision_sim.launch.py")
    pregrasp_urdf = os.path.join(
        arm_model_share, "model", "robotic_arm_sim_pregrasp.urdf")
    pregrasp_scene = os.path.join(
        arm_model_share, "model", "scene_vision_stereo_pregrasp.xml")
    tasks_config = os.path.join(tasks_share, "config", "tasks.yaml")
    controller_overlay = os.path.join(
        launch_pack_share, "config", "ros2_controller_overlay_none.yaml")

    headless_arg = DeclareLaunchArgument(
        "headless", default_value="true",
        description="是否关掉 MuJoCo 自带 UI 窗口；默认 true")
    show_rviz_arg = DeclareLaunchArgument(
        "show_rviz", default_value="false",
        description="是否启动 RViz2；默认 false")
    vision_display_arg = DeclareLaunchArgument(
        "vision_display", default_value="false",
        description="是否打开检测节点的 OpenCV 预览窗口；默认 false")
    exit_when_idle_arg = DeclareLaunchArgument(
        "exit_when_idle", default_value="true",
        description="序列结束后 task_runner 是否退出并关闭整个仿真")
    record_bag_arg = DeclareLaunchArgument(
        "record_bag", default_value="false",
        description="是否录制 /joint_states 与 /arm_controller/joint_command")
    bag_dir_arg = DeclareLaunchArgument(
        "bag_dir", default_value="",
        description="rosbag 输出根目录；空 = <项目根>/.ros/ros2bags")
    task_sequence_arg = DeclareLaunchArgument(
        "task_sequence", default_value="handover_box_pregrasp",
        description="任务序列；默认自动 pregrasp 验收")

    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(vision_launch),
        launch_arguments={
            "arm_type": "6dof",
            "task_sequence": LaunchConfiguration("task_sequence"),
            "tasks_config": tasks_config,
            "urdf_path": pregrasp_urdf,
            "tool_axis": "minus_z",
            "mujoco_model": pregrasp_scene,
            "controller_overlay": controller_overlay,
            "detector": "usb_stereo",
            "target_face_mode": "frontal",
            "headless": LaunchConfiguration("headless"),
            "show_rviz": LaunchConfiguration("show_rviz"),
            "vision_display": LaunchConfiguration("vision_display"),
            "exit_when_idle": LaunchConfiguration("exit_when_idle"),
            "record_bag": LaunchConfiguration("record_bag"),
            "bag_dir": LaunchConfiguration("bag_dir"),
        }.items(),
    )

    return LaunchDescription([
        headless_arg,
        show_rviz_arg,
        vision_display_arg,
        exit_when_idle_arg,
        record_bag_arg,
        bag_dir_arg,
        task_sequence_arg,
        vision,
    ])