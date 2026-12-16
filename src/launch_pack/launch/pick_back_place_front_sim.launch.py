"""
@file pick_back_place_front_sim.launch.py
@brief 六轴“后抓前放”场景：仿真 + 相机 TF + usb_stereo 检测（不启动任务）

固定配置：
  arm_type=6dof，URDF=robotic_arm_sim_pregrasp.urdf（joint5 ±1.2），
  MJCF=scene_vision_stereo_pick_back_place_front.xml，
  controller_overlay=ros2_controller_vision_pick_back_place_front_6dof.yaml，
  detector=usb_stereo，big_face_mode=layered。

用法：
    ros2 launch launch_pack pick_back_place_front_sim.launch.py
    # 需要 MuJoCo 窗口 / 检测预览：
    ros2 launch launch_pack pick_back_place_front_sim.launch.py \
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
    view_share = get_package_share_directory("view")

    scene = os.path.join(
        arm_model_share, "model", "scene_vision_stereo_pick_back_place_front.xml")
    urdf = os.path.join(
        arm_model_share, "model", "robotic_arm_sim_pregrasp.urdf")
    controller_overlay = os.path.join(
        launch_pack_share, "config",
        "ros2_controller_vision_pick_back_place_front_6dof.yaml")
    controller_launch = os.path.join(
        launch_pack_share, "launch", "arm_controller_test_sim.launch.py")
    view_launch = os.path.join(view_share, "launch", "view_sim.launch.py")

    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="是否关掉 MuJoCo 自带 UI 窗口；默认 false",
    )
    show_rviz_arg = DeclareLaunchArgument(
        "show_rviz",
        default_value="false",
        description="是否启动 RViz2；默认 false",
    )
    vision_display_arg = DeclareLaunchArgument(
        "vision_display",
        default_value="false",
        description="是否打开 usb_stereo 的 OpenCV 预览窗口；默认 false",
    )
    record_bag_arg = DeclareLaunchArgument(
        "record_bag",
        default_value="false",
        description="是否录制 /joint_states 与 /arm_controller/joint_command；默认 false",
    )
    bag_dir_arg = DeclareLaunchArgument(
        "bag_dir",
        default_value="",
        description="rosbag 输出根目录；空 = <项目根>/.ros/ros2bags",
    )

    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(controller_launch),
        launch_arguments={
            "arm_type": "6dof",
            "urdf_path": urdf,
            "mujoco_model": scene,
            "controller_overlay": controller_overlay,
            "headless": LaunchConfiguration("headless"),
            "show_rviz": LaunchConfiguration("show_rviz"),
            "record_bag": LaunchConfiguration("record_bag"),
            "bag_dir": LaunchConfiguration("bag_dir"),
        }.items(),
    )

    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(view_launch),
        launch_arguments={
            "scene_path": scene,
            "detector": "usb_stereo",
            "big_face_mode": "layered",
            "display": LaunchConfiguration("vision_display"),
        }.items(),
    )

    return LaunchDescription([
        headless_arg,
        show_rviz_arg,
        vision_display_arg,
        record_bag_arg,
        bag_dir_arg,
        simulation,
        vision,
    ])