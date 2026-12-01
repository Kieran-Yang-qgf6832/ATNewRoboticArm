"""基座运动补偿 / 末端惯性空间保持 的一键仿真（六轴与四轴共用）。

流程（全部由本文件编排）：
  1. 用 generate_float_mjcf.py 从 arm_type 对应的固定基座模型生成浮动基座 MJCF（/tmp）；
  2. 复用 launch_pack 的 arm_controller_test_sim.launch.py 起 MuJoCo + 控制器链，
     传入生成的场景与对应臂型的 overlay，并打开 floating_base 分支
     （URDF 去掉 world 固定关节，base_link 成为 TF 根）；
  3. 起 base_motion_tf_node，订阅基座状态话题补上 world→base_link 动态 TF；
  4. TimerAction 在 switch_hold_after 秒把控制器从 reset 切到 inertial_hold；
  5. 基座插件按 start_delay（overlay YAML 里的 12 s）开始跑轨迹。

臂型（arm_type）：
  - 6dof（默认）：保持完整 6 维位姿，overlay=config/inertial_hold_overlay.yaml；
  - 4dof       ：保持 [x, y, z, q4]（q4 = joint4 关节角），模型取 model_4dof，
                 overlay=config/inertial_hold_overlay_4dof.yaml，reset 位形为 ready。

用法：
    ros2 launch arm_base_motion inertial_hold_sim.launch.py
    ros2 launch arm_base_motion inertial_hold_sim.launch.py arm_type:=4dof
    ros2 launch arm_base_motion inertial_hold_sim.launch.py headless:=true show_rviz:=false
    # 评估（另开一个终端，等基座开始动之后）：
    ros2 run arm_base_motion evaluate_inertial_hold.py --duration 30
    # 四轴评估（q4 判据由 --q4-peak-deg 启用，默认 0.5°）：
    ros2 run arm_base_motion evaluate_inertial_hold.py --duration 30 --output-dir /tmp/hold4dof

注意：本 launch 生成的 MJCF 在 $TMPDIR/arm_base_motion 下，每次启动都会重新生成；
生成物不要手改（改源模型对应的 robotic_arm.xml）。
"""

import os
import subprocess
import sys
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_pack.arm_profile import arm_type_arg, resolve_arm_profile

# 四轴与六轴各有一份实验 overlay；其它臂型回落到六轴那份（会被能力位拦住）。
_OVERLAY_BY_ARM_TYPE = {
    "4dof": "inertial_hold_overlay_4dof.yaml",
}


def generate_launch_description():
    arm_base_motion_share = get_package_share_directory("arm_base_motion")

    switch_hold_after_arg = DeclareLaunchArgument(
        "switch_hold_after",
        default_value="8.0",
        description="控制器启动后多少秒把 exp_state 从 reset 切到 inertial_hold（要早于基座 start_delay）",
    )
    headless_arg = DeclareLaunchArgument("headless", default_value="false")
    show_rviz_arg = DeclareLaunchArgument("show_rviz", default_value="true")
    record_bag_arg = DeclareLaunchArgument("record_bag", default_value="false")

    def launch_setup(context, *args, **kwargs):
        arm_type = LaunchConfiguration("arm_type").perform(context)
        profile, _urdf_path, _mujoco_model, _controller_parameters = resolve_arm_profile(arm_type)
        arm_model_share = get_package_share_directory("arm_model")
        launch_pack_share = get_package_share_directory("launch_pack")

        # 生成浮动基座场景。放在 launch 解析阶段同步执行：ros2_control 启动时文件必须已就绪。
        generator = os.path.join(arm_base_motion_prefix(), "lib", "arm_base_motion", "generate_float_mjcf.py")
        if not os.path.isfile(generator):
            raise RuntimeError("generate_float_mjcf.py not found at " + generator + "; rebuild arm_base_motion")

        output_dir = os.path.join(tempfile.gettempdir(), "arm_base_motion")
        os.makedirs(output_dir, exist_ok=True)
        model = subprocess.run(
            [
                sys.executable,
                generator,
                "--arm-model-dir",
                os.path.join(arm_model_share, profile["model_dir"]),
                "--out-dir",
                output_dir,
            ],
            capture_output=True,
            text=True,
        )
        if model.returncode != 0:
            raise RuntimeError("floating MJCF generation failed:\n" + model.stderr)
        scene_path = model.stdout.strip().splitlines()[-1]

        overlay_name = _OVERLAY_BY_ARM_TYPE.get(arm_type, "inertial_hold_overlay.yaml")
        overlay_path = os.path.join(arm_base_motion_share, "config", overlay_name)

        # 四轴 URDF 的 floating_base 分支会让 controller_manager 在统计初始化时抛
        # std::bad_variant_access（与关节数 4 相关，六轴不复现；见缺陷记录
        # 2026-11-30 的「四轴浮动基座触发 ros2_control 统计崩溃」）。在修好之前四轴
        # 保留 world 固定关节：控制器只从 base_motion_state 取基座位姿，不依赖 TF，
        # 数值验收不受影响；代价是 RViz 里基座不会跟着动。
        floating = arm_type != "4dof"

        sim = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(launch_pack_share, "launch", "arm_controller_test_sim.launch.py")
            ),
            launch_arguments={
                "arm_type": LaunchConfiguration("arm_type"),
                "mujoco_model": scene_path,
                "controller_overlay": overlay_path,
                "floating_base": "true" if floating else "false",
                "headless": LaunchConfiguration("headless"),
                "show_rviz": LaunchConfiguration("show_rviz"),
                "record_bag": LaunchConfiguration("record_bag"),
            }.items(),
        )

        tf_node = Node(
            package="arm_base_motion",
            executable="base_motion_tf_node",
            output="screen",
            parameters=[
                {"use_sim_time": True},
                {"topic": "/base_motion_state"},
                {"world_frame": "world"},
                {"base_frame": "base_link"},
                {"tf_rate": 100.0},
            ],
        )

        switch_to_hold = TimerAction(
            period=LaunchConfiguration("switch_hold_after"),
            actions=[
                LogInfo(msg="[inertial_hold] switching exp_state: reset -> inertial_hold"),
                ExecuteProcess(
                    cmd=["ros2", "param", "set", "/arm_controller", "exp_state", "inertial_hold"],
                    output="screen",
                ),
            ],
        )

        actions = [
            LogInfo(msg="[inertial_hold] arm_type=" + arm_type + " floating MJCF: " + scene_path),
            LogInfo(msg="[inertial_hold] controller overlay: " + overlay_path),
            sim,
        ]
        if floating:
            actions.append(tf_node)
        else:
            # 保留 world 固定关节时，robot_state_publisher 已经发布静态 world→base_link，
            # 再启动 TF 节点会出现两个发布者。四轴暂时只做数值验收。
            actions.append(
                LogInfo(
                    msg="[inertial_hold] 四轴保留 world 固定关节（规避 ros2_control 统计崩溃）："
                    "不启动态 TF，RViz 中基座静止；误差统计不受影响"
                )
            )
        actions.append(switch_to_hold)
        return actions

    return LaunchDescription(
        [
            arm_type_arg(),
            headless_arg,
            show_rviz_arg,
            record_bag_arg,
            switch_hold_after_arg,
            OpaqueFunction(function=launch_setup),
        ]
    )


def arm_base_motion_prefix():
    """延迟取包前缀：OpaqueFunction 内调用，避免在模块导入阶段解析环境。"""
    return get_package_prefix("arm_base_motion")
