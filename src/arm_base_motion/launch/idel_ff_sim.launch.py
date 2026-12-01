"""基座运动前馈保持（idel_ff）的仿真入口。

流程：
  1. 用 generate_float_mjcf.py --elastic 生成执行器级串联弹性的 mocap 基座场景
     （joint2/3/4 各加一个电机侧 body + 扭转关节，产物在 $TMPDIR/arm_base_motion）；
  2. 复用 launch_pack 的 arm_controller_test_sim.launch.py，传生成的场景与叠加配置；
  3. 起 base_motion_tf_node，补 world→base_link 动态 TF（RViz 显示需要）；
  4. TimerAction 在 switch_hold_after 秒把 exp_state 从 reset 切到 idel；
  5. 基座插件按 overlay 里的 start_delay 开始跑 chirp 或起停梯形。

用法：
  ros2 launch arm_base_motion idel_ff_sim.launch.py
  ros2 launch arm_base_motion idel_ff_sim.launch.py headless:=true show_rviz:=false gain:=0.0
  # 标定扫频（控制器停在 idel，基座做 chirp）：
  ros2 launch arm_base_motion idel_ff_sim.launch.py \
      controller_overlay:=<share>/config/idel_ff_calibrate_overlay.yaml \
      switch_hold_after:=100.0
"""

import os
import re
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


def generate_launch_description():
    arm_base_motion_share = get_package_share_directory("arm_base_motion")

    args = [
        arm_type_arg(),
        DeclareLaunchArgument("gain", default_value="1.0", description="idel_ff_gain（0 = A/B 基线）"),
        DeclareLaunchArgument(
            "controller_overlay",
            default_value=os.path.join(arm_base_motion_share, "config", "idel_ff_overlay.yaml"),
            description="控制器/插件叠加配置；标定扫频传 config/idel_ff_calibrate_overlay.yaml",
        ),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("show_rviz", default_value="false"),
        DeclareLaunchArgument("record_bag", default_value="false"),
        DeclareLaunchArgument(
            "switch_hold_after",
            default_value="15.0",
            description="控制器启动后多少秒切到 idel（要晚于复位、早于插件的 start_delay）",
        ),
        DeclareLaunchArgument(
            "elastic_joints", default_value="joint2,joint3,joint4", description="串联弹性关节列表"
        ),
        DeclareLaunchArgument(
            "elastic_stiffness", default_value="1260,790,20", description="对应关节的扭转刚度 K [N·m/rad]"
        ),
        DeclareLaunchArgument(
            "elastic_damping", default_value="7.5,4.7,0.12", description="对应关节的扭转阻尼 D [N·m·s/rad]"
        ),
        DeclareLaunchArgument(
            "elastic_armature", default_value="0.10,0.063,0.0016", description="对应关节的电机侧转子惯量"
        ),
    ]

    def launch_setup(context, *args, **kwargs):
        arm_base_motion_prefix = get_package_prefix("arm_base_motion")
        launch_pack_share = get_package_share_directory("launch_pack")
        arm_model_share = get_package_share_directory("arm_model")
        # 模型目录由臂型 profile 决定；四轴的 idel 前馈会被 base_ff_capable=false 拒绝，
        # 这里只做路径参数化，避免把模型目录写死在六轴。
        arm_type = LaunchConfiguration("arm_type").perform(context)
        profile, _urdf_path, _mujoco_model, _controller_parameters = resolve_arm_profile(arm_type)

        generator = os.path.join(arm_base_motion_prefix, "lib", "arm_base_motion", "generate_float_mjcf.py")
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
                "--elastic",
                "--elastic-joints",
                LaunchConfiguration("elastic_joints").perform(context),
                "--elastic-stiffness",
                LaunchConfiguration("elastic_stiffness").perform(context),
                "--elastic-damping",
                LaunchConfiguration("elastic_damping").perform(context),
                "--elastic-armature",
                LaunchConfiguration("elastic_armature").perform(context),
            ],
            capture_output=True,
            text=True,
        )
        if model.returncode != 0:
            raise RuntimeError("elastic MJCF generation failed:\n" + model.stderr)
        scene_path = model.stdout.strip().splitlines()[-1]

        # idel_ff_gain 在控制器构造阶段读取，必须通过 YAML 传入；这里把 overlay 里的
        # 同名键替换成 launch 参数，生成一份合并后的临时 overlay。
        gain = float(LaunchConfiguration("gain").perform(context))
        overlay_source = LaunchConfiguration("controller_overlay").perform(context)
        with open(overlay_source, "r", encoding="utf-8") as handle:
            overlay_text = handle.read()
        overlay_text, replaced = re.subn(
            r"(?m)^(\s*)idel_ff_gain:.*$", r"\g<1>idel_ff_gain: %.6f" % gain, overlay_text
        )
        if replaced != 1:
            raise RuntimeError("expected exactly one 'idel_ff_gain:' line in " + overlay_source)
        overlay_path = os.path.join(output_dir, "idel_ff_overlay_gain%.3f.yaml" % gain)
        with open(overlay_path, "w", encoding="utf-8") as handle:
            handle.write(overlay_text)

        sim = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(launch_pack_share, "launch", "arm_controller_test_sim.launch.py")
            ),
            launch_arguments={
                "arm_type": LaunchConfiguration("arm_type"),
                "mujoco_model": scene_path,
                "controller_overlay": overlay_path,
                "floating_base": "true",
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
                LogInfo(msg="[idel_ff] switching exp_state: reset -> idel"),
                ExecuteProcess(
                    cmd=["ros2", "param", "set", "/arm_controller", "exp_state", "idel"],
                    output="screen",
                ),
            ],
        )

        return [
            LogInfo(msg="[idel_ff] elastic MJCF: " + scene_path),
            LogInfo(msg="[idel_ff] fused overlay: " + overlay_path + " (gain=%.3f)" % gain),
            sim,
            tf_node,
            switch_to_hold,
        ]

    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])
