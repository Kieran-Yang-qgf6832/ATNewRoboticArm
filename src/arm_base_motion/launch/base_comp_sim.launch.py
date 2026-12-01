"""运动态基座前馈 + world 系目标保持（cart_traj 位姿补偿）的仿真入口。

流程：
  1. 用 generate_float_mjcf.py --elastic 生成执行器级串联弹性的 mocap 基座场景；
  2. 复用 launch_pack 的 arm_controller_test_sim.launch.py，传生成的场景与
     config/base_comp_overlay.yaml（base_comp_enable / base_ff_motion_enable 均打开）；
  3. 起 base_motion_tf_node 补 world→base_link 动态 TF；
  4. TimerAction 在 switch_after 秒把 exp_state 切到 cart_traj（默认），之后由
     base_comp_smoke.py 或任务层下发笛卡尔轨迹；
  5. 基座插件按 overlay 里的 start_delay 开始跑起停梯形。

用法：
  ros2 launch arm_base_motion base_comp_sim.launch.py
  ros2 launch arm_base_motion base_comp_sim.launch.py headless:=true show_rviz:=false
  # 换叠加配置（例如 A/B 的两段）：
  ros2 launch arm_base_motion base_comp_sim.launch.py controller_overlay:=/path/to/x.yaml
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


def generate_launch_description():
    arm_base_motion_share = get_package_share_directory("arm_base_motion")

    args = [
        arm_type_arg(),
        DeclareLaunchArgument(
            "controller_overlay",
            default_value=os.path.join(arm_base_motion_share, "config", "base_comp_overlay.yaml"),
            description="控制器/插件叠加配置",
        ),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("show_rviz", default_value="false"),
        DeclareLaunchArgument("record_bag", default_value="false"),
        DeclareLaunchArgument(
            "switch_to_state",
            default_value="cart_traj",
            description="复位后切到的状态；空串表示不自动切换",
        ),
        DeclareLaunchArgument(
            "switch_after",
            default_value="16.0",
            description="控制器启动后多少秒切换状态（要晚于复位完成，早于插件 start_delay）",
        ),
        DeclareLaunchArgument("elastic_joints", default_value="joint2,joint3,joint4"),
        DeclareLaunchArgument("elastic_stiffness", default_value="1260,790,20"),
        DeclareLaunchArgument("elastic_damping", default_value="7.5,4.7,0.12"),
        DeclareLaunchArgument("elastic_armature", default_value="0.10,0.063,0.0016"),
    ]

    def launch_setup(context, *args, **kwargs):
        arm_base_motion_prefix = get_package_prefix("arm_base_motion")
        launch_pack_share = get_package_share_directory("launch_pack")
        arm_model_share = get_package_share_directory("arm_model")
        # 模型目录由臂型 profile 决定（四轴 model_4dof）；前馈在四轴会被
        # base_ff_capable=false 拒绝，这里只保证模型/URDF 路径参数化。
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

        overlay_path = LaunchConfiguration("controller_overlay").perform(context)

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

        switch_state = LaunchConfiguration("switch_to_state").perform(context)
        actions = [
            LogInfo(msg="[base_comp] elastic MJCF: " + scene_path),
            LogInfo(msg="[base_comp] controller overlay: " + overlay_path),
            sim,
            tf_node,
        ]
        if switch_state:
            actions.append(
                TimerAction(
                    period=LaunchConfiguration("switch_after"),
                    actions=[
                        LogInfo(msg="[base_comp] switching exp_state -> " + switch_state),
                        ExecuteProcess(
                            cmd=["ros2", "param", "set", "/arm_controller", "exp_state", switch_state],
                            output="screen",
                        ),
                    ],
                )
            )
        return actions

    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])
