"""
@file arm_task_sim.launch.py
@brief 仿真 + 任务层一条龙：拉起 arm_controller_test_sim.launch.py 与 tasks/task_runner

用法：
    # 默认打开 Qt 版 joint_console（仿真 + 控制器 + 窗口）
    ros2 launch launch_pack arm_task_sim.launch.py

    # 跑任意 tasks.yaml 序列；任务结束后整个 launch 自动关闭
    ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=pos_move_demo

    # 无界面仿真（Qt 窗口仍需要 DISPLAY，只是不开 MuJoCo/RViz 窗口）
    ros2 launch launch_pack arm_task_sim.launch.py headless:=true show_rviz:=false

    # 想让 task_runner 常驻、之后用 ros2 param set 换序列
    ros2 launch launch_pack arm_task_sim.launch.py exit_when_idle:=false

@note 视觉检测不在这里启动；box_move 演示用 arm_task_vision_sim.launch.py。
@note task_runner 与仿真并行启动，其 wait_for_controller / wait_for_joint_states
      会等控制器就绪；startup_timeout 放宽到 30 s，避免慢启动时误判。
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetLaunchConfiguration,
    Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_pack.arm_profile import arm_type_arg, resolve_arm_profile
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
import yaml


def _resolve_arm_profile(context):
    arm_type = context.perform_substitution(LaunchConfiguration("arm_type"))
    profile, _, mujoco_model, _ = resolve_arm_profile(arm_type)
    tasks_config = context.perform_substitution(LaunchConfiguration("tasks_config"))
    if not tasks_config:
        tasks_config = profile["tasks_config_path"]
    resolved_mujoco = context.perform_substitution(LaunchConfiguration("mujoco_model")) or mujoco_model
    tool_axis_override = context.perform_substitution(LaunchConfiguration("tool_axis")).strip()
    handle, path = tempfile.mkstemp(prefix="task_runner_profile_", suffix=".yaml")
    runner_params = {"joints": profile["joints"]}
    # 4dof 用 xz_axis2d 映射：box_move 不做工具轴硬判，且工具轴是 -x 而非 +z。
    # 默认保持六轴行为（box_move_tool_axis=true、tool_axis=plus_z）。
    if "box_move_tool_axis" in profile:
        runner_params["box_move_tool_axis"] = bool(profile["box_move_tool_axis"])
    if tool_axis_override:
        runner_params["tool_axis"] = tool_axis_override
    elif "tool_axis" in profile:
        runner_params["tool_axis"] = str(profile["tool_axis"])
    with os.fdopen(handle, "w", encoding="utf-8") as stream:
        yaml.safe_dump({"task_runner": {"ros__parameters": runner_params}}, stream, allow_unicode=True)
    return [
        SetLaunchConfiguration("resolved_ee_frame", profile["end_effector_frame"]),
        SetLaunchConfiguration("resolved_tasks_config", tasks_config),
        SetLaunchConfiguration("resolved_mujoco_model", resolved_mujoco),
        SetLaunchConfiguration("resolved_task_profile_override", path),
    ]


def generate_launch_description():
    launch_pack_share = get_package_share_directory("launch_pack")

    sim_launch = os.path.join(launch_pack_share, "launch", "arm_controller_test_sim.launch.py")

    task_sequence_arg = DeclareLaunchArgument(
        "task_sequence",
        default_value="joint_console_ui",
        description="tasks.yaml 里的序列名；默认打开 Qt 版 joint_console",
    )
    tasks_config_arg = DeclareLaunchArgument(
        "tasks_config",
        default_value="",
        description="任务 YAML 路径；留空时由臂型 profile 选择",
    )
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="是否关掉 MuJoCo 自带 UI 窗口（Qt joint_console 仍需要 DISPLAY）",
    )
    show_rviz_arg = DeclareLaunchArgument(
        "show_rviz",
        default_value="false",
        description="是否启动 RViz2；任务演示默认关闭以减少负载",
    )
    mujoco_model_arg = DeclareLaunchArgument(
        "mujoco_model",
        default_value="",
        description="MuJoCo MJCF 场景；留空时由臂型 profile 选择",
    )
    urdf_path_arg = DeclareLaunchArgument(
        "urdf_path",
        default_value="",
        description="控制器使用的 URDF；留空时由臂型 profile 选择（宽限位仿真需显式传 wide URDF）",
    )
    tool_axis_arg = DeclareLaunchArgument(
        "tool_axis",
        default_value="",
        description="仿真专用工具轴覆盖；空 = 用臂型 profile（实机仍读 profile）",
    )
    controller_overlay_arg = DeclareLaunchArgument(
        "controller_overlay",
        default_value=os.path.join(
            launch_pack_share, "config", "ros2_controller_overlay_none.yaml"
        ),
        description=(
            "控制器参数叠加文件；默认空映射，实验时传自己的 overlay YAML"
        ),
    )
    exit_when_idle_arg = DeclareLaunchArgument(
        "exit_when_idle",
        default_value="true",
        description="序列/UI 结束后 task_runner 是否退出；true 会连带关闭整个 launch",
    )
    record_bag_arg = DeclareLaunchArgument(
        "record_bag",
        default_value="true",
        description="是否用 rosbag2 录制关节命令与关节状态（见 arm_bag_record.launch.py）",
    )
    bag_dir_arg = DeclareLaunchArgument(
        "bag_dir",
        default_value="",
        description="rosbag 输出根目录；空 = <项目根>/.ros/ros2bags（目录名再拼 arm_sim_<时间戳>）",
    )

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments={
            "arm_type": LaunchConfiguration("arm_type"),
            "headless": LaunchConfiguration("headless"),
            "show_rviz": LaunchConfiguration("show_rviz"),
            "mujoco_model": LaunchConfiguration("resolved_mujoco_model"),
            "urdf_path": LaunchConfiguration("urdf_path"),
            "tool_axis": LaunchConfiguration("tool_axis"),
            "controller_overlay": LaunchConfiguration("controller_overlay"),
            "record_bag": LaunchConfiguration("record_bag"),
            "bag_dir": LaunchConfiguration("bag_dir"),
        }.items(),
    )

    task_runner = Node(
        package="tasks",
        executable="task_runner",
        name="task_runner",
        output="screen",
        parameters=[
            ParameterFile(LaunchConfiguration("resolved_task_profile_override")),
            {
                "use_sim_time": True,
                "tasks_config": LaunchConfiguration("resolved_tasks_config"),
                "ee_frame": LaunchConfiguration("resolved_ee_frame"),
                "task_sequence": LaunchConfiguration("task_sequence"),
                "exit_when_idle": ParameterValue(LaunchConfiguration("exit_when_idle"), value_type=bool),
                # 仿真控制器可能比 task_runner 晚几秒就绪；task_runner 会重试等待。
                "startup_timeout": 30.0,
            }
        ],
        # 任务/UI 退出后关闭整个仿真场景；想常驻请把 exit_when_idle 设为 false。
        on_exit=Shutdown(),
    )

    return LaunchDescription(
        [
            arm_type_arg(),
            tasks_config_arg,
            mujoco_model_arg,
            urdf_path_arg,
            tool_axis_arg,
            OpaqueFunction(function=_resolve_arm_profile),
            task_sequence_arg,
            headless_arg,
            show_rviz_arg,
            controller_overlay_arg,
            exit_when_idle_arg,
            record_bag_arg,
            bag_dir_arg,
            sim,
            task_runner,
        ]
    )
