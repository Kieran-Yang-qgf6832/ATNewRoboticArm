"""
@file arm_task_vision_sim.launch.py
@brief 视觉一条龙：4dof 侧视抓块场景 + 相机 TF/检测 + task_runner

用法（默认即完整四轴视觉抓块演示，无需传任何参数）：
    ros2 launch launch_pack arm_task_vision_sim.launch.py

默认值（2026-12-02 定）：
    arm_type=4dof, task_sequence=box_move_demo,
    tasks_config=tasks_4dof.yaml, mujoco_model=model_4dof/scene_vision.xml,
    controller_overlay=ros2_controller_vision_4dof.yaml, target_face_mode=top,
    headless=false, show_rviz=true, vision_display=true,
    record_bag=false, exit_when_idle=false（跑完不退出）

target_face_mode=top 表示检测节点不管顶面可不可见，一律发布箱体顶面
（4dof 场景相机是侧视的，顶面本身并不可见）。

覆盖示例（6dof 视觉验证）：
    ros2 launch launch_pack arm_task_vision_sim.launch.py \
        arm_type:=6dof \
        tasks_config:=$(ros2 pkg prefix tasks)/share/tasks/config/tasks.yaml \
        mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_raised.xml \
        controller_overlay:=$(ros2 pkg prefix launch_pack)/share/launch_pack/config/ros2_controller_overlay_none.yaml \
        target_face_mode:=frontal

红蓝双拼 20cm 天块（场景 + 检测 + 20cm 专用抓取序列）：
    ros2 launch launch_pack arm_task_vision_sim.launch.py \
        mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_skyblock.xml \
        target_kind:=sky_block task_sequence:=box_move_demo_sky

@note view_sim.launch.py 的 scene_path 直接复用同一个 mujoco_model：渲染场景与
      相机 TF 必须来自同一份 MJCF，否则 target_face 会与实际箱体位置不一致。
@note 检测节点刻意不用 use_sim_time（见 view_sim.launch.py 与 docs/bugs.md C8）：
      仿真时间由图像 header.stamp 提供，task_runner 才用 use_sim_time。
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
    view_share = get_package_share_directory("view")

    task_sim_launch = os.path.join(launch_pack_share, "launch", "arm_task_sim.launch.py")
    view_sim_launch = os.path.join(view_share, "launch", "view_sim.launch.py")

    # 默认即四轴视觉抓块演示；6dof 用户需在命令行显式覆盖这些参数。
    default_tasks_config = os.path.join(tasks_share, "config", "tasks_4dof.yaml")
    default_scene = os.path.join(arm_model_share, "model_4dof", "scene_vision.xml")
    default_overlay = os.path.join(
        launch_pack_share, "config", "ros2_controller_vision_4dof.yaml")

    arm_type_arg = DeclareLaunchArgument(
        "arm_type",
        default_value="4dof",
        description="机械臂型号：本 launch 默认 4dof（与默认场景/任务配置配套）",
    )
    task_sequence_arg = DeclareLaunchArgument(
        "task_sequence",
        default_value="box_move_demo",
        description="tasks_4dof.yaml 里的序列名；默认 box_move_demo（视觉抓块闭环）",
    )
    tasks_config_arg = DeclareLaunchArgument(
        "tasks_config",
        default_value=default_tasks_config,
        description="任务 YAML 路径；默认 tasks share 下的 config/tasks_4dof.yaml",
    )
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="是否关掉 MuJoCo 自带 UI 窗口（相机插件在 headless 下仍工作）",
    )
    show_rviz_arg = DeclareLaunchArgument(
        "show_rviz",
        default_value="true",
        description="是否启动 RViz2；默认 true（演示用，无图形环境时传 false）",
    )
    mujoco_model_arg = DeclareLaunchArgument(
        "mujoco_model",
        default_value=default_scene,
        description="含 vision_camera 与红色箱体的 MJCF；默认 model_4dof/scene_vision.xml",
    )
    urdf_path_arg = DeclareLaunchArgument(
        "urdf_path",
        default_value="",
        description="控制器使用的 URDF；留空时由臂型 profile 选择，宽限位场景必须与 MJCF 同步传 wide URDF",
    )
    tool_axis_arg = DeclareLaunchArgument(
        "tool_axis",
        default_value="",
        description="仿真专用工具轴覆盖；空 = 用臂型 profile（实机仍读 profile）",
    )
    controller_overlay_arg = DeclareLaunchArgument(
        "controller_overlay",
        default_value=default_overlay,
        description=(
            "控制器参数叠加文件；默认 ros2_controller_vision_4dof.yaml"
            "（加载 suction 插件与 5cm 容差）"
        ),
    )
    vision_display_arg = DeclareLaunchArgument(
        "vision_display",
        default_value="true",
        description="是否打开检测节点的 OpenCV 预览窗口；默认 true",
    )
    target_face_mode_arg = DeclareLaunchArgument(
        "target_face_mode",
        default_value="top",
        description=(
            "目标面模式：top=一律发布箱体顶面（4dof 抓块用）；"
            "frontal=选最正对相机的可见面（6dof 侧抓用）"
        ),
    )
    target_kind_arg = DeclareLaunchArgument(
        "target_kind",
        default_value="red_cube",
        description=(
            "视觉目标类型：red_cube=默认 35cm 红箱；"
            "sky_block=20cm 红蓝双拼天块（需同时把 mujoco_model 指向天块场景）"
        ),
    )
    detector_arg = DeclareLaunchArgument(
        "detector",
        default_value="red_quad",
        description=(
            "检测器二选一：red_quad=现有红色色块（默认）；"
            "r1_block=r1 RGB-D 分面（要求相机能看到顶面，如眼在手上场景）"
        ),
    )
    exit_when_idle_arg = DeclareLaunchArgument(
        "exit_when_idle",
        default_value="false",
        description="序列结束后 task_runner 是否退出；默认 false（跑完保持仿真/RViz/相机运行）",
    )
    record_bag_arg = DeclareLaunchArgument(
        "record_bag",
        default_value="true",
        description="是否用 rosbag2 录制关节命令与关节状态；默认 false",
    )
    bag_dir_arg = DeclareLaunchArgument(
        "bag_dir",
        default_value="",
        description="rosbag 输出根目录；空 = <项目根>/.ros/ros2bags（目录名再拼 arm_sim_<时间戳>）",
    )

    task_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(task_sim_launch),
        launch_arguments={
            "arm_type": LaunchConfiguration("arm_type"),
            "task_sequence": LaunchConfiguration("task_sequence"),
            "tasks_config": LaunchConfiguration("tasks_config"),
            "headless": LaunchConfiguration("headless"),
            "show_rviz": LaunchConfiguration("show_rviz"),
            "mujoco_model": LaunchConfiguration("mujoco_model"),
            "urdf_path": LaunchConfiguration("urdf_path"),
            "tool_axis": LaunchConfiguration("tool_axis"),
            "controller_overlay": LaunchConfiguration("controller_overlay"),
            "exit_when_idle": LaunchConfiguration("exit_when_idle"),
            "record_bag": LaunchConfiguration("record_bag"),
            "bag_dir": LaunchConfiguration("bag_dir"),
        }.items(),
    )

    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(view_sim_launch),
        launch_arguments={
            # 关键：相机 TF 与 MuJoCo 渲染必须指向同一份场景文件
            "scene_path": LaunchConfiguration("mujoco_model"),
            "display": LaunchConfiguration("vision_display"),
            "target_face_mode": LaunchConfiguration("target_face_mode"),
            "target_kind": LaunchConfiguration("target_kind"),
            "detector": LaunchConfiguration("detector"),
        }.items(),
    )

    return LaunchDescription(
        [
            arm_type_arg,
            task_sequence_arg,
            tasks_config_arg,
            headless_arg,
            show_rviz_arg,
            mujoco_model_arg,
            urdf_path_arg,
            tool_axis_arg,
            controller_overlay_arg,
            vision_display_arg,
            target_face_mode_arg,
            target_kind_arg,
            detector_arg,
            exit_when_idle_arg,
            record_bag_arg,
            bag_dir_arg,
            task_sim,
            vision,
        ]
    )
