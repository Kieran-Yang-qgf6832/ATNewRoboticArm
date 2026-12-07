"""
@file arm_mujoco_sim.launch.py
@brief MuJoCo 仿真 + 控制器链路（与 arm_controller_test_sim.launch.py 同源的早期版本）

启动内容（按实际启动顺序）：
  1. robot_state_publisher  ：发布 /robot_description 与 TF（注意：本文件没有设置 use_sim_time）
  2. mujoco_ros2_control    ：ros2_control_node + MuJoCo SystemInterface 插件
  3. joint_state_broadcaster：发布 /joint_states
  4. sim_pid_controller     ：链式 PID 控制器
  5. arm_controller         ：机械臂状态机控制器
  6. arm_calc               ：受力/运动学计算节点
  7. rviz2                  ：显示配置 config/display_config.rviz（由 show_rviz 控制）

@warning 状态：当前仓库不可用。第 6 步引用的 arm_calc 包不在本工作区（src/）中，启动会因
         找不到该可执行文件而失败。要跑仿真请改用 arm_controller_test_sim.launch.py；
         若需保留本文件，请去掉 arm_calc 相关节点（或补齐该包）。
@note 与 arm_controller_test_sim.launch.py 的其它差异：robot_state_publisher 未传
      use_sim_time；spawner 没有超时参数；控制器逐个 spawn（而不是 --activate-as-group）；
      RViz 没有 output="screen"。
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_pack.arm_profile import arm_type_arg, resolve_arm_profile, write_arm_parameters_file
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from robot_contracts import PARAMS
import yaml


def _controller_urdf_override(urdf_path):
    """生成带节点键的参数文件，让 controller_manager 把 urdf_path 转给 arm_controller。"""
    handle, path = tempfile.mkstemp(prefix="arm_controller_urdf_", suffix=".yaml")
    with os.fdopen(handle, "w", encoding="utf-8") as stream:
        yaml.safe_dump({PARAMS['controller_node']: {"ros__parameters": {"urdf_path": urdf_path}}}, stream, allow_unicode=True)
    return path


def generate_launch_description():
    arm_model_share = get_package_share_directory("arm_model")
    launch_pack_share = get_package_share_directory("launch_pack")
    urdf_path = os.path.join(arm_model_share, "model", "robotic_arm.urdf")

    profile, _, _, _ = resolve_arm_profile('6dof', mode='sim')
    controller_yaml = write_arm_parameters_file(profile, mode='sim', prefix='arm_mujoco_params_')
    rviz_path = os.path.join(launch_pack_share, "rviz", "display_config.rviz")

    # 通过 xacro 处理 URDF，使硬件标签里的 $(find arm_model) 被正确展开，
    # MJCF 场景由 URDF 的 <ros2_control> 硬件标签指定：
    #   $(find arm_model)/model/scene.xml
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            os.path.join(arm_model_share, "model", "robotic_arm.urdf"),
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    # O4：把发布端与订阅端一起改到本工作区专用的话题名，避免同 ROS domain 内别的
    # robot_state_publisher（例如另一个项目的残留进程）让 controller_manager 静默加载
    # 错模型。详见 arm_controller_test_sim.launch.py 里的说明。
    robot_description_remap = [("robot_description", "arm_robot_description")]

    show_rviz_arg = DeclareLaunchArgument(
        "show_rviz",
        default_value="true",
        description="Whether to start RViz2 together with MuJoCo simulation",
    )

    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[robot_description],
        remappings=robot_description_remap,
        output="screen",
    )

    # 新版 mujoco_ros2_control：MuJoCo 以 SystemInterface 插件运行在
    # controller_manager 进程内，由 URDF 的 <ros2_control> 标签加载。
    mujoco = Node(
        package="mujoco_ros2_control",
        executable="ros2_control_node",
        output="both",
        parameters=[
            robot_description,
            {"use_sim_time": True},
            ParameterFile(controller_yaml),
            # 控制器内部模型路径由 launch 注入，避免控制器反向依赖 arm_model 包名。
            ParameterFile(_controller_urdf_override(urdf_path)),
        ],
        remappings=robot_description_remap,
        on_exit=Shutdown(),
    )

    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    sim_pid_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["sim_pid_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )

    arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[PARAMS['controller_node'], "--controller-manager", "/controller_manager"],
        output="screen",
    )

    # 注意：arm_calc 包不在本工作区（src/）中，本节点会导致 launch 启动失败。
    # 要让其余节点可用，删掉本节点以及返回列表里的 arm_calc 即可。
    arm_calc = Node(
        package="arm_calc",
        executable="arm_calc",
        output="screen",
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_path],
        condition=IfCondition(LaunchConfiguration("show_rviz")),
    )

    load_controller = RegisterEventHandler(
        OnProcessStart(
            target_action=mujoco,
            on_start=[
                LogInfo(msg="MuJoCo ros2_control node started, spawning joint_state_broadcaster"),
                joint_state_broadcaster,
            ],
        )
    )

    load_sim_pid_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[
                LogInfo(msg="joint_state_broadcaster spawned, spawning sim_pid_controller"),
                sim_pid_controller,
            ],
        )
    )

    load_arm_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=sim_pid_controller,
            on_exit=[
                LogInfo(msg="sim_pid_controller spawned, spawning arm_controller"),
                arm_controller,
            ],
        )
    )

    return LaunchDescription([
        arm_type_arg(),
        show_rviz_arg,
        robot_state_pub,
        mujoco,
        load_controller,
        load_sim_pid_controller,
        load_arm_controller,
        arm_calc,
        rviz2,
    ])
