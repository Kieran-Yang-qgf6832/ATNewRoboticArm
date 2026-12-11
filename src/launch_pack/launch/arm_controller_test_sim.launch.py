"""
@file arm_controller_test_sim.launch.py
@brief 机械臂 MuJoCo 仿真主场景：拉起 ros2_control 控制链路与全部控制器（当前仓库推荐入口）

启动内容（按实际启动顺序）：
  1. robot_state_publisher  ：用 xacro 处理 arm_model/model/robotic_arm.urdf 后发布
                              /arm_robot_description 与 TF（RViz 显示、tasks 查询末端位姿都依赖它）
                              话题名不是标准的 /robot_description——原因见下面 O4 的注释
  2. mujoco_ros2_control    ：ros2_control_node，MuJoCo 以 SystemInterface 插件形式运行在
                              controller_manager 进程内；硬件插件与 MJCF 路径写在 URDF 的
                              <ros2_control> 标签里（$(find arm_model)/model/scene.xml）
  3. joint_state_broadcaster：发布 /joint_states（tasks 的关节反馈来源）
  4. sim_pid_controller     ：链式 PID，把 arm_controller 的期望量转成 effort 送给 MuJoCo
  5. arm_controller         ：机械臂状态机控制器（idel/reset/cart_traj/joint_traj/servo/
                              admittance/teach_pendant/measure）；tasks 通过 exp_state 参数
                              与各轨迹话题驱动它
  6. rosbag2                ：录制关节命令与关节状态（record_bag:=false 关闭），
                              实现见 arm_bag_record.launch.py
  7. rviz2                  ：由 show_rviz 控制是否启动

用法：
    ros2 launch launch_pack arm_controller_test_sim.launch.py
    ros2 launch launch_pack arm_controller_test_sim.launch.py show_rviz:=false
    # 推荐：仿真 + task_runner 一条龙（默认打开 Qt 版 joint_console）
    ros2 launch launch_pack arm_task_sim.launch.py
    ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=pos_move_demo
    # 视觉一条龙（抬高场景 + 检测 + box_move_demo）
    ros2 launch launch_pack arm_task_vision_sim.launch.py
    # 高级/实机：任务链也可以单独用 ros2 run（task_sequence 是**序列名**，不是步骤列表）
    ros2 run tasks task_runner --ros-args -p use_sim_time:=true -p task_sequence:="ready_then_cart"
    # 参数辨识用专门的一份配置（见 arm_measure_sim.launch.py）
    ros2 run tasks task_runner --ros-args -p use_sim_time:=true \
        -p tasks_config:=$(ros2 pkg prefix tasks)/share/tasks/config/measure.yaml -p task_sequence:="measure_only"

@note 状态：可用。依赖（arm_model / arm_controller / mujoco_ros2_control / launch_pack）
      均在本工作区；控制器参数取自 arm_controller/config/arms/<类型>.yaml。
@note 默认录制 /joint_states（仿真回报）与 /arm_controller/joint_command（下发的每周期命令），
      目录 <项目根>/.ros/ros2bags/arm_sim_<时间戳>；bag 的接收时间戳是墙钟（C9 不给 Python
      节点开仿真时间），对齐命令与状态请用消息的 header.stamp（两者都取自控制周期）。
@warning mujoco 进程退出会触发整条 launch 关闭（on_exit=Shutdown），RViz 也会一起退。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    SetLaunchConfiguration,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_pack.arm_profile import TOOL_AXES, arm_type_arg, resolve_arm_profile, write_arm_parameters_file
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from robot_contracts import PARAMS


def _resolve_arm_profile(context):
    """把 arm_type 展开为完整控制器参数文件与 URDF 路径。"""
    arm_type = context.perform_substitution(LaunchConfiguration("arm_type"))
    profile, urdf_path, mujoco_model, _ = resolve_arm_profile(arm_type, mode="sim")
    urdf_override = context.perform_substitution(LaunchConfiguration("urdf_path")).strip()
    if urdf_override:
        urdf_path = urdf_override
        profile['urdf_path'] = urdf_override
    tool_axis_override = context.perform_substitution(LaunchConfiguration("tool_axis")).strip()
    if tool_axis_override:
        if tool_axis_override not in TOOL_AXES:
            raise RuntimeError(
                f"tool_axis must be one of {', '.join(TOOL_AXES)}; got {tool_axis_override!r}")
        profile['tool_axis'] = tool_axis_override
    params_path = write_arm_parameters_file(profile, mode="sim")
    resolved_mujoco = context.perform_substitution(LaunchConfiguration("mujoco_model")) or mujoco_model
    return [
        SetLaunchConfiguration("resolved_urdf_path", urdf_path),
        SetLaunchConfiguration("resolved_full_params", params_path),
        SetLaunchConfiguration("resolved_mujoco_model", resolved_mujoco),
    ]


def generate_launch_description():
    launch_pack_share = get_package_share_directory("launch_pack")

    rviz_path = os.path.join(launch_pack_share, "rviz", "display_config.rviz")

    # 通过 xacro 处理 URDF，使硬件标签里的 $(find arm_model) 被正确展开；
    # headless 透传给 mujoco_ros2_control，默认 false = 保留 MuJoCo UI 窗口。
    # mujoco_model 默认 scene.xml；视觉验证传 scene_vision.xml（含相机与红色箱子）。
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            LaunchConfiguration("resolved_urdf_path"),
            " headless:=",
            LaunchConfiguration("headless"),
            " mujoco_model:=",
            LaunchConfiguration("resolved_mujoco_model"),
            " floating_base:=",
            LaunchConfiguration("floating_base"),
        ]
    )
    robot_description = {
        "robot_description": ParameterValue(robot_description_content, value_type=str)
    }

    # O4：controller_manager 是从 /robot_description **话题**取 URDF 的，不是用自己的参数
    # （实测把 robot_description 传给它也照样订阅话题）。同 ROS domain 内只要有别的
    # robot_state_publisher（实测遇到过另一个项目的残留进程），CM 就会收到那个机器人的
    # 描述。由于它在 ResourceManager 初始化完成之前接受「最后一条」描述，结果会**静默
    # 加载错模型**，随后报出「no 'ros2_control' tag found in the URDF」这种指不到真正
    # 原因的错误；初始化完成之后才收到外来描述则只会打一条 WARN 并忽略。
    #
    # 因此把发布端（robot_state_publisher）与订阅端（controller_manager）一起改到本
    # 工作区专用的话题名，从结构上杜绝串扰，而不是靠事后检测。
    # 注意：话题重映射不影响同名参数，robot_state_publisher 仍从 robot_description
    # 参数读模型；RViz 的 RobotModel 显示也已指向新话题（config/display_config.rviz）。
    robot_description_remap = [("robot_description", "arm_robot_description")]

    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)

    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="是否关掉 MuJoCo 自带 UI 窗口（true = 纯命令行跑仿真）",
    )

    mujoco_model_arg = DeclareLaunchArgument(
        "mujoco_model",
        default_value="",
        description=(
            "MuJoCo 加载的 MJCF 场景。默认 scene.xml（辨识/测量共用）；"
            "视觉验证时传 arm_model/model/scene_vision.xml（含相机与红色目标箱）"
        ),
    )

    urdf_path_arg = DeclareLaunchArgument(
        "urdf_path",
        default_value="",
        description=(
            "仿真专用 URDF 覆盖；空 = 用臂型 profile。侧抓仿真用 "
            "arm_model/model/robotic_arm_sim_wide.urdf（joint4/5 放宽）"
        ),
    )

    tool_axis_arg = DeclareLaunchArgument(
        "tool_axis",
        default_value="",
        description=(
            "仿真专用工具轴覆盖；空 = 用臂型 profile。"
            "合法值 plus_x / minus_x / plus_y / minus_y / plus_z / minus_z"
        ),
    )

    # 可选控制器参数叠加文件：默认是一个空映射，实验时传自己的 overlay YAML
    # 覆盖 real_mode / allow_constrained_traj 等。沿用 arm_real.launch.py 的
    # 「后一个 ParameterFile 覆盖前一个」语义。
    # 浮动基座分支：true 时 URDF 去掉 world 固定关节，base_link 成为 TF 根，
    # world→base_link 由 arm_base_motion 的 TF 节点动态发布（基座运动补偿仿真）。
    floating_base_arg = DeclareLaunchArgument(
        "floating_base",
        default_value="false",
        description="URDF 是否去掉 world 固定关节（基座运动补偿仿真用，配 arm_base_motion）",
    )

    controller_overlay_arg = DeclareLaunchArgument(
        "controller_overlay",
        default_value=os.path.join(
            launch_pack_share, "config", "ros2_controller_overlay_none.yaml"
        ),
        description=(
            "叠加到臂型总配置合成参数之上的控制器参数文件；默认空映射"
        ),
    )

    show_rviz_arg = DeclareLaunchArgument(
        "show_rviz",
        default_value="true",
        description="Whether to start RViz2",
    )

    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="Whether nodes should use simulation time",
    )

    record_bag_arg = DeclareLaunchArgument(
        "record_bag",
        default_value="true",
        description="是否用 rosbag2 录制关节命令与关节状态（实现见 arm_bag_record.launch.py）",
    )
    bag_dir_arg = DeclareLaunchArgument(
        "bag_dir",
        default_value="",
        description="rosbag 输出根目录；空 = <项目根>/.ros/ros2bags（目录名再拼 arm_sim_<时间戳>）",
    )

    controller_manager_timeout_arg = DeclareLaunchArgument(
        "controller_manager_timeout",
        default_value="60",
        description="Seconds to wait for the controller manager services",
    )

    switch_timeout_arg = DeclareLaunchArgument(
        "switch_timeout",
        default_value="60",
        description="Seconds to wait for controller activation",
    )

    service_call_timeout_arg = DeclareLaunchArgument(
        "service_call_timeout",
        default_value="60",
        description="Seconds to wait for controller manager service responses",
    )

    # 用 xacro 展开 URDF 里的 $(find arm_model)：URDF 自身是纯 URDF，但 <ros2_control>
    # 硬件标签里写了 $(find arm_model)/model/scene.xml，不展开 controller_manager 会加载失败。
    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            robot_description,
            {"use_sim_time": use_sim_time},
        ],
        remappings=robot_description_remap,
        output="screen",
    )

    # 新版 mujoco_ros2_control：MuJoCo 仿真以 SystemInterface 插件形式
    # 运行在 controller_manager 进程内，硬件插件与 MJCF 路径在 URDF
    # 的 <ros2_control> 标签中声明。MJCF 场景：
    #   $(find arm_model)/model/scene.xml
    mujoco = Node(
        package="mujoco_ros2_control",
        executable="ros2_control_node",
        output="both",
        parameters=[
            robot_description,
            {"use_sim_time": use_sim_time},
            ParameterFile(LaunchConfiguration("resolved_full_params")),
            ParameterFile(LaunchConfiguration("controller_overlay")),
        ],
        remappings=robot_description_remap,
        on_exit=Shutdown(),
    )

    # 关节命令/状态录制：与 controller_manager 同时启动。rosbag2 对指定话题先订阅再等数据，
    # 话题暂时不存在不会报错，因此控制器激活后的自动复位运动也能录到。
    bag_record = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_pack_share, "launch", "arm_bag_record.launch.py")),
        launch_arguments={
            "record_bag": LaunchConfiguration("record_bag"),
            "bag_dir": LaunchConfiguration("bag_dir"),
            "bag_name": "arm_sim",
        }.items(),
    )

    # spawner 依赖 controller_manager 就绪，因此按「上一个 spawner 退出后再起下一个」串成链：
    # mujoco 启动 -> joint_state_broadcaster -> (sim_pid_controller + arm_controller)
    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            LaunchConfiguration("controller_manager_timeout"),
            "--switch-timeout",
            LaunchConfiguration("switch_timeout"),
            "--service-call-timeout",
            LaunchConfiguration("service_call_timeout"),
            "joint_state_broadcaster",
        ],
        output="screen",
    )

    # --activate-as-group：两个控制器一次性激活，避免中间态——arm_controller 的命令接口
    # 是仿真 PID 控制器的 reference interface（command_interface_prefix 指定），需要它先就位。
    controller_chain = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            LaunchConfiguration("controller_manager_timeout"),
            "--switch-timeout",
            LaunchConfiguration("switch_timeout"),
            "--service-call-timeout",
            LaunchConfiguration("service_call_timeout"),
            "--activate-as-group",
            "sim_pid_controller",
            PARAMS['controller_node'],
        ],
        output="screen",
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_path],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(LaunchConfiguration("show_rviz")),
        output="screen",
    )

    load_joint_state_broadcaster = RegisterEventHandler(
        OnProcessStart(
            target_action=mujoco,
            on_start=[
                LogInfo(msg="MuJoCo ros2_control node started, spawning joint_state_broadcaster"),
                joint_state_broadcaster,
            ],
        )
    )

    load_controller_chain = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster,
            on_exit=[
                LogInfo(msg="joint_state_broadcaster spawned, spawning arm controller chain"),
                controller_chain,
            ],
        )
    )

    # 若已有一个仿真正在运行，本 launch 会再造一个 controller_manager，于是 /clock 与
    # /joint_states 各有两个发布者、时间基准互相回退，robot_state_publisher 会刷
    # "Moved backwards in time, re-publishing joint transforms!"，所以这里先给一句提示。
    double_sim_hint = LogInfo(
        msg="[提示] 本 launch 会启动 MuJoCo + 控制器；若已有仿真/控制器在运行，请先停掉它再启动，"
        "否则两个 /clock 与 /joint_states 发布者会造成时间戳回退刷屏（本文件没有只跑任务的开关）。"
    )

    return LaunchDescription(
        [
            arm_type_arg(),
            mujoco_model_arg,
            urdf_path_arg,
            tool_axis_arg,
            OpaqueFunction(function=_resolve_arm_profile),
            headless_arg,
            floating_base_arg,
            controller_overlay_arg,
            show_rviz_arg,
            use_sim_time_arg,
            record_bag_arg,
            bag_dir_arg,
            controller_manager_timeout_arg,
            switch_timeout_arg,
            service_call_timeout_arg,
            double_sim_hint,
            robot_state_pub,
            mujoco,
            bag_record,
            load_joint_state_broadcaster,
            load_controller_chain,
            rviz2,
        ]
    )
