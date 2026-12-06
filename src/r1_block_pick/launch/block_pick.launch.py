from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = LaunchConfiguration("pick_config")
    use_sim_time = ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument("pick_config", default_value=PathJoinSubstitution([
            FindPackageShare("r1_block_pick"), "config", "block_pick.yaml",
        ])),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("show_preview", default_value="false",
                              description="打开天空块识别预览窗口"),
        Node(package="r1_block_pick", executable="block_detector", output="screen",
             parameters=[params, {"use_sim_time": use_sim_time}],
             additional_env={"OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "2"}),
        Node(package="r1_block_pick", executable="block_preview", output="screen",
             condition=IfCondition(LaunchConfiguration("show_preview"))),
    ])