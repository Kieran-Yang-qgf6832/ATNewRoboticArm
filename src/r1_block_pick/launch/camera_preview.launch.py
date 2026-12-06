from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("realsense2_camera"), "launch", "rs_launch.py",
        ])),
        condition=IfCondition(LaunchConfiguration("start_camera")),
        launch_arguments={
            "enable_sync": "true",
            "align_depth.enable": "true",
            "rgb_camera.color_profile": "640x480x30",
            "depth_module.depth_profile": "640x480x30",
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("start_camera", default_value="true"),
        DeclareLaunchArgument("camera_pitch_deg", default_value="35.0",
                              description="镜头相对水平向下的角度，镜头保持横平"),
        DeclareLaunchArgument("camera_roi", default_value="",
                              description="可选识别区域 x,y,width,height，单位像素"),
        camera,
        Node(package="r1_block_pick", executable="block_detector", name="camera_block_detector",
             output="screen", parameters=[{
                 "camera_only": True,
                 "camera_pitch_deg": ParameterValue(LaunchConfiguration("camera_pitch_deg"), value_type=float),
                 "camera_roi": ParameterValue(LaunchConfiguration("camera_roi"), value_type=str),
             }], additional_env={"OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "2"}),
        Node(package="r1_block_pick", executable="block_preview", output="screen"),
    ])
