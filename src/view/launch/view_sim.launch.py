"""仿真视觉链路：相机 TF + 红色色块检测节点（只在 MuJoCo 仿真里用）。

实机请继续用 view.launch.py（RealSense），本文件不会启动任何真实硬件。

相机 TF 由 view/camera_tf_broadcaster 的 ``source:=mjcf`` 统一发布，帧名与实机
对齐：``父 body -> camera_link -> camera_color_optical_frame``。仿真场景里相机
定义在哪个 body（worldbody 或 link4），父帧就自动取哪个；相机位姿直接解析
MJCF 的 ``<camera pos/quat/xyaxes>``，渲染和算法用同一串数字。

用法（三条命令，顺序无关，但仿真要先起来话题才有数据）：

    # 终端 1：用视觉场景启动仿真（scene_vision.xml 里有相机和红色箱子）
    ros2 launch launch_pack arm_controller_test_sim.launch.py \
        mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision.xml

    # 终端 2：仿真相机 TF + 检测节点
    ros2 launch view view_sim.launch.py

    # 终端 3：数值验收（退出码 0 = 通过）
    ros2 run view check_sim_vision

双目检测器（仿真场景需换成 scene_vision_stereo.xml）：
    ros2 launch launch_pack arm_controller_test_sim.launch.py \
        mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo.xml
    ros2 launch view view_sim.launch.py \
        detector:=usb_stereo \
        scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo.xml

红蓝双拼 20cm 天块（场景与检测参数一起切换）：

    ros2 launch view view_sim.launch.py \
        scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_skyblock.xml \
        target_kind:=sky_block target_face_mode:=top

坐标系：MuJoCo 相机帧是 X 右、Y 上、光轴沿 -Z；ROS 光学帧是 X 右、Y 下、光轴
沿 +Z。两者只差一个绕 X 的 180°，由 camera_tf_broadcaster 在 ``camera_link ->
camera_color_optical_frame`` 这一段固定承担。检测节点只接受 optical 父帧，
父帧不对会直接禁用目标 TF。

注意：本 launch 不启动仿真，也不持有时钟源。检测节点刻意关闭 use_sim_time，
改用 stamp_from_image=true 直接拿图像的仿真时间戳发 TF——mujoco_ros2_control 的
/clock 是 500 Hz，rclpy 的 TimeSource 订阅它单这一项就吃掉约一个核，检测主循环
会从 30 Hz 掉到 1 Hz 量级（见 detector.py 中 stamp_from_image 的注释）。
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare

# 相机名必须与 scene_vision.xml 的 <camera name="..."> 一致
CAMERA_NAME = 'vision_camera'
BASE_FRAME = 'base_link'
CHILD_FRAME = 'camera_link'
OPTICAL_FRAME = 'camera_color_optical_frame'

# 仿真话题；与臂型总配置 control.common 里 vision_camera_plugin 的配置必须一致
COLOR_TOPIC = '/vision_camera/color'
INFO_TOPIC = '/vision_camera/camera_info'
DEPTH_TOPIC = '/vision_camera/depth'

# usb_stereo 双目场景：两台相机名与 scene_vision_stereo.xml 一致
STEREO_LEFT = 'cam_left'
STEREO_RIGHT = 'cam_right'
STEREO_LEFT_OPTICAL = 'cam_left_optical_frame'
STEREO_RIGHT_OPTICAL = 'cam_right_optical_frame'


def _launch_setup(context):
    scene_path = LaunchConfiguration('scene_path').perform(context)

    # target_kind 只在这里翻译成一组检测参数：默认 35cm 红箱保持原样，
    # sky_block 则套用 20cm 红蓝双拼的分割/尺寸/分面参数。
    target_kind = LaunchConfiguration('target_kind').perform(context).strip().lower()
    sky_params: dict[str, object] = {}
    if target_kind == 'sky_block':
        sky_params = {
            'dual_color': True,
            'secondary_h_low': 95,
            'secondary_h_high': 135,
            'secondary_s_low': 180,
            'secondary_s_high': 255,
            'secondary_v_low': 30,
            'secondary_v_high': 255,
            'dual_color_min_ratio': 0.15,
            'square_size_mm': 200.0,
            'box_size_x_mm': 200.0,
            'box_size_y_mm': 200.0,
            'box_size_z_mm': 200.0,
            'min_area': 120,
            'plane_min_points': 200,
        }
    elif target_kind != 'red_cube':
        raise RuntimeError('target_kind 只支持 red_cube / sky_block（收到 %r）'
                           % target_kind)

    detector_kind = LaunchConfiguration('detector')

    # 相机 TF：从 MJCF（含 include）解析相机位姿，父帧取相机所在 body。
    # 双目场景改用两台独立广播器，避免与单目相机争同一个 camera_link。
    camera_tf = Node(
        package='view',
        executable='camera_tf_broadcaster',
        name='camera_tf_broadcaster',
        output='screen',
        condition=IfCondition(
            PythonExpression(["'", detector_kind, "' != 'usb_stereo'"])),
        parameters=[{
            'source': 'mjcf',
            'scene_path': scene_path,
            'camera_name': LaunchConfiguration('camera_name'),
            'child_frame': CHILD_FRAME,
            'optical_frame': OPTICAL_FRAME,
        }],
    )

    stereo_tf_condition = IfCondition(
        PythonExpression(["'", detector_kind, "' == 'usb_stereo'"]))
    stereo_tf = []
    for camera_name, optical_frame in (
            (STEREO_LEFT, STEREO_LEFT_OPTICAL),
            (STEREO_RIGHT, STEREO_RIGHT_OPTICAL)):
        stereo_tf.append(Node(
            package='view',
            executable='camera_tf_broadcaster',
            name='camera_tf_broadcaster_' + camera_name,
            output='screen',
            condition=stereo_tf_condition,
            parameters=[{
                'source': 'mjcf',
                'scene_path': scene_path,
                'camera_name': camera_name,
                'child_frame': camera_name + '_link',
                'optical_frame': optical_frame,
            }],
        ))
    red_quad = Node(
        package='view',
        executable='red_quad_detector',
        name='red_quad_detector',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(
            PythonExpression(["'", detector_kind, "' == 'red_quad'"])),
        parameters=[{
            # 刻意**不**用 use_sim_time：mujoco_ros2_control 以物理频率（500 Hz）
            # 发布 /clock，rclpy 的 TimeSource 订阅它仅这一项就占约一个核（实测
            # 空节点 106% CPU vs 1%），GIL 争用会把检测主循环从 30 Hz 压到 1.3 Hz。
            # 仿真时间由图像 header.stamp 提供，stamp_from_image=true 直接拿它发 TF。
            'use_sim_time': False,
            'stamp_from_image': True,
            # 相机插件是 depth=1 的 reliable 发布，best-effort 订阅会丢到 5~7 Hz，
            # 深度帧经常超过 max_depth_age，分面退化为单面（实测 mode=single）
            'image_qos': 'reliable',
            'color_topic': COLOR_TOPIC,
            'camera_info_topic': INFO_TOPIC,
            'aligned_depth_topic': DEPTH_TOPIC,
            'parent_frame_fallback': OPTICAL_FRAME,
            'display': LaunchConfiguration('display'),
            'target_face_mode': LaunchConfiguration('target_face_mode'),
            # 世界「上」的来源：camera_tf_broadcaster 已经把相机链固定到 link4，
            # 这里再通过 robot_state_publisher 的 base_link -> link4 动态链接上。
            'world_frame': BASE_FRAME,
            **sky_params,
        }],
    )

    # r1 的检测结果直接发布 /target_face 与同名 TF；父帧是图像光学帧，
    # 世界坐标由 base_link -> 相机链的 TF 补上。
    r1_config = PathJoinSubstitution([
        FindPackageShare('view'), 'config', 'r1_block', 'block_pick.yaml'])
    r1_block = Node(
        package='view',
        executable='r1_block_detector',
        name='r1_block_detector',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(
            PythonExpression(["'", detector_kind, "' == 'r1_block'"])),
        additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'},
        # YAML 提供默认话题/帧名，下面的仿真参数在其后覆盖。
        parameters=[ParameterFile(r1_config), {
            # 图像时间戳就是仿真时间；不要开 use_sim_time 去订阅 500 Hz /clock。
            'use_sim_time': False,
            'color_topic': COLOR_TOPIC,
            'depth_topic': DEPTH_TOPIC,
            'info_topic': INFO_TOPIC,
            'image_qos': 'reliable',
            'world_frame': BASE_FRAME,
            'child_frame_id': 'target_face',
            'target_topic': 'target_face',
            'parent_frame_fallback': OPTICAL_FRAME,
            'camera_axis': 'optical',
            'publish_target': True,
            'publish_pose_array': False,
            'stamp_from_image': True,
            'publish_preview': True,
            'rectified_input': False,
        }],
    )

    usb_config = PathJoinSubstitution([
        FindPackageShare('view'), 'config', 'usb_stereo', 'detector.yaml'])
    usb_view_root = os.path.join(get_package_share_directory('view'), 'usb_view')
    usb_stereo = Node(
        package='view',
        executable='usb_stereo_detector',
        name='usb_stereo_detector',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(
            PythonExpression(["'", detector_kind, "' == 'usb_stereo'"])),
        additional_env={'USB_VIEW_ROOT': usb_view_root,
                        'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'},
        parameters=[ParameterFile(usb_config), {
            'left_color_topic': '/cam_left/color',
            'right_color_topic': '/cam_right/color',
            'left_info_topic': '/cam_left/camera_info',
            'right_info_topic': '/cam_right/camera_info',
            'left_optical_frame': STEREO_LEFT_OPTICAL,
            'right_optical_frame': STEREO_RIGHT_OPTICAL,
            'world_frame': BASE_FRAME,
            'image_qos': 'reliable',
            # 仿真图像是仿真时间，节点关闭 use_sim_time，直接信任图像时间戳。
            'stamp_from_image': True,
            'calibration_file': LaunchConfiguration('usb_calibration_file'),
            'big_face_mode': LaunchConfiguration('big_face_mode'),
            'display': LaunchConfiguration('display'),
        }],
    )

    return [camera_tf] + stereo_tf + [red_quad, r1_block, usb_stereo]


def generate_launch_description():
    arm_model_share = get_package_share_directory('arm_model')
    view_share = get_package_share_directory('view')

    scene_path_arg = DeclareLaunchArgument(
        'scene_path',
        default_value=os.path.join(arm_model_share, 'model', 'scene_vision.xml'),
        description='含 <camera name="vision_camera"> 的 MJCF 场景；相机 TF 从它解析')

    camera_name_arg = DeclareLaunchArgument(
        'camera_name', default_value=CAMERA_NAME,
        description='MJCF 里的相机名；必须与 <camera name="..."> 一致')

    display_arg = DeclareLaunchArgument(
        'display', default_value='true',
        description='是否开 OpenCV 预览窗口（无图形环境时检测与发布照常运行）')

    target_face_mode_arg = DeclareLaunchArgument(
        'target_face_mode', default_value='frontal',
        description=(
            '目标面模式：frontal=选最正对相机的可见面；'
            'top=不管顶面可不可见，一律发布箱体顶面（4dof 抓块用 top）'
        ))

    target_kind_arg = DeclareLaunchArgument(
        'target_kind', default_value='red_cube',
        description=(
            '目标类型：red_cube=默认 35cm 红色立方体；'
            'sky_block=20cm 红蓝双拼天块（自动设置双色分割与 200mm 尺寸）'
        ))

    detector_arg = DeclareLaunchArgument(
        'detector', default_value='red_quad',
        description=(
            '检测器三选一：red_quad=现有红色色块检测（默认）；'
            'r1_block=r1 RGB-D 分面检测；usb_stereo=双目识别，'
            '需配套 scene_vision_stereo.xml 与两台 cam_left/cam_right 相机'
        ))

    usb_calibration_file_arg = DeclareLaunchArgument(
        'usb_calibration_file',
        default_value=os.path.join(
            view_share, 'config', 'usb_stereo', 'stereo_calibration_sim.json'),
        description=(
            'usb_stereo 的双目标定 JSON；仿真默认用场景相机生成的理想标定，'
            '传空字符串则退回 CameraInfo + TF'))

    big_face_mode_arg = DeclareLaunchArgument(
        'big_face_mode', default_value='layered',
        description=(
            'usb_stereo 大地块选面：layered=最底层（含单层）发顶面、'
            '其余层发最朝向基座的侧面；frontal=最正对相机的可见面'))

    return LaunchDescription([
        scene_path_arg,
        camera_name_arg,
        display_arg,
        target_face_mode_arg,
        target_kind_arg,
        detector_arg,
        usb_calibration_file_arg,
        big_face_mode_arg,
        OpaqueFunction(function=_launch_setup),
    ])
