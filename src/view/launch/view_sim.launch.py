"""仿真视觉链路：仿真相机 TF + 红色色块检测节点（只在 MuJoCo 仿真里用）。

实机请继续用 view.launch.py（RealSense），本文件不会启动任何真实硬件。

用法（三条命令，顺序无关，但仿真要先起来话题才有数据）：

    # 终端 1：用视觉场景启动仿真（scene_vision.xml 里有相机和红色箱子）
    ros2 launch launch_pack arm_controller_test_sim.launch.py \
        mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision.xml

    # 终端 2：仿真相机 TF + 检测节点
    ros2 launch view view_sim.launch.py

    # 终端 3：数值验收（退出码 0 = 通过）
    ros2 run view check_sim_vision

红蓝双拼 20cm 天块（场景与检测参数一起切换）：

    ros2 launch view view_sim.launch.py \
        scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_skyblock.xml \
        target_kind:=sky_block target_face_mode:=top

相机安装位姿在整个工程里只有 scene_vision.xml 一个来源：本 launch 启动时直接解析
该文件的 <camera> 元素（pos + xyaxes/quat），再发布 base_link -> vision_camera_link，
因此渲染用的位姿和算法用的 TF 是同一串数字，不会漂移。

坐标系：MuJoCo 相机帧是 X 右、Y 上、光轴沿 -Z；ROS 光学帧是 X 右、Y 下、光轴沿 +Z。
两者只差一个绕 X 的 180°，所以第二段静态 TF 永久固定为 q=(1, 0, 0, 0)，不含任何
可调参数。检测节点只接受 optical 父帧（camera_axis=optical），父帧不对会直接禁用
目标 TF。

注意：本 launch 不启动仿真，也不持有时钟源。检测节点刻意关闭 use_sim_time，改用
stamp_from_image=true 直接拿图像的仿真时间戳发 TF——mujoco_ros2_control 的 /clock
是 500 Hz，rclpy 的 TimeSource 订阅它单这一项就吃掉约一个核，检测主循环会从 30 Hz
掉到 1 Hz 量级（见 detector.py 中 stamp_from_image 的注释）。
"""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from robot_contracts.camera_pose import quat_from_xyaxes

# 相机名必须与 scene_vision.xml 的 <camera name="..."> 一致
CAMERA_NAME = 'vision_camera'
BASE_FRAME = 'base_link'
LINK_FRAME = 'vision_camera_link'
OPTICAL_FRAME = 'vision_camera_optical_frame'

# 仿真话题；与 ros2_controller.yaml 里 vision_camera_plugin 的配置必须一致
COLOR_TOPIC = '/vision_camera/color'
INFO_TOPIC = '/vision_camera/camera_info'
DEPTH_TOPIC = '/vision_camera/depth'


def _parse_camera(root, name):
    """在已展开的 XML 树里找 camera，返回 (pos, quat, 父帧) 或 None。"""
    def find_parent(node):
        for child in list(node):
            if child.tag == 'camera' and child.get('name') == name:
                return node
            found = find_parent(child)
            if found is not None:
                return found
        return None

    parent = find_parent(root)
    if parent is None:
        return None
    if parent.tag == 'worldbody':
        parent_frame = BASE_FRAME
    else:
        parent_frame = parent.get('name')
        if not parent_frame:
            raise ValueError('camera %s 的父 body 没有 name，无法生成 TF 父帧' % name)
    camera = next(child for child in parent
                  if child.tag == 'camera' and child.get('name') == name)
    pos = [float(value) for value in camera.get('pos', '0 0 0').split()]
    if len(pos) != 3:
        raise ValueError('camera %s 的 pos 必须是 3 个数' % name)
    if camera.get('quat') is not None:
        quat = [float(value) for value in camera.get('quat').split()]
    elif camera.get('xyaxes') is not None:
        values = [float(value) for value in camera.get('xyaxes').split()]
        if len(values) != 6:
            raise ValueError('camera %s 的 xyaxes 必须是 6 个数' % name)
        quat = quat_from_xyaxes(values[:3], values[3:])
    else:
        raise ValueError(
            'camera %s 需要显式写 quat 或 xyaxes；euler/axisangle/zaxis 未被本 launch '
            '支持，避免静默按单位朝向处理而发布错误的 TF' % name)
    if len(quat) != 4:
        raise ValueError('camera %s 的 quat 必须是 4 个数' % name)
    return pos, quat, parent_frame


def _camera_pose(scene_path, name, seen=None):
    """在 MJCF 及其 include 文件里找相机，返回 (pos, quat, 父帧)。

    MJCF 的 include 是文本展开，MuJoCo 里的相机可能定义在被 include 的
    机械臂文件中（eye-in-hand 就是这种结构）。这里递归展开，保证渲染与 TF
    用的是同一份数值。
    """
    seen = set() if seen is None else seen
    path = os.path.abspath(scene_path)
    if path in seen:
        raise RuntimeError('MJCF include 出现循环：%s' % path)
    seen.add(path)
    root = ET.parse(path).getroot()
    found = _parse_camera(root, name)
    if found is not None:
        return found
    for include in root.iter('include'):
        relative = include.get('file')
        if not relative:
            continue
        child = os.path.join(os.path.dirname(path), relative)
        if not os.path.isfile(child):
            continue
        try:
            return _camera_pose(child, name, seen)
        except RuntimeError:
            continue
    raise RuntimeError('在 %s 及其 include 里找不到 camera name="%s"'
                       % (scene_path, name))


def _launch_setup(context, arm_model_share):
    scene_path = LaunchConfiguration('scene_path').perform(context)
    position, rotation, camera_parent = _camera_pose(scene_path, CAMERA_NAME)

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

    # 第一段：MuJoCo 相机位姿，从场景文件原样搬运
    mount_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='vision_camera_mount_tf',
        arguments=[
            '--x', '%.9f' % position[0],
            '--y', '%.9f' % position[1],
            '--z', '%.9f' % position[2],
            '--qx', '%.9f' % rotation[0],
            '--qy', '%.9f' % rotation[1],
            '--qz', '%.9f' % rotation[2],
            '--qw', '%.9f' % rotation[3],
            '--frame-id', camera_parent,
            '--child-frame-id', LINK_FRAME,
        ],
        output='screen',
    )

    # 第二段：MuJoCo 相机帧 -> ROS 光学帧，永久固定绕 X 转 180°
    optical_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='vision_camera_optical_tf',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--qx', '1', '--qy', '0', '--qz', '0', '--qw', '0',
            '--frame-id', LINK_FRAME,
            '--child-frame-id', OPTICAL_FRAME,
        ],
        output='screen',
    )

    detector_kind = LaunchConfiguration('detector')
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
            # 世界「上」的来源：本 launch 已经把 base_link -> 相机 的静态 TF
            # 发出来了，检测节点据此把世界 +Z 变到相机系（顶面模式用）
            'world_frame': BASE_FRAME,
            **sky_params,
        }],
    )

    # r1 的检测结果直接发布 /target_face 与同名 TF；父帧是图像光学帧，
    # 世界坐标由 base_link -> link4 -> 光学帧这条 TF 链补上。
    r1_block = Node(
        package='r1_block_pick',
        executable='block_detector',
        name='block_detector',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(
            PythonExpression(["'", detector_kind, "' == 'r1_block'"])),
        additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '2'},
        parameters=[{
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

    return [mount_tf, optical_tf, red_quad, r1_block]


def generate_launch_description():
    arm_model_share = get_package_share_directory('arm_model')

    scene_path_arg = DeclareLaunchArgument(
        'scene_path',
        default_value=os.path.join(arm_model_share, 'model', 'scene_vision.xml'),
        description='含 <camera name="vision_camera"> 的 MJCF 场景；相机 TF 直接从这里解析')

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
            '检测器二选一：red_quad=现有红色色块检测（默认）；'
            'r1_block=r1 RGB-D 分面检测（要求场景相机能看到箱体顶面）'
        ))

    return LaunchDescription([
        scene_path_arg,
        display_arg,
        target_face_mode_arg,
        target_kind_arg,
        detector_arg,
        OpaqueFunction(function=_launch_setup, args=[arm_model_share]),
    ])
