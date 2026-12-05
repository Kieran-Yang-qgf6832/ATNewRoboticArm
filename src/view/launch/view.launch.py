"""一键启动 RealSense 相机 + 红色色块实时检测节点。

    ros2 launch view view.launch.py

只启动检测节点（相机已在别处跑）：

    ros2 launch view view.launch.py start_camera:=false

启动时直接给阈值（不必再敲 param set）：

    ros2 launch view view.launch.py h_low:=165 h_high:=12 s_low:=120

运行中改阈值同样生效：

    ros2 param set /red_quad_detector h_low 165

红蓝双拼 20cm 天块（主色红 + 次色蓝，两色都要可见）：

    ros2 launch view view.launch.py dual_color:=true \
        square_size_mm:=200 box_size_x_mm:=200 box_size_y_mm:=200 box_size_z_mm:=200 \
        min_area:=120 plane_min_points:=200

关掉深度分面（只做单面 PnP）：

    ros2 launch view view.launch.py face_split:=false

目标面 TF 与 TargetFace 消息在无图形环境（display:=false）下照常发布：

    ros2 topic echo /target_face
    ros2 run tf2_ros tf2_echo <彩色 frame_id> target_face

父帧优先取彩色消息的 header.frame_id，parent_frame_fallback 只是消息头为空时的兜底。

顶面模式（不管顶面可不可见，一律发布箱体顶面；每帧用 `world_frame` 的 TF 求世界「上」）：

    ros2 launch view view.launch.py target_face_mode:=top

占位相机外参：默认 publish_camera_tf:=true 会发布一条 `base_link -> camera_link` 静态 TF，
位姿取的正是 4dof 仿真场景（arm_model/model_4dof/scene_vision.xml）里相机的安装位置，
因此实机视觉看到的外参和仿真完全一致，不需要先做手眼标定就能用顶面模式。
它只是占位值：真做了标定（launch_pack/handeye.launch.py 发的也是同一对帧）之后要关掉，
否则两路发布器会抢同一个子帧：

    ros2 launch view view.launch.py publish_camera_tf:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (AndSubstitution, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from robot_contracts import PARAMS, TOPICS
from robot_contracts.camera_pose import sim_camera_link_pose


def _fmt(value):
    """格式化 TF 参数，顺手把 -0.0 抹成 0.0，命令行里好看。"""
    return '%.9f' % (value if abs(value) > 5e-10 else 0.0)


def generate_launch_description():
    rgb_profile = LaunchConfiguration('rgb_profile')
    depth_profile = LaunchConfiguration('depth_profile')
    align_depth = LaunchConfiguration('align_depth')
    start_camera = LaunchConfiguration('start_camera')
    start_detector = LaunchConfiguration('start_detector')
    display = LaunchConfiguration('display')
    face_split = LaunchConfiguration('face_split')

    declared_arguments = [
        DeclareLaunchArgument(
            'rgb_profile', default_value='848x480x30',
            description='彩色流 profile，格式 宽x高x帧率'),
        DeclareLaunchArgument(
            'depth_profile', default_value='848x480x30',
            description='深度流 profile，格式 宽x高x帧率'),
        DeclareLaunchArgument(
            'align_depth', default_value='true',
            description='发布对齐到彩色的深度话题（测距依赖它）'),
        DeclareLaunchArgument(
            'start_camera', default_value='true',
            description='是否同时启动 realsense2_camera'),
        DeclareLaunchArgument(
            'start_detector', default_value='true',
            description='是否同时启动红色色块检测节点'),
        DeclareLaunchArgument(
            'publish_camera_tf', default_value='true',
            description=(
                '发布与 4dof 仿真位姿一致的占位外参 base_link -> camera_link；'
                '真做过手眼标定后要置 false，否则会和 handeye.launch.py 抢同一对帧'
            )),
        DeclareLaunchArgument(
            'display', default_value='true',
            description='是否开 OpenCV 预览窗口'),
        DeclareLaunchArgument(
            'face_split', default_value='true',
            description='是否按深度分面（关闭则只做单面 PnP）'),
        DeclareLaunchArgument(
            'publish_target', default_value='true',
            description='是否发布目标面 TF 与 TargetFace 消息'),
        DeclareLaunchArgument(
            'parent_frame_fallback', default_value='camera_color_optical_frame',
            description='彩色消息头没有 frame_id 时的兜底父帧'),
        DeclareLaunchArgument(
            'child_frame_id', default_value=TOPICS['target_face'],
            description='目标面 TF 的子帧名'),
        DeclareLaunchArgument(
            'target_topic', default_value=TOPICS['target_face'],
            description='TargetFace 消息话题名'),
        DeclareLaunchArgument(
            'camera_axis', default_value='optical',
            description='父帧轴向约定，目前只支持 optical（X 右 Y 下 Z 前）'),
        DeclareLaunchArgument(
            'target_face_mode', default_value='frontal',
            description=(
                '目标面模式：frontal=选最正对相机的可见面；'
                'top=一律发布箱体顶面（需要 base_link 与相机的 TF，即手眼标定）'
            )),
        DeclareLaunchArgument(
            'world_frame', default_value='base_link',
            description=(
                '顶面模式的「上」参考系，必须是固定根（base_link/world），'
                '不能填随臂运动的 link4；需要它到相机光学系的 TF'
            )),
        DeclareLaunchArgument(
            'detector', default_value='red_quad',
            description=(
                '检测器二选一：red_quad=现有红色色块检测（默认）；'
                'r1_block=r1 RGB-D 分面检测（要求相机能看到箱体顶面）'
            )),
    ]

    # 参数名 -> (默认值, 说明, 类型)
    tunables = {
        'h_low': ('170', 'H 下限（H 用 OpenCV 原生 0~179）', int),
        'h_high': ('10', 'H 上限；小于下限即按色相环绕处理，红色就是 170~10', int),
        's_low': ('100', 'S 下限（0~255）', int),
        's_high': ('255', 'S 上限（0~255）', int),
        'v_low': ('70', 'V 下限（0~255）', int),
        'v_high': ('255', 'V 上限（0~255）', int),
        'dual_color': ('false', '是否识别红蓝双拼天块（两色都要可见）', bool),
        'secondary_h_low': ('95', '次色 H 下限（蓝色默认 95）', int),
        'secondary_h_high': ('135', '次色 H 上限（蓝色默认 135）', int),
        'secondary_s_low': ('180', '次色 S 下限（0~255）；调高可排除蓝灰背景', int),
        'secondary_s_high': ('255', '次色 S 上限（0~255）', int),
        'secondary_v_low': ('30', '次色 V 下限（0~255）', int),
        'secondary_v_high': ('255', '次色 V 上限（0~255）', int),
        'dual_color_min_ratio': ('0.15', '双拼目标中每种颜色的最小像素占比', float),
        'min_area': ('300', '轮廓最小面积（像素），滤掉噪点', int),
        'morph_kernel': ('5', '形态学核尺寸，0 表示不做开闭运算', int),
        'square_size_mm': ('350.0', '色块边长（毫米），PnP 的目标尺寸', float),
        'plane_min_points': ('600', '单个平面最少内点数', int),
        'box_size_x_mm': ('0.0', '箱体沿共用棱的边长（毫米），0 表示按测量', float),
        'box_size_y_mm': ('0.0', '箱体沿面 1 法线的边长（毫米），0 表示按测量', float),
        'box_size_z_mm': ('0.0', '箱体沿面 2 法线的边长（毫米），0 表示按测量', float),
        'single_face_max_reprojection_px': (
            '5.0', '单面反推箱体的最大 PnP 重投影误差（像素），0 表示不限制', float),
        'publish_rate': ('30.0', '检测与发布频率（Hz）', float),
        'target_switch_frames': ('5', '候选面连续占优多少帧后切换锁定', int),
        'target_angle_margin_deg': ('20.0', '同一物理面的法线夹角容差（度）', float),
        'target_center_margin_mm': ('80.0', '同一物理面的中心距容差（毫米）', float),
        'target_incidence_margin_deg': ('5.0', '候选面比锁定记录差多少度以上就拒绝切换', float),
        'target_lost_timeout_ms': ('200', '检测失效后继续广播旧 TF 的时长（毫秒）', int),
        'max_stamp_drift_s': ('5.0', '图像时间戳与节点时钟的最大偏差（秒）', float),
    }
    for name, (default, description, _) in tunables.items():
        declared_arguments.append(
            DeclareLaunchArgument(name, default_value=default, description=description))

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'
            ])
        ]),
        condition=IfCondition(start_camera),
        launch_arguments={
            'rgb_camera.color_profile': rgb_profile,
            'depth_module.depth_profile': depth_profile,
            'align_depth.enable': align_depth,
        }.items(),
    )

    # 占位相机外参：与仿真同一套数字（换算见 robot_contracts.camera_pose）。
    # 子帧用 camera_link 而不是光学帧——RealSense 驱动里光学帧已经有父帧
    # camera_color_frame，再挂一个父帧会把驱动那段 TF 覆盖掉。
    camera_tf_position, camera_tf_rotation = sim_camera_link_pose()
    camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_mount_tf',
        output='screen',
        condition=IfCondition(LaunchConfiguration('publish_camera_tf')),
        arguments=[
            '--x', _fmt(camera_tf_position[0]),
            '--y', _fmt(camera_tf_position[1]),
            '--z', _fmt(camera_tf_position[2]),
            '--qx', _fmt(camera_tf_rotation[0]),
            '--qy', _fmt(camera_tf_rotation[1]),
            '--qz', _fmt(camera_tf_rotation[2]),
            '--qw', _fmt(camera_tf_rotation[3]),
            '--frame-id', PARAMS['base_frame'],
            '--child-frame-id', 'camera_link',
        ],
    )

    parameters = {
        'display': ParameterValue(display, value_type=bool),
        'face_split': ParameterValue(face_split, value_type=bool),
        'publish_target': ParameterValue(LaunchConfiguration('publish_target'),
                                         value_type=bool),
        'parent_frame_fallback': LaunchConfiguration('parent_frame_fallback'),
        'child_frame_id': LaunchConfiguration('child_frame_id'),
        'target_topic': LaunchConfiguration('target_topic'),
        'camera_axis': LaunchConfiguration('camera_axis'),
        'target_face_mode': LaunchConfiguration('target_face_mode'),
        'world_frame': LaunchConfiguration('world_frame'),
    }
    for name, (_, _, value_type) in tunables.items():
        parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=value_type)

    detector_kind = LaunchConfiguration('detector')
    red_quad = Node(
        package='view',
        executable='red_quad_detector',
        name='red_quad_detector',
        output='screen',
        emulate_tty=True,
        condition=IfCondition(AndSubstitution(
            LaunchConfiguration('start_detector'),
            PythonExpression(["'", detector_kind, "' == 'red_quad'"]))),
        parameters=[parameters],
    )

    r1_block = Node(
        package='r1_block_pick',
        executable='block_detector',
        name='block_detector',
        output='screen',
        emulate_tty=True,
        additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '2'},
        condition=IfCondition(AndSubstitution(
            LaunchConfiguration('start_detector'),
            PythonExpression(["'", detector_kind, "' == 'r1_block'"]))),
        parameters=[{
            'use_sim_time': False,
            'color_topic': '/camera/camera/color/image_raw',
            'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
            'info_topic': '/camera/camera/color/camera_info',
            'image_qos': 'sensor',
            'world_frame': LaunchConfiguration('world_frame'),
            'child_frame_id': LaunchConfiguration('child_frame_id'),
            'target_topic': LaunchConfiguration('target_topic'),
            'parent_frame_fallback': LaunchConfiguration('parent_frame_fallback'),
            'camera_axis': LaunchConfiguration('camera_axis'),
            'publish_target': ParameterValue(
                LaunchConfiguration('publish_target'), value_type=bool),
            'publish_pose_array': False,
            'stamp_from_image': False,
            'publish_preview': True,
            'rectified_input': False,
        }],
    )

    return LaunchDescription(declared_arguments + [camera, camera_tf, red_quad, r1_block])
