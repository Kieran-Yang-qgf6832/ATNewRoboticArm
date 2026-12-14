"""一键启动 RealSense 相机 + 红色色块实时检测节点。

    ros2 launch view view.launch.py

只启动检测节点（相机已在别处跑）：

    ros2 launch view view.launch.py start_camera:=false

启动时直接给阈值（不必再敲 param set）：

    ros2 launch view view.launch.py h_low:=165 h_high:=12 s_low:=120

运行中改阈值同样生效：

    ros2 param set /red_quad_detector h_low 165

红蓝双拼 20cm 天块（主色红 + 次色蓝，两色都要可见；一个参数即可）：

    ros2 launch view view.launch.py target_kind:=sky_block

抓取需要发布箱体顶面时仍传 target_face_mode:=top：

    ros2 launch view view.launch.py target_kind:=sky_block target_face_mode:=top

关掉深度分面（只做单面 PnP）：

    ros2 launch view view.launch.py face_split:=false

目标面 TF 与 TargetFace 消息在无图形环境（display:=false）下照常发布：

    ros2 topic echo /target_face
    ros2 run tf2_ros tf2_echo <彩色 frame_id> target_face

父帧优先取彩色消息的 header.frame_id，parent_frame_fallback 只是消息头为空时的兜底。

顶面模式（不管顶面可不可见，一律发布箱体顶面；每帧用 `world_frame` 的 TF 求世界「上」）：

    ros2 launch view view.launch.py target_face_mode:=top

切换到 r1 RGB-D 分面检测器；camera_only 只出预览、不发布 TargetFace/TF：

    ros2 launch view view.launch.py detector:=r1_block
    ros2 launch view view.launch.py detector:=r1_block camera_only:=true
    ros2 run view r1_block_preview   # 主检测器已在跑时另开叠加图窗口

切换到 usb_stereo 双目检测器（实机两路话题与光学帧 TF 由外部相机驱动提供）：

    ros2 launch view view.launch.py detector:=usb_stereo \\
        left_color_topic:=/cam_left/color right_color_topic:=/cam_right/color \\
        usb_calibration_file:=/abs/stereo_calibration.json

相机 TF 由 view/camera_tf_broadcaster 统一发布，用 camera_tf_source 选数据源：

    manual   读 arm_controller/config/arms/<arm_type>.yaml 的 camera 段（默认）
    handeye  读 easy_handeye2 的 .calib
    none     外部已有发布器，本 launch 不发相机 TF

实机默认发布 `link4 -> camera_link`，光学段由 RealSense 驱动补上：

    ros2 launch view view.launch.py camera_tf_source:=manual
    ros2 launch view view.launch.py camera_tf_source:=handeye \\
        calib_file:=/abs/path/xxx.calib
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetLaunchConfiguration)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (AndSubstitution, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare
from robot_contracts import TOPICS


# 参数名 -> (默认值, 说明, 类型)
TUNABLES = {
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


def _launch_setup(context):
    """按 target_kind 生成检测器节点；sky_block 用一组参数覆盖默认红箱配置。"""
    arm_type = LaunchConfiguration('arm_type').perform(context).strip()
    extrinsics_file = LaunchConfiguration('extrinsics_file').perform(context).strip()
    if not extrinsics_file:
        extrinsics_file = os.path.join(
            get_package_share_directory('arm_controller'), 'config', 'arms',
            f'{arm_type}.yaml')
    resolved = [SetLaunchConfiguration('resolved_extrinsics_file', extrinsics_file)]

    target_kind = LaunchConfiguration('target_kind').perform(context).strip().lower()
    if target_kind == 'sky_block':
        sky_params: dict[str, object] = {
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
    else:
        sky_params = {}

    parameters = {
        'display': ParameterValue(LaunchConfiguration('display'), value_type=bool),
        'face_split': ParameterValue(LaunchConfiguration('face_split'), value_type=bool),
        'publish_target': ParameterValue(LaunchConfiguration('publish_target'),
                                         value_type=bool),
        'parent_frame_fallback': LaunchConfiguration('parent_frame_fallback'),
        'child_frame_id': LaunchConfiguration('child_frame_id'),
        'target_topic': LaunchConfiguration('target_topic'),
        'camera_axis': LaunchConfiguration('camera_axis'),
        'target_face_mode': LaunchConfiguration('target_face_mode'),
        'world_frame': LaunchConfiguration('world_frame'),
    }
    for name, (_, _, value_type) in TUNABLES.items():
        parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=value_type)
    parameters.update(sky_params)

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

    r1_config = PathJoinSubstitution([
        FindPackageShare('view'), 'config', 'r1_block', 'block_pick.yaml'])
    r1_block = Node(
        package='view',
        executable='r1_block_detector',
        name='r1_block_detector',
        output='screen',
        emulate_tty=True,
        additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'},
        condition=IfCondition(AndSubstitution(
            LaunchConfiguration('start_detector'),
            PythonExpression(["'", detector_kind, "' == 'r1_block'"]))),
        # YAML 提供默认话题/帧名，launch 参数在其后覆盖。
        parameters=[ParameterFile(r1_config), {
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
            'camera_only': ParameterValue(
                LaunchConfiguration('camera_only'), value_type=bool),
            'camera_pitch_deg': ParameterValue(
                LaunchConfiguration('camera_pitch_deg'), value_type=float),
            'camera_roi': LaunchConfiguration('camera_roi'),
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
        condition=IfCondition(AndSubstitution(
            LaunchConfiguration('start_detector'),
            PythonExpression(["'", detector_kind, "' == 'usb_stereo'"]))),
        additional_env={'USB_VIEW_ROOT': usb_view_root,
                        'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'},
        parameters=[ParameterFile(usb_config), {
            'left_color_topic': LaunchConfiguration('left_color_topic'),
            'right_color_topic': LaunchConfiguration('right_color_topic'),
            'left_info_topic': LaunchConfiguration('left_info_topic'),
            'right_info_topic': LaunchConfiguration('right_info_topic'),
            'left_optical_frame': LaunchConfiguration('left_optical_frame'),
            'right_optical_frame': LaunchConfiguration('right_optical_frame'),
            'world_frame': LaunchConfiguration('world_frame'),
            'publish_target': ParameterValue(
                LaunchConfiguration('publish_target'), value_type=bool),
            'big_face_mode': LaunchConfiguration('big_face_mode'),
            'calibration_file': LaunchConfiguration('usb_calibration_file'),
        }],
    )

    return resolved + [red_quad, r1_block, usb_stereo]


def generate_launch_description():
    rgb_profile = LaunchConfiguration('rgb_profile')
    depth_profile = LaunchConfiguration('depth_profile')
    align_depth = LaunchConfiguration('align_depth')
    start_camera = LaunchConfiguration('start_camera')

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
            'arm_type', default_value='6dof',
            description='机械臂型号：决定 manual 相机外参来自哪份臂型配置'),
        DeclareLaunchArgument(
            'camera_tf_source', default_value='manual',
            description=(
                '相机 TF 源：manual=读臂型配置 camera 段；'
                'handeye=读 calib_file/.calib；none=外部已有发布器'
            )),
        DeclareLaunchArgument(
            'extrinsics_file',
            default_value='',
            description='manual 源外参文件；留空时按 arm_type 读臂型总配置'),
        DeclareLaunchArgument(
            'calib_file', default_value='',
            description='handeye 源的 .calib 路径；留空则按 handeye_name 在工作区查找'),
        DeclareLaunchArgument(
            'handeye_name', default_value='arm5dof_realsense',
            description='handeye 源的标定名，用于查找 .ros/easy_handeye2/<name>.calib'),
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
            'target_kind', default_value='red_cube',
            description=(
                '视觉目标类型：red_cube=默认 35cm 红箱；'
                'sky_block=20cm 红蓝双拼天块（一键套用双色分割与 200mm 尺寸）'
            )),
        DeclareLaunchArgument(
            'detector', default_value='red_quad',
            description=(
                '检测器三选一：red_quad=现有红色色块检测（默认）；'
                'r1_block=r1 RGB-D 分面检测；usb_stereo=双目识别，'
                '实机需外部发布两路相机话题与光学帧 TF'
            )),
        DeclareLaunchArgument(
            'camera_only', default_value='false',
            description='r1_block 专用：只出预览、不发布 TargetFace/TF'),
        DeclareLaunchArgument(
            'camera_pitch_deg', default_value='35.0',
            description='r1_block camera_only 预览的镜头俯角（度）'),
        DeclareLaunchArgument(
            'camera_roi', default_value='',
            description='r1_block 可选识别区域 x,y,width,height（像素）'),
        DeclareLaunchArgument(
            'left_color_topic', default_value='/cam_left/color',
            description='usb_stereo 左目彩色话题'),
        DeclareLaunchArgument(
            'right_color_topic', default_value='/cam_right/color',
            description='usb_stereo 右目彩色话题'),
        DeclareLaunchArgument(
            'left_info_topic', default_value='/cam_left/camera_info',
            description='usb_stereo 左目内参话题'),
        DeclareLaunchArgument(
            'right_info_topic', default_value='/cam_right/camera_info',
            description='usb_stereo 右目内参话题'),
        DeclareLaunchArgument(
            'left_optical_frame', default_value='cam_left_optical_frame',
            description='usb_stereo 左目光学帧（TargetFace/TF 的父帧）'),
        DeclareLaunchArgument(
            'right_optical_frame', default_value='cam_right_optical_frame',
            description='usb_stereo 右目光学帧'),
        DeclareLaunchArgument(
            'usb_calibration_file', default_value='',
            description='usb_stereo 实机双目标定 JSON；留空则按 CameraInfo+TF 推导'),
        DeclareLaunchArgument(
            'big_face_mode', default_value='layered',
            description=(
                'usb_stereo 大地块选面：layered=最底层（含单层）发顶面、'
                '其余层发最朝向基座的侧面；frontal=最正对相机的可见面'
            )),
    ]

    for name, (default, description, _) in TUNABLES.items():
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

    # 相机 TF 统一由 camera_tf_broadcaster 发布；source 单值枚举避免手动外参
    # 和手眼标定同时抢 camera_link。
    camera_tf = Node(
        package='view',
        executable='camera_tf_broadcaster',
        name='camera_tf_broadcaster',
        output='screen',
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('camera_tf_source'), "' != 'none'"])),
        parameters=[{
            'source': LaunchConfiguration('camera_tf_source'),
            'extrinsics_file': LaunchConfiguration('resolved_extrinsics_file'),
            'arm_type': LaunchConfiguration('arm_type'),
            'calib_file': LaunchConfiguration('calib_file'),
            'handeye_name': LaunchConfiguration('handeye_name'),
        }],
    )

    return LaunchDescription(declared_arguments + [
        OpaqueFunction(function=_launch_setup), camera, camera_tf])
