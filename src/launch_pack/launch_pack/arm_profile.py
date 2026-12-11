"""Load per-arm configuration and expand it into ROS 2 launch parameters.

机械臂本体配置集中在 arm_controller/config/arms/<arm_type>.yaml：
模型/关节/标定/工具轴/相机，以及 control.common + control.sim/real。
launch 按臂型和 sim/real 模式合成完整的 controller_manager 参数文件。
"""

import os
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
import yaml

DEFAULT_ARM_TYPE = '6dof'
REQUIRED_KEYS = (
    'arm_type',
    'model',
    'joints',
    'sim_pid_joints',
    'end_effector_frame',
    'task_mapping',
    'tasks_config',
    'tool_axis',
    'calibration',
    'camera',
    'control',
)
TOOL_AXES = (
    'plus_x', 'minus_x', 'plus_y', 'minus_y', 'plus_z', 'minus_z',
)


def arm_type_arg():
    """Return the shared arm type switch; 6dof keeps old commands unchanged."""
    return DeclareLaunchArgument(
        'arm_type',
        default_value=DEFAULT_ARM_TYPE,
        description='机械臂型号：6dof（默认）或 4dof；决定模型、标定与任务映射',
    )


def _arm_config_dir():
    return Path(get_package_share_directory('arm_controller')) / 'config' / 'arms'


def _validate_profile(profile, path):
    tool_axis = profile['tool_axis']
    if tool_axis not in TOOL_AXES:
        raise RuntimeError(
            f'臂型配置 {path} 的 tool_axis={tool_axis!r} 非法，只允许 {", ".join(TOOL_AXES)}'
        )
    if profile['task_mapping'] == 'xz_axis2d' and tool_axis != 'minus_x':
        raise RuntimeError(
            f'臂型配置 {path}: xz_axis2d 只支持 tool_axis=minus_x，收到 {tool_axis!r}'
        )
    if profile.get('box_move_tool_axis', True):
        # box_move 任意 tool_axis 都按「工具轴 -> 面 +Z」对齐，但只有能控姿态的
        # 映射才会执行这条约束；xyz_q4 / xz_axis2d 会忽略姿态，必须在启动前拒绝。
        mappings = [profile['task_mapping']]
        real_mapping = profile.get('control', {}).get('real', {}).get('task_mapping')
        if real_mapping is not None:
            mappings.append(real_mapping)
        unsupported = [m for m in mappings if m not in ('full_6dof', 'tool_axis_5d')]
        if unsupported:
            raise RuntimeError(
                f'臂型配置 {path}: box_move_tool_axis=true 需要能控姿态的 task_mapping'
                f'（full_6dof / tool_axis_5d），收到 {", ".join(unsupported)}'
            )


def load_arm_profile(arm_type):
    """Load arm_controller/config/arms/<arm_type>.yaml."""
    path = _arm_config_dir() / f'{arm_type}.yaml'
    if not path.is_file():
        raise RuntimeError(f'未找到臂型配置：{path}')
    profile = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(profile, dict):
        raise RuntimeError(f'臂型配置不是映射：{path}')
    missing = [key for key in REQUIRED_KEYS if key not in profile]
    if missing:
        missing_text = ', '.join(missing)
        raise RuntimeError(f'臂型配置 {path} 缺字段：{missing_text}')
    if profile['arm_type'] != arm_type:
        raise RuntimeError(
            f'臂型配置名称不一致：文件名 {arm_type}，内容 {profile["arm_type"]}'
        )
    _validate_profile(profile, path)
    return profile


def _deep_merge(base, override):
    """Return a recursive merge; values in override win."""
    result = dict(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = _deep_merge(result[key], value)
        else:
            result[key] = value
    return result


def build_ros_parameters(profile, mode='sim'):
    """Return a complete ROS 2 parameter file mapping for controller_manager."""
    if mode not in ('sim', 'real'):
        raise RuntimeError(f'未知臂型模式 {mode!r}（只允许 sim / real）')
    control = profile['control']
    params = _deep_merge(control.get('common', {}), control.get(mode, {}))

    controller = params.setdefault('controller_manager', {}).setdefault('ros__parameters', {})
    controller.setdefault('joint_state_broadcaster', {})['type'] = \
        'joint_state_broadcaster/JointStateBroadcaster'
    controller.setdefault('sim_pid_controller', {})['type'] = 'arm_controller/SimPidController'
    controller.setdefault('arm_controller', {})['type'] = 'arm_controller/ArmController'

    sim_pid = params.setdefault('sim_pid_controller', {}).setdefault('ros__parameters', {})
    sim_pid['joints'] = list(profile['sim_pid_joints'])

    arm_params = params.setdefault('arm_controller', {}).setdefault('ros__parameters', {})
    arm_params.update({
        'joints': list(profile['joints']),
        'end_effector_frame': profile['end_effector_frame'],
        'tool_axis': profile['tool_axis'],
    })
    # 实机可以覆盖 task_mapping（6dof: full_6dof -> tool_axis_5d）。
    arm_params.setdefault('task_mapping', profile['task_mapping'])
    capabilities = profile.get('capabilities', {})
    arm_params.setdefault('base_comp_capable', bool(capabilities.get('base_comp', True)))
    arm_params.setdefault('base_ff_capable', bool(capabilities.get('base_ff', True)))
    if profile.get('urdf_path'):
        arm_params['urdf_path'] = profile['urdf_path']
    return params


def write_arm_parameters_file(profile, mode='sim', prefix='arm_full_params_'):
    """Write the merged parameters to a temp YAML path for ParameterFile."""
    handle, path = tempfile.mkstemp(prefix=prefix, suffix='.yaml')
    with os.fdopen(handle, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(build_ros_parameters(profile, mode), stream, allow_unicode=True)
    return path


def resolve_arm_profile(arm_type, mode='sim'):
    """Return (profile, urdf_path, mujoco_model, controller_parameters)."""
    profile = load_arm_profile(arm_type)
    arm_model_share = Path(get_package_share_directory('arm_model'))
    tasks_share = Path(get_package_share_directory('tasks'))
    model = profile['model']
    # 兼容仍按顶层键读取模型路径的 launch（arm_base_motion 等）。
    profile['model_dir'] = model['model_dir']
    profile['urdf'] = model['urdf']
    profile['mujoco_model'] = model['mujoco_model']
    model_dir = arm_model_share / model['model_dir']
    urdf_path = str(model_dir / model['urdf'])
    mujoco_model = str(model_dir / model['mujoco_model'])
    profile['urdf_path'] = urdf_path
    profile['mujoco_model_path'] = mujoco_model
    profile['tasks_config_path'] = str(tasks_share / profile['tasks_config'])

    ros_parameters = build_ros_parameters(profile, mode)
    controller_parameters = dict(ros_parameters['arm_controller']['ros__parameters'])
    controller_parameters['base_comp_capable'] = bool(
        profile.get('capabilities', {}).get('base_comp', True)
    )
    controller_parameters['base_ff_capable'] = bool(
        profile.get('capabilities', {}).get('base_ff', True)
    )
    return profile, urdf_path, mujoco_model, controller_parameters
