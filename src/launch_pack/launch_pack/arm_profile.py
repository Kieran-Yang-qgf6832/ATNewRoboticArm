"""Load arm profiles and expand them into launch parameters."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
import yaml

DEFAULT_ARM_TYPE = '6dof'
REQUIRED_KEYS = (
    'arm_type',
    'model_dir',
    'urdf',
    'mujoco_model',
    'joints',
    'end_effector_frame',
    'task_mapping',
    'tasks_config',
)


def arm_type_arg():
    """Return the shared arm type switch; 6dof keeps old commands unchanged."""
    return DeclareLaunchArgument(
        'arm_type',
        default_value=DEFAULT_ARM_TYPE,
        description='机械臂型号：6dof（默认）或 4dof；决定模型、标定与任务映射',
    )


def load_arm_profile(arm_type):
    """Load launch_pack/config/arms/<arm_type>.yaml."""
    share = Path(get_package_share_directory('launch_pack'))
    path = share / 'config' / 'arms' / f'{arm_type}.yaml'
    if not path.is_file():
        raise RuntimeError(f'未找到臂型 profile：{path}')
    profile = yaml.safe_load(path.read_text(encoding='utf-8'))
    if not isinstance(profile, dict):
        raise RuntimeError(f'臂型 profile 不是映射：{path}')
    missing = [key for key in REQUIRED_KEYS if key not in profile]
    if missing:
        missing_text = ', '.join(missing)
        raise RuntimeError(f'臂型 profile {path} 缺字段：{missing_text}')
    profile_name = profile['arm_type']
    if profile_name != arm_type:
        raise RuntimeError(f'臂型 profile 名称不一致：文件名 {arm_type}，内容 {profile_name}')
    return profile


def resolve_arm_profile(arm_type):
    """Return (profile, urdf_path, mujoco_model, controller_parameters)."""
    profile = load_arm_profile(arm_type)
    arm_model_share = Path(get_package_share_directory('arm_model'))
    tasks_share = Path(get_package_share_directory('tasks'))
    model_dir = arm_model_share / profile['model_dir']
    urdf_path = str(model_dir / profile['urdf'])
    mujoco_model = str(model_dir / profile['mujoco_model'])
    profile['tasks_config_path'] = str(tasks_share / profile['tasks_config'])
    controller_parameters = {
        'joints': profile['joints'],
        'end_effector_frame': profile['end_effector_frame'],
        'task_mapping': profile['task_mapping'],
        # 臂型能力位拆成两位：补偿（inertial_hold）与前馈（idel/运动态力矩前馈）。
        # 四轴 comp=true、ff=false：前馈 mask 尚未按四轴标定，必须继续拒绝。
        'base_comp_capable': bool(profile.get('capabilities', {}).get('base_comp', True)),
        'base_ff_capable': bool(profile.get('capabilities', {}).get('base_ff', True)),
    }
    for key in (
        'multi_traj_max_vel',
        'multi_traj_max_acc',
        'multi_traj_max_jerk',
        'default_kp',
        'default_kd',
        'reset_joint_pos',
        'admittance_mass',
        'admittance_damping',
        'admittance_stiffness',
    ):
        if key in profile:
            controller_parameters[key] = profile[key]
    return profile, urdf_path, mujoco_model, controller_parameters
