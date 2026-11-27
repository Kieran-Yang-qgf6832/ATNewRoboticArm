# cart_traj 状态的实时诊断（基座位姿补偿 + world 保持子相），控制器以 200 Hz 发布。
#
# 用途：验收脚本据此判断「补偿是否真的生效」以及「本段样本是否被冻结污染」，
# 不再依赖状态名或仿真侧真值话题。

std_msgs/Header header

# ---- 配置与生效状态 ----
# base_comp_enable 参数（构造期读取一次）
bool comp_enabled
# 本拍位姿补偿是否真的生效：锚点已建立、基座状态有效且未冻结
bool comp_active
# 基座状态是否可用（首帧未到或超时为 false）
bool base_state_valid
# true = 轨迹已走完，处于 world 保持子相（等 exp_state 改变或新轨迹）
bool world_hold_active
# 冻结中：基座断流 / IK 不收敛 / 解超关节限位。冻结期间轨迹时间轴不推进
bool world_hold_frozen
# 本次冻结已持续时长（ms），未冻结时为 0
float64 freeze_ms
# 当前基座样本距控制时刻的时长（ms），用于识别外推与陈旧样本
float64 base_state_age_ms

# ---- 逆解质量 ----
bool ik_converged
uint32 ik_iterations
# 累计 IK 失败拍数（补偿开启时为冻结退化，不再 abort 切 idel）
uint32 ik_failure_count
# 累计「解超关节限位」拍数（仅补偿开启时统计）
uint32 limit_reject_count

# ---- 力矩通道 ----
# 本拍生效的前馈通道：0 = 无，1 = base_ff_hold，2 = 运动态
uint8 base_ff_channel
# 基座加速度前馈（N·m，已乘增益与掩码）
float64[] feedforward_torque
# 慢通道力矩（重力保持或轨迹 RNEA），走 torque_slew_rate
float64[] slow_torque
# 出口逐关节饱和计数（累计控制拍数）
uint32[] saturation_count
float64 base_linear_accel_norm
float64 base_angular_accel_norm

# ---- world 锚点 ----
# 进入 cart_traj 时快照的 T_world_base(0)。任务层验收用它把基座系目标反算成
# world 目标，保证两边用的是同一个锚点。未建立时为单位位姿。
geometry_msgs/Pose anchor_pose
