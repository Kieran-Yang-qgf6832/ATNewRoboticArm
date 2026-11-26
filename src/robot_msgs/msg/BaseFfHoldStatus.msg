# 基座运动前馈保持（base_ff_hold）状态的实时诊断，由控制器以固定频率发布。
#
# 注意：本话题只报「前馈算出了什么、基座状态是否可用、出口是否饱和」。
# 「末端相对车体是否在摆」由 MuJoCo 侧的 /base_ff_tip_state（ee_site 相对 base_link
# 的真值位姿）测量——串联弹性把变形放在电机侧之后，控制器只看得到电机侧关节角，
# 用它做正解会看不见弹性形变，不能作为验收依据。

std_msgs/Header header

# 本周期经掩码与增益后的基座加速度前馈力矩（N·m，URDF 符号，按关节顺序）
float64[] feedforward_torque
# 本周期重力前馈力矩（N·m），与 feedforward_torque 相加后进入出口
float64[] gravity_torque
# 出口逐关节饱和计数（累计控制拍数，由控制器维护）
uint32[] saturation_count

# 基座状态是否可用（首帧未到或话题超时后为 false，此时前馈置零并冻结指令）
bool base_state_valid
# 前馈是否处于「有效且已叠加」状态（出口斜坡完成后仍为 true）
bool feedforward_active
# 生效的前馈总增益（0 = 关闭，负数 = 符号验证）
float64 base_ff_gain
# 本次运行声明的可补偿共振上限（Hz），仅用于报告
float64 max_resonance_hz
# 本周期基座线加速度 / 角加速度的模长（base 系），便于判断激励是否足够
float64 base_linear_accel_norm
float64 base_angular_accel_norm
